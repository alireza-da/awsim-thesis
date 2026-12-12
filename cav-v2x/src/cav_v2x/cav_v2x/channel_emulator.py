"""Channel emulator: routes /v2x/tx to per-receiver topics with range, loss and delay.

For every transmission and every configured receiver it evaluates one link
using the PHYSICAL positions of transmitter and receiver from AWSIM ground
truth (never the claimed position in the payload), then either drops it or
schedules delivery after the link delay on

    /v2x/rx/<receiver>/status     cav_v2x_msgs/V2xStatus
    /v2x/rx/<receiver>/intent     cav_v2x_msgs/V2xIntent

`receivers: ["*"]` makes every station present in ground truth a receiver
(5E); its topics are created on first delivery. Cost: about N^2 links per
transmission round.

Receivers get only the payload. All timing is simulation time, so pausing
AWSIM pauses the channel. The delay runs from the payload's generation stamp
and delivery is released by a sim-time timer. AWSIM stamps /clock with Unity
frame time (sim time jumps ~18 ms per frame at ~55 fps, up to ~50 ms), so
delivery is quantised to the render frame: link delays below one frame are
not resolvable and the observed latency is roughly max(delay, frame step).
"""
import heapq
import itertools

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from autoware_perception_msgs.msg import TrackedObjects
from cav_v2x_msgs.msg import V2xIntent, V2xStatus, V2xTransmission

from .actors import actor_from_tracked_object, distance, parse_station_name, station_name
from .channel_model import DELIVERED, LOST, OUT_OF_RANGE, Channel, ChannelConfig
from .obu_emulator import V2X_QOS, stamp_seconds


class ChannelEmulator(Node):
    def __init__(self):
        super().__init__("channel_emulator")
        p = self.declare_parameters("", [
            ("actors_topic", "/awsim/ground_truth/actors"),
            ("tx_topic", "/v2x/tx"),
            ("rx_prefix", "/v2x/rx"),
            ("receivers", ["ego"]),
            ("range_m", 300.0),
            ("base_loss", 0.0),
            ("edge_loss", 0.0),
            ("delay_mean", 0.005),
            ("delay_jitter", 0.002),
            ("seed", 0),
            ("tick_s", 0.005),
            ("stats_period_s", 10.0),
        ])
        cfg = {param.name: param.value for param in p}
        self._channel = Channel(ChannelConfig(
            range_m=cfg["range_m"], base_loss=cfg["base_loss"], edge_loss=cfg["edge_loss"],
            delay_mean=cfg["delay_mean"], delay_jitter=cfg["delay_jitter"]), seed=cfg["seed"])

        self._rx_prefix = cfg["rx_prefix"]
        self._all_receivers = "*" in cfg["receivers"]
        self._receivers = {}            # station id -> (status publisher, intent publisher)
        self._explicit = {parse_station_name(n) for n in cfg["receivers"] if n != "*"}
        for sid in self._explicit:
            self._add_receiver(sid)

        self._actors = {}               # station id -> latest Actor (ground truth)
        self._queue = []                # (deliver_at, seq, receiver sid, kind, payload)
        self._seq = itertools.count()
        self._stats = {k: 0 for k in ("tx", DELIVERED, LOST, OUT_OF_RANGE, "unknown_tx", "unknown_rx")}

        self.create_subscription(TrackedObjects, cfg["actors_topic"], self._on_actors, qos_profile_sensor_data)
        self.create_subscription(V2xTransmission, cfg["tx_topic"], self._on_tx, V2X_QOS)
        self.create_timer(cfg["tick_s"], self._release)
        self.create_timer(cfg["stats_period_s"], self._log_stats)
        self.get_logger().info(
            f"channel: receivers {['*'] * self._all_receivers + [station_name(s) for s in self._receivers]}, range {cfg['range_m']} m, "
            f"loss {cfg['base_loss']}->{cfg['edge_loss']}, delay {cfg['delay_mean']}±{cfg['delay_jitter']} s, "
            f"seed {cfg['seed']}")

    def _add_receiver(self, sid: int):
        base = f"{self._rx_prefix}/{station_name(sid)}"
        self._receivers[sid] = (self.create_publisher(V2xStatus, f"{base}/status", V2X_QOS),
                                self.create_publisher(V2xIntent, f"{base}/intent", V2X_QOS))

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_actors(self, msg: TrackedObjects):
        t = stamp_seconds(msg.header)
        self._actors = {a.station_id: a for a in (actor_from_tracked_object(o, t) for o in msg.objects)}

    def _on_tx(self, tx: V2xTransmission):
        self._stats["tx"] += 1
        sender = self._actors.get(tx.transmitter_station_id)
        if sender is None:
            self._stats["unknown_tx"] += 1
            return
        payload = tx.status if tx.kind == V2xTransmission.STATUS else tx.intent
        targets = set(tx.targets)
        # Air time starts when the OBU generated the message (its header stamp),
        # not when this node happened to receive it over DDS; otherwise DDS and
        # /clock lag would silently add to the configured link delay.
        sent_at = stamp_seconds(payload.header)
        # Wildcard: stations present now (inboxes of despawned ones stay but get nothing).
        receivers = self._explicit | self._actors.keys() if self._all_receivers else list(self._receivers)
        for rx_sid in receivers:
            if rx_sid == tx.transmitter_station_id or (targets and rx_sid not in targets):
                continue
            receiver = self._actors.get(rx_sid)
            if receiver is None:
                self._stats["unknown_rx"] += 1
                continue
            outcome, delay = self._channel.link(distance(sender, receiver))
            self._stats[outcome] += 1
            if outcome == DELIVERED:
                if rx_sid not in self._receivers:
                    self._add_receiver(rx_sid)
                heapq.heappush(self._queue, (sent_at + delay, next(self._seq), rx_sid, tx.kind, payload))

    def _release(self):
        now = self._now()
        while self._queue and self._queue[0][0] <= now:
            _, _, rx_sid, kind, payload = heapq.heappop(self._queue)
            status_pub, intent_pub = self._receivers[rx_sid]
            (status_pub if kind == V2xTransmission.STATUS else intent_pub).publish(payload)

    def _log_stats(self):
        s = self._stats
        links = s[DELIVERED] + s[LOST] + s[OUT_OF_RANGE]
        self.get_logger().info(
            f"tx {s['tx']} | links {links}: delivered {s[DELIVERED]}, lost {s[LOST]}, "
            f"out of range {s[OUT_OF_RANGE]} | unknown tx {s['unknown_tx']}, rx {s['unknown_rx']} | "
            f"queued {len(self._queue)}")


def main():
    rclpy.init()
    node = ChannelEmulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
