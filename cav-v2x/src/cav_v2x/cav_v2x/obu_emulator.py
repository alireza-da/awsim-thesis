"""OBU emulator: turns AWSIM ground truth into V2X status and intent transmissions.

Every actor on /awsim/ground_truth/actors gets a virtual on-board unit that
transmits a V2xStatus at `status_rate_hz` and a V2xIntent at
`intent_rate_hz`, each on its own randomly phased (seeded) schedule so the
fleet does not transmit in lockstep. Transmissions go to /v2x/tx wrapped in
V2xTransmission, which carries the physical transmitter for the channel
emulator. Honest by construction; attacks are layered on in a later step.

Generation times are ground-truth frame stamps, so a status is exact ground
truth at its own stamp. Consequence: rates are quantised to the ground-truth
publish rate (20 Hz), and a status rate above it is not achievable.
"""
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from autoware_perception_msgs.msg import TrackedObjects
from builtin_interfaces.msg import Time
from cav_v2x_msgs.msg import V2xIntent, V2xStatus, V2xTransmission

from .actors import KIND_EGO, actor_from_tracked_object, split_station_id
from autoware_perception_msgs.msg import PredictedObjects
from .intent_policy import (CALIBRATED_ACCELERATION, CALIBRATED_DECELERATION, NominalEnvelopePolicy, PlanPolicy,
                            plan_from_predicted_object)

# rosbag2 loses ~0.04-0.07% of /v2x/obu messages in dense runs (tools/check_attacks.py
# "recorder loss"). Raising this depth to 1000 did not change that, so the loss is on the
# recorder side; it is not the publisher history.
V2X_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=100)


def to_time(t: float) -> Time:
    sec = int(t)
    nanosec = int(round((t - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec, nanosec = sec + 1, nanosec - 1_000_000_000
    return Time(sec=sec, nanosec=nanosec)


def stamp_seconds(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class Schedule:
    """Per-station periodic deadlines with a random initial phase.

    Advances from the previous deadline rather than from `now`, so the
    average rate is exact even though due-ness is only checked once per
    incoming frame.
    """

    def __init__(self, period: float, rng: random.Random):
        self.period = period
        self._rng = rng
        self._next = {}

    def due(self, sid: int, now: float) -> bool:
        nxt = self._next.get(sid)
        if nxt is None:
            nxt = now + self._rng.uniform(0.0, self.period)
        if now + 1e-6 < nxt:
            self._next[sid] = nxt
            return False
        nxt += self.period
        if nxt <= now:                      # long gap: resync rather than burst
            nxt = now + self.period
        self._next[sid] = nxt
        return True

    def forget(self, sid: int):
        self._next.pop(sid, None)


class ObuEmulator(Node):
    def __init__(self):
        super().__init__("obu_emulator")
        p = self.declare_parameters("", [
            ("actors_topic", "/awsim/ground_truth/actors"),
            ("tx_topic", "/v2x/tx"),
            ("status_rate_hz", 10.0),
            ("intent_rate_hz", 1.0),
            ("intent_horizon_s", 5.0),
            ("intent_accel_max", CALIBRATED_ACCELERATION),
            ("intent_decel_max", CALIBRATED_DECELERATION),
            ("intent_source", "plan"),            # "plan": sender's own plan when available; "envelope": always envelope
            ("plans_topic", "/awsim/ground_truth/plans"),
            ("plan_margin_v", 1.0),
            ("plan_margin_a", 0.5),
            ("include_ego", True),
            ("seed", 0),
        ])
        cfg = {param.name: param.value for param in p}
        rng = random.Random(cfg["seed"])
        self._include_ego = cfg["include_ego"]
        self._status = Schedule(1.0 / cfg["status_rate_hz"], rng)
        self._intent = Schedule(1.0 / cfg["intent_rate_hz"], rng) if cfg["intent_rate_hz"] > 0 else None
        envelope = NominalEnvelopePolicy(horizon_s=cfg["intent_horizon_s"],
                                         accel_max=cfg["intent_accel_max"],
                                         decel_max=cfg["intent_decel_max"])
        self._use_plans = cfg["intent_source"] == "plan"
        self._policy = PlanPolicy(horizon_s=cfg["intent_horizon_s"], margin_v=cfg["plan_margin_v"],
                                  margin_a=cfg["plan_margin_a"], fallback=envelope)
        self._plans = {}                # station id -> latest Plan
        self._intents_from_plan = self._intents_total = 0
        self._count = {}
        self._known = set()

        self._tx = self.create_publisher(V2xTransmission, cfg["tx_topic"], V2X_QOS)
        self.create_subscription(TrackedObjects, cfg["actors_topic"], self._on_actors, qos_profile_sensor_data)
        if self._use_plans:
            self.create_subscription(PredictedObjects, cfg["plans_topic"], self._on_plans, V2X_QOS)
        self.get_logger().info(
            f"OBUs: status {cfg['status_rate_hz']} Hz, intent {cfg['intent_rate_hz']} Hz "
            f"(horizon {cfg['intent_horizon_s']} s, source {cfg['intent_source']}, envelope fallback "
            f"-{cfg['intent_decel_max']}..+{cfg['intent_accel_max']} m/s^2), ego {'included' if self._include_ego else 'excluded'}")
        self.create_timer(10.0, self._log_stats)

    def _log_stats(self):
        if self._intents_total:
            self.get_logger().info(f"intents: {self._intents_from_plan}/{self._intents_total} from the sender's own plan, "
                                   f"rest envelope; plans known for {len(self._plans)} stations")

    def _on_plans(self, msg: PredictedObjects):
        t = stamp_seconds(msg.header)
        for obj in msg.objects:
            plan = plan_from_predicted_object(obj, t)
            if plan is not None:
                self._plans[plan.station_id] = plan

    def _next_count(self, sid: int, kind: int) -> int:
        key = (sid, kind)
        c = self._count.get(key, 0)
        self._count[key] = (c + 1) & 0xFFFFFFFF
        return c

    def _on_actors(self, msg: TrackedObjects):
        now = stamp_seconds(msg.header)
        seen = set()
        for obj in msg.objects:
            actor = actor_from_tracked_object(obj, now)
            sid = actor.station_id
            if not self._include_ego and split_station_id(sid)[0] == KIND_EGO:
                continue
            seen.add(sid)
            if self._status.due(sid, now):
                self._tx.publish(self._status_tx(actor, msg.header))
            if self._intent is not None and self._intent.due(sid, now):
                self._tx.publish(self._intent_tx(actor, msg.header))

        # Despawned stations: drop schedules so a reused id starts fresh.
        for sid in self._known - seen:
            self._status.forget(sid)
            self._plans.pop(sid, None)
            if self._intent is not None:
                self._intent.forget(sid)
        self._known = seen

    def _status_tx(self, a, header) -> V2xTransmission:
        s = V2xStatus()
        s.header.stamp = header.stamp
        s.header.frame_id = header.frame_id
        s.sender_id = a.station_id
        s.msg_count = self._next_count(a.station_id, V2xTransmission.STATUS)
        s.position.x, s.position.y, s.position.z = a.x, a.y, a.z
        s.heading = a.heading
        s.speed = a.speed
        s.acceleration = a.acceleration
        s.yaw_rate = a.yaw_rate
        s.length = float(a.length)
        s.width = float(a.width)
        return V2xTransmission(transmitter_station_id=a.station_id, kind=V2xTransmission.STATUS, status=s)

    def _intent_tx(self, a, header) -> V2xTransmission:
        plan = self._plans.get(a.station_id) if self._use_plans else None
        claim = self._policy.intent(a, plan)
        self._intents_total += 1
        self._intents_from_plan += plan is not None and 0.0 <= a.stamp - plan.stamp <= self._policy.max_age_s
        i = V2xIntent()
        i.header.stamp = header.stamp
        i.header.frame_id = header.frame_id
        i.sender_id = a.station_id
        i.msg_count = self._next_count(a.station_id, V2xTransmission.INTENT)
        i.valid_until = to_time(claim.valid_until)
        i.speed_min, i.speed_max = claim.speed_min, claim.speed_max
        i.accel_min, i.accel_max = claim.accel_min, claim.accel_max
        return V2xTransmission(transmitter_station_id=a.station_id, kind=V2xTransmission.INTENT, intent=i)


def main():
    rclpy.init()
    node = ObuEmulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
