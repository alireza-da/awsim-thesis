#!/usr/bin/env python3
"""Validate the V2X layer (OBU emulator + channel emulator) against ground truth.

Assumes the default honest config (config/testbed.yaml): every actor transmits
status at 10 Hz and intent at 1 Hz, the ego is the only receiver, the channel
is lossless with a 300 m range and 5 +/- 2 ms delay.

Run with AWSIM in Play and the testbed launched:
    ./dev.sh ros2 launch cav_v2x testbed.launch.py      # one terminal
    ./dev.sh python3 tools/check_v2x.py --seconds 40    # another
"""
import argparse
import math
import statistics
import time
from collections import defaultdict

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from autoware_perception_msgs.msg import TrackedObjects
from rosgraph_msgs.msg import Clock
from cav_v2x_msgs.msg import V2xIntent, V2xStatus, V2xTransmission

from cav_v2x.actors import actor_from_tracked_object, parse_station_name

V2X_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=100)


def secs(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Collector(Node):
    def __init__(self, receiver):
        super().__init__("v2x_check", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.truth = {}                      # round(stamp, 6) -> {sid: Actor}
        self.tx = []                         # V2xTransmission
        self.rx_status, self.rx_intent = [], []   # (receive sim time, msg)
        self.clock_steps, self._last_clock = [], None
        self.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
        self.create_subscription(TrackedObjects, "/awsim/ground_truth/actors", self._truth, qos_profile_sensor_data)
        self.create_subscription(V2xTransmission, "/v2x/tx", self.tx.append, V2X_QOS)
        self.create_subscription(V2xStatus, f"/v2x/rx/{receiver}/status",
                                 lambda m: self.rx_status.append((self._now(), m)), V2X_QOS)
        self.create_subscription(V2xIntent, f"/v2x/rx/{receiver}/intent",
                                 lambda m: self.rx_intent.append((self._now(), m)), V2X_QOS)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_clock(self, msg):
        # AWSIM stamps /clock with Unity frame time: it arrives at 100 Hz wall
        # time but sim time advances in render-frame jumps (often 20-40 ms).
        t = secs(msg.clock)
        if self._last_clock is not None and t > self._last_clock:
            self.clock_steps.append(t - self._last_clock)
        self._last_clock = t

    def _truth(self, msg):
        t = secs(msg.header.stamp)
        self.truth[round(t, 6)] = {a.station_id: a for a in (actor_from_tracked_object(o, t) for o in msg.objects)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=40.0)
    ap.add_argument("--receiver", default="ego")
    ap.add_argument("--range-m", type=float, default=300.0)
    ap.add_argument("--max-delay", type=float, default=0.007,
                    help="configured delay_mean + delay_jitter")
    ap.add_argument("--tick", type=float, default=0.005, help="channel emulator tick_s")
    args = ap.parse_args()
    rx_sid = parse_station_name(args.receiver)

    rclpy.init()
    node = Collector(args.receiver)
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    truth, tx, rx_s, rx_i = node.truth, node.tx, node.rx_status, node.rx_intent
    steps = sorted(node.clock_steps)
    node.destroy_node()
    rclpy.shutdown()

    checks = []

    def check(name, ok, detail):
        checks.append(ok)
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")

    statuses = [t.status for t in tx if t.kind == V2xTransmission.STATUS]
    intents = [t.intent for t in tx if t.kind == V2xTransmission.INTENT]
    print(f"truth frames={len(truth)} tx status={len(statuses)} intent={len(intents)} "
          f"rx status={len(rx_s)} intent={len(rx_i)}")
    if not statuses:
        print("RESULT: FAIL (nothing on /v2x/tx — is the testbed launched and AWSIM playing?)")
        return

    # --- transmit side -------------------------------------------------------
    print("\ntransmit (OBU emulator)")
    by_sender = defaultdict(list)
    for s in statuses:
        by_sender[s.sender_id].append(s)
    rates, gaps = [], 0
    for sid, msgs in by_sender.items():
        ts = sorted(secs(m.header.stamp) for m in msgs)
        if len(ts) >= 20:
            rates.append((len(ts) - 1) / (ts[-1] - ts[0]))
        counts = sorted(m.msg_count for m in msgs)
        gaps += sum(b - a - 1 for a, b in zip(counts, counts[1:]))
    med = statistics.median(rates) if rates else 0.0
    check("status rate per station", 9.5 <= med <= 10.5,
          f"median {med:.2f} Hz over {len(rates)} stations (range {min(rates):.2f}-{max(rates):.2f})" if rates else "too few samples")
    check("no status sequence gaps", gaps == 0, f"{gaps} missing msg_count values")

    i_rates = []
    for sid in {m.sender_id for m in intents}:
        ts = sorted(secs(m.header.stamp) for m in intents if m.sender_id == sid)
        if len(ts) >= 5:
            i_rates.append((len(ts) - 1) / (ts[-1] - ts[0]))
    if i_rates:
        check("intent rate per station", 0.9 <= statistics.median(i_rates) <= 1.1,
              f"median {statistics.median(i_rates):.2f} Hz over {len(i_rates)} stations")

    err, matched = 0.0, 0
    for s in statuses:
        frame = truth.get(round(secs(s.header.stamp), 6))
        a = frame and frame.get(s.sender_id)
        if a:
            matched += 1
            err = max(err, math.hypot(s.position.x - a.x, s.position.y - a.y), abs(s.speed - a.speed),
                      abs(math.atan2(math.sin(s.heading - a.heading), math.cos(s.heading - a.heading))))
    check("status equals ground truth at its stamp", matched > 0 and err < 1e-6,
          f"max deviation {err:.2e} over {matched}/{len(statuses)} matched")
    bad_intent = sum(1 for m in intents if not (m.speed_min <= m.speed_max and m.accel_min <= m.accel_max))
    check("intent bounds well-formed", bad_intent == 0, f"{bad_intent} malformed of {len(intents)}")

    # --- channel side ----------------------------------------------------------
    print(f"\nchannel -> receiver '{args.receiver}'")
    delivered = {(m.sender_id, m.msg_count): (t_rx, m) for t_rx, m in rx_s}
    check("receiver never hears itself", all(m.sender_id != rx_sid for _, m in rx_s),
          f"{sum(m.sender_id == rx_sid for _, m in rx_s)} self-deliveries")

    in_range = out_range = in_ok = out_leak = undecidable = 0
    latencies, mismatched, nearest = [], 0, math.inf
    for s in statuses:
        if s.sender_id == rx_sid:
            continue
        frame = truth.get(round(secs(s.header.stamp), 6))
        if not frame or s.sender_id not in frame or rx_sid not in frame:
            undecidable += 1
            continue
        a, r = frame[s.sender_id], frame[rx_sid]
        d = math.hypot(a.x - r.x, a.y - r.y)
        nearest = min(nearest, d)
        got = delivered.get((s.sender_id, s.msg_count))
        if d <= args.range_m:
            in_range += 1
            if got:
                in_ok += 1
                latencies.append(got[0] - secs(s.header.stamp))
                m = got[1]
                if (m.position.x, m.position.y, m.speed, m.heading, m.yaw_rate) != \
                        (s.position.x, s.position.y, s.speed, s.heading, s.yaw_rate):
                    mismatched += 1
        else:
            out_range += 1
            out_leak += bool(got)

    print(f"  nearest sender to '{args.receiver}': {nearest:.0f} m (range {args.range_m:.0f} m)")
    if in_range:
        # The last few hundred ms may still be in flight when collection stops.
        check("delivery inside range (lossless channel)", in_ok >= in_range - 10,
              f"{in_ok}/{in_range} delivered ({100 * in_ok / in_range:.1f}%)")
    else:
        print("  [SKIP] delivery inside range: no sender within range — drive closer to traffic "
              "or relaunch with a larger range_m (and pass the same --range-m here)")
    check("nothing delivered beyond range", out_leak == 0,
          f"{out_leak} of {out_range} out-of-range transmissions leaked"
          + ("" if out_range else " (no out-of-range senders observed)"))
    check("payload unmodified in transit", mismatched == 0, f"{mismatched} differing payloads")
    if latencies and steps:
        # A message can only be released (and observed here) once sim time has
        # passed its due time, and sim time moves in render-frame jumps, so the
        # worst case is configured delay + largest sim-clock step + release tick.
        latencies.sort()
        q = lambda xs, p: xs[min(len(xs) - 1, int(p * len(xs)))] * 1e3
        bound = args.max_delay + steps[-1] + args.tick
        print(f"  sim-clock step: p50 {q(steps, 0.5):.1f} / p99 {q(steps, 0.99):.1f} / max {steps[-1] * 1e3:.1f} ms")
        check("latency within delay + clock quantisation",
              latencies[0] >= 0.0 and latencies[-1] <= bound,
              f"min {q(latencies, 0):.1f} / p50 {q(latencies, 0.5):.1f} / p99 {q(latencies, 0.99):.1f} / "
              f"max {latencies[-1] * 1e3:.1f} ms (bound {bound * 1e3:.1f} ms)")
    if undecidable:
        print(f"  (skipped {undecidable} transmissions with no matching truth frame)")

    print(f"\nRESULT: {'PASS' if all(checks) else 'FAIL'} ({sum(checks)}/{len(checks)} checks)")


if __name__ == "__main__":
    main()
