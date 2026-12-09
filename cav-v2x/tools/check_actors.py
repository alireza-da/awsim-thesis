#!/usr/bin/env python3
"""Validate /awsim/ground_truth/actors against AWSIM's independent outputs.

The ActorStatePublisher derives every actor's velocity and yaw rate by finite
differences of Rigidbody poses. For the ego, AWSIM also reports speed and yaw
rate from AccelVehicle and position from the GNSS sensor, so those give
independent references:

  ego speed     vs /vehicle/status/velocity_status.longitudinal_velocity
  ego yaw rate  vs /vehicle/status/velocity_status.heading_rate
  ego position  vs /sensing/gnss/pose            (antenna offset: a few metres)

NPCs have no independent reference, so they get plausibility bounds only.

Run while AWSIM is in Play:
    ./dev.sh python3 tools/check_actors.py --seconds 30
"""
import argparse
import bisect
import math
import statistics

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from autoware_perception_msgs.msg import TrackedObjects
from autoware_vehicle_msgs.msg import VelocityReport
from geometry_msgs.msg import PoseStamped

KIND = {1: "ego", 2: "npc"}
LABEL = {0: "UNKNOWN", 1: "CAR", 2: "TRUCK", 3: "BUS", 4: "TRAILER",
         5: "MOTORCYCLE", 6: "BICYCLE", 7: "PEDESTRIAN"}


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def decode_id(uuid_bytes):
    b = bytes(uuid_bytes)
    return KIND.get(b[0], f"kind{b[0]}"), int.from_bytes(b[12:16], "big")


class Collector(Node):
    def __init__(self):
        super().__init__("actor_check")
        self.frames, self.report, self.gnss = [], [], []
        qos = qos_profile_sensor_data
        self.create_subscription(TrackedObjects, "/awsim/ground_truth/actors", self.frames.append, qos)
        self.create_subscription(VelocityReport, "/vehicle/status/velocity_status",
                                 lambda m: self.report.append((stamp(m.header), m.longitudinal_velocity, m.heading_rate)), qos)
        self.create_subscription(PoseStamped, "/sensing/gnss/pose",
                                 lambda m: self.gnss.append((stamp(m.header), m.pose.position.x, m.pose.position.y)), qos)


def nearest(series, t, tol):
    ts = [s[0] for s in series]
    i = bisect.bisect_left(ts, t)
    best = min((j for j in (i - 1, i) if 0 <= j < len(series)), key=lambda j: abs(ts[j] - t), default=None)
    return series[best] if best is not None and abs(ts[best] - t) <= tol else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=30.0)
    args = ap.parse_args()

    rclpy.init()
    node = Collector()
    end = node.get_clock().now().nanoseconds + args.seconds * 1e9
    while rclpy.ok() and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    frames, report, gnss = node.frames, sorted(node.report), sorted(node.gnss)
    node.destroy_node()
    rclpy.shutdown()

    checks = []

    def check(name, ok, detail):
        checks.append(ok)
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")

    print(f"frames={len(frames)} velocity_status={len(report)} gnss={len(gnss)}")
    if len(frames) < 2:
        print("RESULT: FAIL (no actor frames received)")
        return

    t = [stamp(f.header) for f in frames]
    span = t[-1] - t[0]
    rate = (len(frames) - 1) / span if span > 0 else 0.0
    counts = [len(f.objects) for f in frames]
    print("\nstream")
    check("rate", 19.0 <= rate <= 21.0, f"{rate:.2f} Hz (configured 20, tolerance 5%)")
    check("monotonic stamps", all(b > a for a, b in zip(t, t[1:])), f"{span:.1f} s of sim time")
    check("frame_id", all(f.header.frame_id == "map" for f in frames), frames[-1].header.frame_id)
    print(f"  objects per frame: min {min(counts)}, max {max(counts)}")

    ids, egos, npc_speed, npc_acc = set(), [], [], []
    for f in frames:
        ts = stamp(f.header)
        for o in f.objects:
            kind, oid = decode_id(o.object_id.uuid)
            ids.add((kind, oid))
            k = o.kinematics
            v = k.twist_with_covariance.twist
            a = k.acceleration_with_covariance.accel
            if kind == "ego":
                egos.append((ts, v.linear.x, v.angular.z,
                             k.pose_with_covariance.pose.position.x, k.pose_with_covariance.pose.position.y,
                             o.shape.dimensions, o.classification[0].label))
            else:
                npc_speed.append(math.hypot(v.linear.x, v.linear.y))
                npc_acc.append(math.hypot(a.linear.x, a.linear.y))

    print("\nidentity")
    n_npc = sum(1 for k, _ in ids if k == "npc")
    check("ego present", any(k == "ego" for k, _ in ids), f"{len(egos)} ego samples")
    check("npcs present", n_npc > 0, f"{n_npc} distinct NPC ids: {sorted(i for k, i in ids if k == 'npc')[:12]}")
    dupes = sum(len(f.objects) - len({bytes(o.object_id.uuid) for o in f.objects}) for f in frames)
    check("unique ids per frame", dupes == 0, f"{dupes} duplicates")

    if egos:
        d = egos[-1][5]
        print("\nego vs independent AWSIM outputs")
        check("ego dimensions", 4.0 < d.x < 5.6 and 1.6 < d.y < 2.3 and 1.3 < d.z < 2.2,
              f"{d.x:.2f} x {d.y:.2f} x {d.z:.2f} m (Lexus RX450h ~4.89 x 1.90 x 1.69)")
        check("ego class", egos[-1][6] == 1, LABEL.get(egos[-1][6]))

        sp, yr = [], []
        for ts, vx, wz, *_ in egos:
            r = nearest(report, ts, 0.02)
            if r:
                sp.append(abs(vx - r[1]))
                yr.append(abs(wz - r[2]))
        if sp:
            check("speed vs velocity_status", statistics.mean(sp) < 0.15,
                  f"mean |diff| {statistics.mean(sp):.3f} m/s over {len(sp)} pairs")
            check("yaw rate vs heading_rate", statistics.mean(yr) < 0.05,
                  f"mean |diff| {statistics.mean(yr):.4f} rad/s")

        pos = []
        for ts, _, _, x, y, *_ in egos:
            g = nearest(gnss, ts, 0.06)
            if g:
                pos.append(math.hypot(x - g[1], y - g[2]))
        if pos:
            check("position vs GNSS", max(pos) < 5.0,
                  f"max {max(pos):.2f} m over {len(pos)} pairs (box centre vs antenna)")

    if npc_speed:
        print("\nnpc plausibility")
        check("npc speed", max(npc_speed) < 25.0, f"max {max(npc_speed):.2f} m/s")
        # AWSIM's NPC model allows AbsoluteDeceleration = 20 m/s^2 (emergency
        # stop), so peaks up to that are genuine simulator behaviour.
        q = statistics.quantiles(npc_acc, n=100)
        hard = sum(1 for a in npc_acc if a > 4.0)
        check("npc accel within AWSIM model", max(npc_acc) <= 20.5,
              f"p50 {q[49]:.2f}, p95 {q[94]:.2f}, p99 {q[98]:.2f}, max {max(npc_acc):.2f} m/s^2; "
              f"{100 * hard / len(npc_acc):.2f}% of samples beyond Wang's 4 m/s^2")

    print(f"\nRESULT: {'PASS' if all(checks) else 'FAIL'} ({sum(checks)}/{len(checks)} checks)")


if __name__ == "__main__":
    main()
