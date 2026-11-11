#!/usr/bin/env python3
"""Cross-check AWSIM's ego yaw rate against two independent references.

Three yaw-rate sources, computed by separate code paths in AWSIM:
  report : /vehicle/status/velocity_status.heading_rate  (AccelVehicle)
  imu    : /sensing/imu/.../imu_raw.angular_velocity.z   (ImuSensor)
  track  : derived here from successive /sensing/gnss/pose positions

The IMU publishes in its own frame, tamagawa/imu_link, which the AWSIM sensor
kit calibration mounts at roll=pi, yaw=pi relative to base_link. That rotation
is diag(-1, 1, -1), so z_base = -z_imu: a raw IMU z opposite in sign to the
vehicle's yaw rate is CORRECT. The check compares the IMU after rotating it
into base_link.

`track` uses only positions in the map frame, so it does not depend on any
angular-velocity or handedness conversion. By REP-103 (x forward, y left,
z up) a left turn is a positive yaw rate. Whichever source disagrees in sign
with `track` is the one with the convention bug.

Run while AWSIM is in Play with the ego driving a route that turns:
    ./dev.sh python3 tools/check_yaw_rate.py --seconds 75
"""
import argparse
import bisect
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from autoware_vehicle_msgs.msg import VelocityReport
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Collector(Node):
    def __init__(self):
        super().__init__("yaw_rate_check")
        self.report, self.imu, self.gnss = [], [], []
        # Best-effort subscriptions are compatible with both reliable and
        # best-effort publishers.
        qos = qos_profile_sensor_data
        self.create_subscription(VelocityReport, "/vehicle/status/velocity_status",
                                 lambda m: self.report.append((stamp(m), m.heading_rate)), qos)
        self.create_subscription(Imu, "/sensing/imu/tamagawa/imu_raw",
                                 lambda m: self.imu.append((stamp(m), m.angular_velocity.z)), qos)
        self.create_subscription(PoseStamped, "/sensing/gnss/pose",
                                 lambda m: self.gnss.append((stamp(m), m.pose.position.x, m.pose.position.y)), qos)


def mean_in(series, t0, t1):
    """Mean of (t, value) samples with t0 <= t < t1, or None."""
    ts = [t for t, _ in series]
    i, j = bisect.bisect_left(ts, t0), bisect.bisect_left(ts, t1)
    vals = [v for _, v in series[i:j]]
    return sum(vals) / len(vals) if vals else None


def track_yaw_rates(gnss, min_speed, min_step):
    """Yaw rate from consecutive headings of the position track.

    Headings come from displacement between samples at least `min_step` m
    apart, so position jitter at low speed does not produce fake turns.
    Returns (t0, t1, yaw_rate) intervals.
    """
    pts = []
    for t, x, y in gnss:
        if not pts or math.hypot(x - pts[-1][1], y - pts[-1][2]) >= min_step:
            pts.append((t, x, y))
    heads = []
    for (t0, x0, y0), (t1, x1, y1) in zip(pts, pts[1:]):
        dt = t1 - t0
        if dt <= 0 or math.hypot(x1 - x0, y1 - y0) / dt < min_speed:
            continue
        heads.append(((t0 + t1) / 2, math.atan2(y1 - y0, x1 - x0)))
    out = []
    for (ta, ha), (tb, hb) in zip(heads, heads[1:]):
        dh = math.atan2(math.sin(hb - ha), math.cos(hb - ha))   # unwrap to (-pi, pi]
        if tb > ta:
            out.append((ta, tb, dh / (tb - ta)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=75.0)
    ap.add_argument("--turning", type=float, default=0.05,
                    help="|track yaw rate| (rad/s) above which an interval counts as a turn")
    args = ap.parse_args()

    rclpy.init()
    node = Collector()
    end = node.get_clock().now().nanoseconds + args.seconds * 1e9
    while rclpy.ok() and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    report, imu, gnss = sorted(node.report), sorted(node.imu), sorted(node.gnss)
    node.destroy_node()
    rclpy.shutdown()

    print(f"samples: report={len(report)} imu={len(imu)} gnss={len(gnss)}")
    if not (report and imu and len(gnss) > 3):
        print("RESULT: missing data on at least one topic")
        return
    gnss_span = gnss[-1][0] - gnss[0][0]
    print(f"gnss rate: {(len(gnss) - 1) / gnss_span:.1f} Hz" if gnss_span > 0 else "gnss rate: n/a")
    print(f"report range: {min(v for _, v in report):+.3f} .. {max(v for _, v in report):+.3f} rad/s")
    print(f"imu    range: {min(v for _, v in imu):+.3f} .. {max(v for _, v in imu):+.3f} rad/s")

    turns = [(t0, t1, w) for t0, t1, w in track_yaw_rates(gnss, min_speed=1.0, min_step=0.5)
             if abs(w) > args.turning]
    print(f"turning intervals from position track: {len(turns)}")
    if not turns:
        print("RESULT: no turns observed; sign check not possible")
        return

    def compare(name, series):
        agree = total = 0
        err = []
        for t0, t1, w in turns:
            m = mean_in(series, t0, t1)
            if m is None or abs(m) < 1e-3:
                continue
            total += 1
            agree += math.copysign(1, m) == math.copysign(1, w)
            err.append(abs(m - w))
        if not total:
            print(f"  {name:6s} no overlapping samples")
            return None
        pct = 100 * agree / total
        print(f"  {name:6s} sign agrees with track in {pct:5.1f}% of {total} turns, "
              f"mean |diff| {sum(err) / len(err):.3f} rad/s")
        return pct

    print("vs position-track reference (REP-103: left turn > 0):")
    r = compare("report", report)
    # imu_link -> base_link for this sensor kit (roll=pi, yaw=pi): z_base = -z_imu
    imu_base = [(t, -z) for t, z in imu]
    i = compare("imu", imu_base)
    for name, pct in (("report", r), ("imu", i)):
        if pct is None:
            continue
        verdict = "CORRECT" if pct > 90 else "SIGN INVERTED" if pct < 10 else "INCONSISTENT"
        print(f"RESULT {name}: {verdict}")


if __name__ == "__main__":
    main()
