"""Route tracking for the ego: steering and cruise speed along the lanelet
route, sent to AWSIM through Autoware's own control interface
(/control/command/control_cmd). Replaces ClaudeBridge's EgoRouteDriver, the
C# waypoint follower that used to steer the ego.

Same behaviour as that driver, on the lanelet centre line instead of
hand-picked waypoints and with a shorter lookahead: pure-pursuit steering, P control towards a cruise
speed, a lower corner speed, and a linear ramp to a stop at the route end.
Pure and ROS-free.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TrackerParams:
    wheelbase: float = 2.79             # Lexus RX450h
    # EgoRouteDriver used 6 m + 0.6 s, which cuts a 10 m-radius corner by 1.4 m (half a lane);
    # 4 m + 0.4 s cuts it by 0.7 m (test_tracking.py).
    lookahead_base: float = 4.0         # m
    lookahead_per_speed: float = 0.4    # s
    max_steer: float = math.radians(35.0)
    cruise_speed: float = 8.0           # m/s
    corner_speed: float = 4.5
    corner_steer: float = math.radians(8.0)
    speed_p: float = 1.2                # 1/s
    end_ramp: float = 18.0              # m before the route end where the target speed ramps to 0


class RouteLine:
    """The route's centre line as one polyline with the route's arc length."""

    def __init__(self, lmap, lanes):
        pts, s = [], []
        offset = 0.0
        for lid in lanes:
            lane = lmap.lanes[lid]
            c, a = np.asarray(lane.center, float), np.asarray(lane.arc, float)
            start = 1 if pts else 0                 # joints repeat the previous lane's last point
            pts.append(c[start:])
            s.append(a[start:] + offset)
            offset += lane.length
        self.xy = np.concatenate(pts)
        self.s = np.concatenate(s)
        self.length = offset

    def point_at(self, s: float):
        s = min(max(s, 0.0), self.length)
        return float(np.interp(s, self.s, self.xy[:, 0])), float(np.interp(s, self.s, self.xy[:, 1]))


def steer(line: RouteLine, x: float, y: float, heading: float, arc: float, speed: float,
          p: TrackerParams = TrackerParams()) -> float:
    """Pure pursuit: tire angle (rad, left positive) towards the route point one lookahead ahead.
    (x, y) is the vehicle centre; the rear axle is taken half a wheelbase behind it."""
    # shortcut: rear axle = centre - wheelbase/2, fine for pure pursuit; use the vehicle's real
    # base_link offset if tracking error matters.
    rx = x - 0.5 * p.wheelbase * math.cos(heading)
    ry = y - 0.5 * p.wheelbase * math.sin(heading)
    ld = p.lookahead_base + p.lookahead_per_speed * max(speed, 0.0)
    tx, ty = line.point_at(arc + ld)
    dx, dy = tx - rx, ty - ry
    alpha = math.atan2(dy, dx) - heading
    alpha = math.atan2(math.sin(alpha), math.cos(alpha))
    dist = max(math.hypot(dx, dy), 0.1)
    delta = math.atan2(2.0 * p.wheelbase * math.sin(alpha), dist)
    return max(-p.max_steer, min(p.max_steer, delta))


def cruise_accel(speed: float, steer_angle: float, to_end: float, p: TrackerParams = TrackerParams()) -> float:
    """P control towards the cruise (or corner) speed, ramping to 0 over the last `end_ramp` m."""
    target = p.corner_speed if abs(steer_angle) > p.corner_steer else p.cruise_speed
    if to_end < p.end_ramp:
        target = min(target, target * max(to_end, 0.0) / p.end_ramp)
    return (target - speed) * p.speed_p
