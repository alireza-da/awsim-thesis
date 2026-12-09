import math
from types import SimpleNamespace

import numpy as np
import pytest

from cav_v2x.tracking import RouteLine, TrackerParams, cruise_accel, steer


def _lane(points):
    c = np.array(points, float)
    arc = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(c, axis=0).T))))
    return SimpleNamespace(center=c, arc=arc, length=float(arc[-1]))


def l_route():
    """50 m east, a 10 m-radius left quarter turn, 50 m north."""
    east = _lane([(x, 0.0) for x in np.linspace(0, 50, 26)])
    turn = _lane([(50 + 10 * math.sin(a), 10 - 10 * math.cos(a)) for a in np.linspace(0, math.pi / 2, 16)])
    north = _lane([(60.0, y) for y in np.linspace(10, 60, 26)])
    m = SimpleNamespace(lanes={1: east, 2: turn, 3: north})
    return RouteLine(m, [1, 2, 3])


def test_route_line_joins_lanes():
    line = l_route()
    assert line.length == pytest.approx(100 + 5 * math.pi, abs=0.05)
    assert np.all(np.diff(line.s) > 0)                  # joints not duplicated
    assert line.point_at(25.0) == pytest.approx((25.0, 0.0))
    assert line.point_at(1e9) == pytest.approx((60.0, 60.0))


def test_steer_sign():
    line = l_route()
    assert steer(line, 10.0, 0.0, 0.0, 10.0, 5.0) == pytest.approx(0.0, abs=1e-6)
    assert steer(line, 10.0, -1.0, 0.0, 10.0, 5.0) > 0          # right of the line: steer left
    assert steer(line, 10.0, 0.0, 0.3, 10.0, 5.0) < 0           # pointing left of it: steer right


def test_closed_loop_follows_the_corner():
    """Kinematic bicycle at 20 Hz with tracker speed control stays within 1 m of the centre line
    through a 10 m-radius corner."""
    line, p, dt = l_route(), TrackerParams(), 0.05
    rx, ry, h, v, arc = -p.wheelbase / 2, 0.0, 0.0, 0.0, 0.0        # rear axle; centre starts at the origin
    dense = np.array([line.point_at(s) for s in np.arange(0.0, line.length, 0.05)])
    worst = 0.0
    for _ in range(int(60 / dt)):
        x, y = rx + p.wheelbase / 2 * math.cos(h), ry + p.wheelbase / 2 * math.sin(h)
        d = steer(line, x, y, h, arc, v, p)
        a = min(cruise_accel(v, d, line.length - arc, p), 2.5)
        v = max(0.0, v + a * dt)
        h += v / p.wheelbase * math.tan(d) * dt       # kinematic bicycle about the rear axle
        rx += v * math.cos(h) * dt
        ry += v * math.sin(h) * dt
        x, y = rx + p.wheelbase / 2 * math.cos(h), ry + p.wheelbase / 2 * math.sin(h)
        dist = np.hypot(dense[:, 0] - x, dense[:, 1] - y)
        arc = float(np.argmin(dist)) * 0.05
        worst = max(worst, float(dist.min()))
    assert worst < 1.0
    assert line.length - arc < 3.0 and v < 0.3                  # stopped at the end


def test_cruise_speed_targets():
    p = TrackerParams()
    assert cruise_accel(p.cruise_speed, 0.0, 100.0, p) == pytest.approx(0.0)
    assert cruise_accel(p.corner_speed, math.radians(10), 100.0, p) == pytest.approx(0.0)
    assert cruise_accel(4.0, 0.0, 9.0, p) == pytest.approx(0.0)      # half way down the end ramp
    assert cruise_accel(0.0, 0.0, 0.0, p) == pytest.approx(0.0)
