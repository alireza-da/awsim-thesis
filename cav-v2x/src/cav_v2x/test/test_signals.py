import pytest

from cav_v2x.route import EgoRoute, encounters
from cav_v2x.signals import (AMBER, CAUTION, CIRCLE, GO, GREEN, RED, RIGHT_ARROW, STOP, UP_ARROW, aspect,
                             can_stop)
from test_neighbors_and_route import FakeMap


def test_aspect():
    assert aspect([(GREEN, CIRCLE)], "straight") == GO
    assert aspect([(AMBER, CIRCLE)], "left") == CAUTION
    assert aspect([(RED, CIRCLE)], "straight") == STOP
    assert aspect([(RED, CIRCLE), (GREEN, RIGHT_ARROW)], "right") == GO       # turn arrow overrides red
    assert aspect([(RED, CIRCLE), (GREEN, RIGHT_ARROW)], "straight") == STOP
    assert aspect([(GREEN, UP_ARROW)], "right") == STOP                       # only another turn's arrow lit
    assert aspect([], "straight") is None


def test_can_stop():
    assert can_stop(10.0, 20.0, 3.5)            # needs 2.5 m/s^2
    assert not can_stop(10.0, 10.0, 3.5)        # needs 5
    assert can_stop(0.0, 0.0, 3.5)              # already waiting at the line
    assert not can_stop(5.0, -1.0, 3.5)         # past the line


def test_stop_lines_on_route_and_remote_path():
    m = FakeMap()
    m.lanes[2].stops = [(700, 0.0)]             # ego's signal at the start of lane 2 (route arc 50)
    m.lanes[11].stops = [(900, 0.0)]            # remote's signal at the start of lane 11, before its zone at [3, 7]
    route = EgoRoute(m, [1, 2])
    assert route.stops == [(700, 50.0, "")]
    (e,) = encounters(m, route, ego_arc=20.0, ego_length=4.0, starts=[(10, 10.0)], remote_length=4.0)
    assert e.stops == ((900, pytest.approx(28.0), ""),)     # lane 11 starts at 40; remote front at 12
    (e,) = encounters(m, route, ego_arc=20.0, ego_length=4.0, starts=[(11, 1.0)], remote_length=4.0)
    assert e.stops == ()                        # remote front already past its stop line
