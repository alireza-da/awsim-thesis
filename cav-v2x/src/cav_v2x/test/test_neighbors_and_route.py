"""Receiver-side table and the online route / conflict-zone reduction.
The lane map is a hand-built stand-in, so no lanelet2 is needed."""
import math
from types import SimpleNamespace

import pytest

from cav_v2x.neighbors import IntentClaim, NeighborTable, StatusClaim
from cav_v2x.route import EgoRoute, branches, encounters, straight_route


def _status(sid=7, count=0, stamp=10.0, x=0.0, y=0.0, heading=0.0, speed=5.0):
    return StatusClaim(sender_id=sid, msg_count=count, stamp=stamp, x=x, y=y, heading=heading, speed=speed,
                       acceleration=0.0, yaw_rate=0.0, length=4.0, width=1.8)


def _intent(sid=7, count=0, stamp=10.0, until=13.0, v=(2.0, 6.0), a=(-1.0, 1.0)):
    return IntentClaim(sender_id=sid, msg_count=count, stamp=stamp, valid_until=until,
                       speed_min=v[0], speed_max=v[1], accel_min=a[0], accel_max=a[1])


# ---------------------------------------------------------------- neighbours

def test_newest_status_wins_and_gaps_are_counted():
    t = NeighborTable()
    assert t.on_status(_status(count=0, stamp=10.0), 10.02)
    assert t.on_status(_status(count=3, stamp=10.3), 10.32)          # 1 and 2 never arrived
    nb = t.neighbors[7]
    assert nb.status.msg_count == 3 and nb.gaps == 2 and nb.n_status == 2


def test_older_or_repeated_stamp_is_not_adopted():
    t = NeighborTable()
    t.on_status(_status(count=5, stamp=10.5), 10.52)
    assert not t.on_status(_status(count=4, stamp=10.4), 10.60)      # reordered
    assert not t.on_status(_status(count=6, stamp=10.5), 10.61)      # same stamp again
    nb = t.neighbors[7]
    assert nb.status.msg_count == 5 and nb.not_newer == 2


def test_fresh_and_prune():
    t = NeighborTable()
    t.on_status(_status(sid=1, stamp=10.0), 10.0)
    t.on_status(_status(sid=2, stamp=10.8), 10.8)
    assert [nb.sender_id for nb in t.fresh(11.0, 0.5)] == [2]
    t.prune(16.0, 5.5)
    assert set(t.neighbors) == {2}


def test_intent_validity_and_malformed():
    t = NeighborTable()
    assert t.on_intent(_intent(stamp=10.0, until=13.0), 10.02)
    nb = t.neighbors[7]
    assert t.intent_at(nb, 12.9) is nb.intent
    assert t.intent_at(nb, 13.1) is None                             # expired: status-only fallback
    assert not t.on_intent(_intent(count=1, stamp=11.0, until=14.0, v=(6.0, 2.0)), 11.02)
    assert nb.malformed == 1 and nb.intent.msg_count == 0


def test_dead_reckoning():
    s = _status(heading=math.pi / 2, speed=10.0).advanced(0.1)
    assert (s.x, s.y, s.stamp) == (pytest.approx(0.0, abs=1e-9), pytest.approx(1.0), pytest.approx(10.1))


# ---------------------------------------------------------------- route

class FakeMap:
    """Ego route 1 -> 2 (heading +x). Remote lane 10 -> 11 or 12; lane 11 crosses lane 2."""

    def __init__(self):
        def lane(length, following=(), conflicting=(), turn=""):
            return SimpleNamespace(length=length, following=list(following), conflicting=list(conflicting), turn=turn)
        self.lanes = {
            1: lane(50.0, following=[2, 3]),
            2: lane(30.0, conflicting=[11]),
            3: lane(30.0, turn="left"),
            10: lane(40.0, following=[11, 12]),
            11: lane(20.0, conflicting=[2]),
            12: lane(20.0, turn="right"),
        }
        self._zones = {(2, 11): (5.0, 9.0), (11, 2): (3.0, 7.0)}
        self.matches = []                 # what candidates() returns next

    def zone_on(self, lane_id, other_id):
        return self._zones.get((lane_id, other_id))

    def candidates(self, x, y, heading):
        return self.matches


def test_straight_route_prefers_straight_successors():
    assert straight_route(FakeMap(), 1) == [1, 2]


def test_locate_gives_route_arc():
    m = FakeMap()
    route = EgoRoute(m, [1, 2])
    m.matches = [(0.2, 3, 4.0), (0.3, 2, 4.0)]            # lane 3 scores better but is not on the route
    assert route.locate(m, 0, 0, 0) == pytest.approx(54.0)
    m.matches = [(0.1, 12, 1.0)]
    assert route.locate(m, 0, 0, 0) is None               # off route


def test_branches_enumerate_possible_paths():
    assert sorted(branches(FakeMap(), 10, 10.0, 100.0)) == [[10, 11], [10, 12]]
    assert branches(FakeMap(), 10, 10.0, 20.0) == [[10]]  # 30 m of lane ahead already covers the horizon


def test_encounter_reduces_to_wangs_state():
    m = FakeMap()
    route = EgoRoute(m, [1, 2])
    # Ego centre at route arc 20, 4 m long: front at 22; zone on the route at [55, 59].
    # Remote centre at arc 10 of lane 10, 4 m long: front at 12; zone on its path at [43, 47].
    (e,) = encounters(m, route, ego_arc=20.0, ego_length=4.0, starts=[(10, 10.0)], remote_length=4.0)
    assert (e.lane_ego, e.lane_remote) == (2, 11)
    assert (e.r2, e.s2) == (pytest.approx(33.0), pytest.approx(8.0))
    assert (e.r1, e.s1) == (pytest.approx(31.0), pytest.approx(8.0))


def test_encounter_dropped_once_someone_is_through_or_far():
    m = FakeMap()
    route = EgoRoute(m, [1, 2])
    kw = dict(starts=[(10, 10.0)], remote_length=4.0)
    assert encounters(m, route, ego_arc=70.0, ego_length=4.0, **kw) == []       # ego rear past 59
    assert encounters(m, route, ego_arc=20.0, ego_length=4.0, horizon_m=30.0, **kw) == []
    assert encounters(m, route, ego_arc=20.0, ego_length=4.0, starts=[(12, 1.0)], remote_length=4.0) == []
