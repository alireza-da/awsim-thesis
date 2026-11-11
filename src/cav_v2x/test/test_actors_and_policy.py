import math
import random

import pytest

from cav_v2x.actors import (KIND_EGO, KIND_NPC, Actor, decode_object_id, parse_station_name,
                            split_station_id, station_id, station_name, yaw_from_quaternion)
from cav_v2x.intent_policy import NominalEnvelopePolicy
from cav_v2x.obu_emulator import Schedule, to_time


def test_ego_and_npc_zero_get_distinct_station_ids():
    assert station_id(KIND_EGO, 0) != station_id(KIND_NPC, 0)


def test_station_id_round_trips():
    for kind, aid in [(KIND_EGO, 0), (KIND_NPC, 0), (KIND_NPC, 12345)]:
        sid = station_id(kind, aid)
        assert split_station_id(sid) == (kind, aid)
        assert parse_station_name(station_name(sid)) == sid


def test_station_names():
    assert station_name(station_id(KIND_EGO, 0)) == "ego"
    assert station_name(station_id(KIND_NPC, 7)) == "npc7"
    with pytest.raises(ValueError):
        parse_station_name("bus3")


def test_decode_object_id_matches_unity_encoding():
    # ActorStatePublisher: byte 0 = kind, bytes 12..15 = id big-endian
    uuid = [0] * 16
    uuid[0] = KIND_NPC
    uuid[12:16] = (258).to_bytes(4, "big")
    assert decode_object_id(uuid) == station_id(KIND_NPC, 258)


@pytest.mark.parametrize("yaw", [0.0, 0.5, -1.2, math.pi / 2, 3.0])
def test_yaw_from_quaternion(yaw):
    q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    assert yaw_from_quaternion(*q) == pytest.approx(yaw)


def _actor(speed):
    return Actor(station_id=1, stamp=10.0, x=0, y=0, z=0, heading=0, speed=speed,
                 acceleration=0, yaw_rate=0, length=4.5, width=1.8)


def test_envelope_contains_current_speed_and_is_clamped():
    pol = NominalEnvelopePolicy(horizon_s=5.0, accel_max=3.0, decel_max=2.0, speed_cap=25.0)
    i = pol.intent(_actor(8.0))
    assert i.valid_until == pytest.approx(15.0)
    assert i.speed_min == pytest.approx(0.0)      # 8 - 2*5 clamped at 0
    assert i.speed_max == pytest.approx(23.0)     # 8 + 3*5
    assert (i.accel_min, i.accel_max) == (-2.0, 3.0)
    assert pol.intent(_actor(20.0)).speed_max == 25.0


def test_schedule_average_rate_is_exact_on_coarser_frames():
    # 10 Hz schedule checked on 20 Hz frames must fire exactly every other frame on average.
    s = Schedule(0.1, random.Random(0))
    frames = [k * 0.05 for k in range(2001)]           # 100 s at 20 Hz
    fired = sum(s.due(1, t) for t in frames)
    assert fired in (1000, 1001)


def test_schedule_resyncs_after_gap_instead_of_bursting():
    s = Schedule(0.1, random.Random(0))
    s.due(1, 0.0)
    s.due(1, 0.2)
    burst = [s.due(1, 10.0), s.due(1, 10.0)]
    assert burst == [True, False]


def test_to_time_handles_rounding_carry():
    t = to_time(1.9999999999)
    assert (t.sec, t.nanosec) == (2, 0)
