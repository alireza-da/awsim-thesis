import math
import random

import pytest
from cav_v2x_msgs.msg import AttackLabel, V2xIntent, V2xStatus, V2xTransmission

from cav_v2x.actors import KIND_GHOST, KIND_NPC, split_station_id, station_id
from cav_v2x.attacks import (CATALOGUE, AttackParams, Context, History, INTENT_ATTACKS, STATUS_ATTACKS,
                             is_falsified, make_attack)
from cav_v2x.obu_emulator import to_time

A = station_id(KIND_NPC, 5)       # attacker
B = station_id(KIND_NPC, 9)       # another vehicle
EGO = station_id(1, 0)


def status_tx(sid, t, x=100.0, y=50.0, v=10.0, heading=0.0, count=0):
    s = V2xStatus()
    s.header.stamp = to_time(t)
    s.sender_id, s.msg_count = sid, count
    s.position.x, s.position.y = float(x), float(y)
    s.heading, s.speed, s.acceleration = float(heading), float(v), 0.5
    return V2xTransmission(transmitter_station_id=sid, kind=V2xTransmission.STATUS, status=s)


def intent_tx(sid, t, count=0):
    i = V2xIntent()
    i.header.stamp = to_time(t)
    i.sender_id, i.msg_count = sid, count
    i.valid_until = to_time(t + 3)
    i.speed_min, i.speed_max, i.accel_min, i.accel_max = 8.0, 12.0, -2.5, 0.5
    return V2xTransmission(transmitter_station_id=sid, kind=V2xTransmission.INTENT, intent=i)


def run(name, tx, ctx=None, **params):
    atk = make_attack(name, AttackParams(**params), random.Random(0))
    ctx = ctx or Context(now=0.0, history={}, receivers=[EGO])
    f = atk.on_status if tx.kind == V2xTransmission.STATUS else atk.on_intent
    return atk, f(tx, ctx)


def test_catalogue_partitions_into_status_and_intent_attacks():
    assert set(STATUS_ATTACKS) | set(INTENT_ATTACKS) == set(CATALOGUE)
    assert set(INTENT_ATTACKS) & set(STATUS_ATTACKS) == {"ghost_sybil"}     # forges both
    with pytest.raises(ValueError):
        make_attack("dos", AttackParams(), random.Random(0))


@pytest.mark.parametrize("name", sorted(CATALOGUE))
def test_physical_transmitter_is_never_altered(name):
    hist = History()
    for k in range(40):
        hist.add(status_tx(B, k * 0.1, x=200 + k).status)
        hist.add(status_tx(A, k * 0.1, x=100 + k).status)
    ctx = Context(now=4.0, history=hist.data, receivers=[EGO, B])
    for tx in (status_tx(A, 4.0), intent_tx(A, 4.0)):
        _, outs = run(name, tx, ctx)
        assert outs and all(o.transmitter_station_id == A for o in outs)


def test_position_attacks():
    tx = status_tx(A, 1.0)
    _, [o] = run("const_pos_offset", tx, pos_offset=(25.0, -5.0))
    assert (o.status.position.x, o.status.position.y) == (125.0, 45.0)
    assert tx.status.position.x == 100.0                      # input untouched
    atk, [o] = run("const_pos", tx)
    o2 = atk.on_status(status_tx(A, 2.0, x=130.0), Context(2.0, {}, [EGO]))[0]
    assert (o2.status.position.x, o2.status.position.y) == (100.0, 50.0)   # frozen at attack start
    _, [o] = run("random_pos_offset", tx, random_pos_offset_range=10.0)
    assert abs(o.status.position.x - 100.0) <= 10 and abs(o.status.position.y - 50.0) <= 10


def test_speed_attacks():
    tx = status_tx(A, 1.0, v=10.0)
    assert run("const_speed_offset", tx, speed_offset=8.0)[1][0].status.speed == 18.0
    assert run("const_speed_offset", tx, speed_offset=-20.0)[1][0].status.speed == 0.0
    o = run("const_speed", tx, const_speed=3.0)[1][0]
    assert (o.status.speed, o.status.acceleration) == (3.0, 0.0)
    assert 0.0 <= run("random_speed", tx, random_speed_max=17.0)[1][0].status.speed <= 17.0


def test_eventual_stop_freezes_after_delay():
    atk = make_attack("eventual_stop", AttackParams(stop_after_s=2.0), random.Random(0))
    ctx = Context(0.0, {}, [EGO])
    early = atk.on_status(status_tx(A, 0.0, x=0), ctx)[0]
    assert not is_falsified(status_tx(A, 0.0, x=0), early)
    atk.on_status(status_tx(A, 2.5, x=25), ctx)
    late = atk.on_status(status_tx(A, 4.0, x=40), ctx)[0]
    assert (late.status.position.x, late.status.speed) == (25.0, 0.0)


def test_replay_and_delay_use_history():
    hist = History()
    for k in range(50):
        hist.add(status_tx(B, k * 0.1, x=500 + k).status)
        hist.add(status_tx(A, k * 0.1, x=100 + k).status)
    ctx = Context(now=4.9, history=hist.data, receivers=[EGO])
    o = run("data_replay", status_tx(A, 4.9, x=149), ctx, replay_delay_s=2.0)[1][0]
    assert o.status.sender_id == A and o.status.position.x == pytest.approx(529)    # B's position at t=2.9
    o = run("delayed_messages", status_tx(A, 4.9, x=149), ctx, delay_s=2.0)[1][0]
    assert o.status.position.x == pytest.approx(129) and o.status.header.stamp == to_time(4.9)


def test_ghost_sybil_forges_platoon_ahead():
    tx = status_tx(A, 1.0, x=0.0, y=0.0, heading=math.pi / 2)
    _, outs = run("ghost_sybil", tx, ghosts=3, ghost_spacing=10.0)
    assert outs[0] is tx and len(outs) == 4
    ghosts = outs[1:]
    assert all(split_station_id(g.status.sender_id)[0] == KIND_GHOST for g in ghosts)
    assert len({g.status.sender_id for g in ghosts}) == 3
    assert [round(g.status.position.y) for g in ghosts] == [10, 20, 30]
    assert all(is_falsified(tx, g) for g in ghosts) and not is_falsified(tx, outs[0])


def test_intent_shift_and_equivocation():
    tx = intent_tx(A, 1.0)
    o = run("intent_shift", tx, intent_speed_shift=-4.0, intent_accel_shift=-1.0)[1][0]
    assert (o.intent.speed_min, o.intent.speed_max) == (4.0, 8.0)
    assert (o.intent.accel_min, o.intent.accel_max) == (-3.5, -0.5)
    ctx = Context(1.0, {}, receivers=[EGO, B, A])                 # the attacker never targets itself
    _, outs = run("intent_equivocation", tx, ctx, equivocation_shift=4.0)
    assert [list(o.targets) for o in outs] == [[EGO], [B]]
    assert outs[0].intent.speed_max == 8.0 and outs[1].intent.speed_max == 16.0
    # status attacks leave intents alone, so they are labelled genuine
    assert not is_falsified(tx, run("const_pos_offset", tx)[1][0])


def test_label_means_false_claim_not_attacker():
    stopped = status_tx(A, 1.0, v=0.0)
    stopped.status.acceleration = 0.0
    o = run("const_speed", stopped, const_speed=0.0)[1][0]
    assert not is_falsified(stopped, o)       # "I am stopped" from a stopped car is true
    assert AttackLabel.GHOST_SYBIL == CATALOGUE["ghost_sybil"].type_id
