"""Checks of cav_v2x.conflict against the paper's own formulas and numbers.

The `_paper_*` functions are literal transcriptions of Appendix B, written
independently of the module's generic kinematic primitives, so agreement
checks the module's algebra rather than restating it.
"""
import math
import random

import pytest

from cav_v2x.conflict import (AHEAD, BEHIND, GREEN, INF, RED, YELLOW, TABLE_I, Intent, boundaries,
                              classify, comm_range, distance_in, time_to_cover, with_remote)

S = TABLE_I.s
REM, EGO = TABLE_I.remote, TABLE_I.ego


def _paper_tp(a, r1, v1, lim=REM):                 # (51)-(53)
    if a > 0:
        if r1 <= (lim.v_max ** 2 - v1 ** 2) / (2 * a):
            return (math.sqrt(v1 ** 2 + 2 * a * r1) - v1) / a
        return (lim.v_max - v1) / a + (r1 - (lim.v_max ** 2 - v1 ** 2) / (2 * a)) / lim.v_max
    if a == 0:
        return r1 / v1
    if r1 <= -(v1 ** 2 - lim.v_min ** 2) / (2 * a):
        return -(v1 - math.sqrt(v1 ** 2 + 2 * a * r1)) / a
    return -(v1 - lim.v_min) / a + (r1 + (v1 ** 2 - lim.v_min ** 2) / (2 * a)) / lim.v_min


def _paper_tq(a, r1, v1, lim=REM):                 # (57)-(59): same with r1 + s
    return _paper_tp(a, r1 + S, v1, lim)


def _paper_p(t, v2):                               # (50)
    if v2 <= EGO.v_max - t * EGO.a_max:
        return t * v2 + 0.5 * t * t * EGO.a_max - S
    return -(EGO.v_max - v2) ** 2 / (2 * EGO.a_max) + t * EGO.v_max - S


def _paper_q(t, v2):                               # (56)
    if v2 >= -t * EGO.a_min:
        return t * v2 + 0.5 * t * t * EGO.a_min
    return -v2 ** 2 / (2 * EGO.a_min)


def _random_state(rng):
    return (rng.uniform(0.1, 300), rng.uniform(REM.v_min, REM.v_max),
            rng.uniform(-S, 300), rng.uniform(0, EGO.v_max))


def test_boundaries_match_appendix_b_transcription():
    rng = random.Random(1)
    for _ in range(5000):
        r1, v1, _, v2 = _random_state(rng)
        b = boundaries(TABLE_I, r1, v1, v2)
        assert b.tp1 == pytest.approx(_paper_tp(REM.a_max, r1, v1), rel=1e-9)
        assert b.tp2 == pytest.approx(_paper_tp(REM.a_min, r1, v1), rel=1e-9)
        assert b.tq1 == pytest.approx(_paper_tq(REM.a_min, r1, v1), rel=1e-9)
        assert b.tq2 == pytest.approx(_paper_tq(REM.a_max, r1, v1), rel=1e-9)
        assert b.p1 == pytest.approx(_paper_p(b.tp1, v2), abs=1e-9)
        assert b.p2 == pytest.approx(_paper_p(b.tp2, v2), abs=1e-9)
        assert b.q1 == pytest.approx(_paper_q(b.tq1, v2), abs=1e-9)
        assert b.q2 == pytest.approx(_paper_q(b.tq2, v2), abs=1e-9)


def test_boundary_orderings_stated_in_section_iii():
    rng = random.Random(2)
    for _ in range(5000):
        r1, v1, _, v2 = _random_state(rng)
        b = boundaries(TABLE_I, r1, v1, v2)
        assert b.tp2 >= b.tp1 and b.p2 >= b.p1                    # below (16)
        if v2 > -b.tq2 * EGO.a_min:
            assert b.q1 >= b.q2 - 1e-9                            # below (19)
        else:
            assert b.q1 == pytest.approx(b.q2)                    # q1, q2 overlap


def test_theorem_1_range_is_124_m():
    assert comm_range(TABLE_I) == pytest.approx(123.74, abs=0.01)   # paper: "r1* = 124 [m]"


def test_fig_3b_dashed_line():
    # Fig. 3(b), v1 = 28 m/s, r1 = 50 m: q1 and q2 overlap for v2 <= -tq2 * a_min,2 ~ 20 m/s.
    b = boundaries(TABLE_I, 50.0, 28.0, 10.0)
    assert -b.tq2 * EGO.a_min == pytest.approx(19.7, abs=0.05)


def test_theorem_2_intent_shrinks_yellow():
    intent = Intent(v_lo=25, v_hi=30, a_lo=-2, a_hi=1)          # Fig. 6
    rng = random.Random(3)
    for _ in range(5000):
        r1, v1, r2, v2 = _random_state(rng)
        v1 = rng.uniform(intent.v_lo, intent.v_hi)
        b, bi = boundaries(TABLE_I, r1, v1, v2), boundaries(TABLE_I, r1, v1, v2, intent)
        assert bi.p1 >= b.p1 - 1e-9 and bi.p2 <= b.p2 + 1e-9    # (63)
        assert bi.q1 <= b.q1 + 1e-9 and bi.q2 >= b.q2 - 1e-9    # (64)
        c, ci = classify(TABLE_I, r1, v1, r2, v2), classify(TABLE_I, r1, v1, r2, v2, intent)
        if c.unified == GREEN:
            assert ci.unified == GREEN                            # (33)
        if c.P == RED and c.Q == RED:
            assert ci.P == RED and ci.Q == RED                    # (34)


@pytest.mark.parametrize("intent", [Intent(25, 30, 0.5, 0.5), Intent(27, 27, -2, 1)])
def test_corollary_1_deterministic_intent_has_no_yellow(intent):
    rng = random.Random(4)
    for _ in range(2000):
        r1, _, r2, v2 = _random_state(rng)
        v1 = 27.0
        c = classify(TABLE_I, r1, v1, r2, v2, intent)
        assert YELLOW not in (c.P, c.Q)


def test_decision_rule_23():
    # Far upstream ego, remote 200 m out: both choices exist, merge ahead is preferred.
    c = classify(TABLE_I, r1=200, v1=25, r2=-20, v2=30)
    assert c.P == GREEN and c.decision == AHEAD
    # Ego stopped well before the zone, remote close: only merging behind is safe.
    c = classify(TABLE_I, r1=30, v1=25, r2=50, v2=0)
    assert c.P == RED and c.Q == GREEN and c.decision == BEHIND
    # Ego at the zone edge at speed, remote just arriving: unavoidable.
    c = classify(TABLE_I, r1=5, v1=30, r2=2, v2=30)
    assert (c.P, c.Q, c.decision) == (RED, RED, None)


def test_stopping_remote_extension():
    # Urban limits, v_min,1 = 0: a remote braking at a_min,1 may never arrive.
    urban = with_remote(TABLE_I, v_min=0.0)
    b = boundaries(urban, r1=20, v1=5, v2=10)                    # stops within 3.1 m < 20 m
    assert b.tp2 == INF and b.p2 == INF                          # never certain of red w.r.t. P
    assert b.tq1 == INF
    assert b.q1 == pytest.approx(10 ** 2 / (2 * 8))              # merge behind = be able to stop


def test_remote_outside_speed_limits_is_saturated():
    # Real traffic at 8 m/s with v_min,1 = 20: cannot brake further, so the slowest case is cruising.
    assert time_to_cover(80, 8, -4, 20, 35) == pytest.approx(10.0)
    assert distance_in(INF, 0.0, -8, 0, 35) == 0.0


def test_per_vehicle_zone_lengths():
    # s2 (ego) only shifts the merge-ahead boundaries, s1 (remote) only the remote's exit time.
    from dataclasses import replace
    base = boundaries(TABLE_I, 80, 25, 20)
    longer_ego = boundaries(replace(TABLE_I, s2=S + 10), 80, 25, 20)
    assert longer_ego.p1 == pytest.approx(base.p1 - 10) and longer_ego.p2 == pytest.approx(base.p2 - 10)
    assert (longer_ego.q1, longer_ego.q2) == (base.q1, base.q2)
    longer_remote = boundaries(replace(TABLE_I, s1=S + 10), 80, 25, 20)
    assert (longer_remote.p1, longer_remote.p2) == (base.p1, base.p2)
    assert longer_remote.tq1 > base.tq1 and longer_remote.q1 >= base.q1
