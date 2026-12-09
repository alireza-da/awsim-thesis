"""Conflict analysis of Wang, Molnar, Orosz et al., "Conflict Analysis for
Cooperative Maneuvering With Status and Intent Sharing via V2X Communication",
IEEE T-IV 8(2), 2023 — referred to below as "the paper".

Two vehicles approach a conflict zone of length L, both of length l, and
s = L + l. Vehicle 1 is the REMOTE vehicle (its input u1 is unknown, only its
bounds), vehicle 2 is the EGO (we choose u2). r_i is the distance of vehicle i
to the near edge of the zone (r_i in [-s, 0] means "in the zone").

    r1' = -v1,  v1' = sat(u1)        r2' = -v2,  v2' = sat(u2)        (1)

The saturation also zeroes deceleration at v_min and acceleration at v_max (2).

Merge ahead,  P: when the remote reaches the zone (r1 = 0) the ego has left it (r2 < -s).
Merge behind, Q: when the remote has left (r1 = -s) the ego has not entered (r2 > 0).

Each is split into green (guaranteed for every u1), yellow (depends on u1)
and red (impossible for every u1) sets, (7)-(12), with closed-form boundaries
(Appendix B):

    Pg: r2 <  p1                 p1 = p(tp(a_max,1)),  p2 = p(tp(a_min,1))
    Py: p1 <= r2 < p2
    Qg: r2 >  q1                 q1 = q(tq(a_min,1)),  q2 = q(tq(a_max,1))
    Qy: q2 <  r2 <= q1

tp(a) / tq(a) is the time the remote needs to reach / clear the zone under
constant input a; p(t) is how far upstream (minus s) the ego may start and still
clear the zone in time t at full throttle; q(t) is how far it travels in time t
braking at a_min,2. This module computes all of them with the two kinematic
primitives `time_to_cover` and `distance_in`, which reproduce (50)-(53) and
(56)-(59) exactly and extend them gracefully to cases the paper excludes:

  * v_min,1 = 0 (urban traffic may stop): a remote braking at a_min,1 may never
    arrive, tp/tq = inf, so p2 = inf and q1 = the ego's braking distance.
  * remote speed outside [v_min,1, v_max,1] (real data): the saturation
    applies, i.e. it cannot accelerate above v_max nor brake below v_min.

Intent (Definition 2) narrows the remote's limits to [v_lo, v_hi] x [a_lo, a_hi];
the same formulas with those limits give the barred sets (24)-(29).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Optional

INF = math.inf

GREEN, YELLOW, RED = "g", "y", "r"
AHEAD, BEHIND = "merge_ahead", "merge_behind"


@dataclass(frozen=True)
class Limits:
    """Acceleration and speed limits of one vehicle (Table I)."""
    a_min: float
    a_max: float
    v_min: float
    v_max: float

    def __post_init__(self):
        if not (self.a_min < 0 < self.a_max):
            raise ValueError(f"need a_min < 0 < a_max, got {self.a_min}, {self.a_max}")
        if not (0 <= self.v_min < self.v_max):
            raise ValueError(f"need 0 <= v_min < v_max, got {self.v_min}, {self.v_max}")


@dataclass(frozen=True)
class Intent:
    """Definition 2: v1(t) in [v_lo, v_hi], u1(t) in [a_lo, a_hi] over the horizon."""
    v_lo: float
    v_hi: float
    a_lo: float
    a_hi: float

    def restrict(self, lim: Limits) -> "IntentLimits":
        """The remote's effective limits under this intent, clipped to its physical limits."""
        return IntentLimits(a_min=max(self.a_lo, lim.a_min), a_max=min(self.a_hi, lim.a_max),
                            v_min=max(self.v_lo, lim.v_min), v_max=min(self.v_hi, lim.v_max))


@dataclass(frozen=True)
class IntentLimits:
    """Like Limits but allows a_min = a_max or a sign-definite range (deterministic intent)."""
    a_min: float
    a_max: float
    v_min: float
    v_max: float


@dataclass(frozen=True)
class Scenario:
    L: float              # conflict zone length, m
    l: float              # vehicle length, m
    remote: Limits        # vehicle 1
    ego: Limits           # vehicle 2
    # Generalisation for real road geometry, where each path crosses the zone
    # over a different length and the vehicles differ in length: s_i = L_i + l_i
    # is how far vehicle i's front travels from entering the zone until its rear
    # has left it. None = the paper's single s = L + l for both.
    s1: Optional[float] = None
    s2: Optional[float] = None

    @property
    def s(self) -> float:
        return self.L + self.l

    @property
    def s_remote(self) -> float:
        return self.s if self.s1 is None else self.s1

    @property
    def s_ego(self) -> float:
        return self.s if self.s2 is None else self.s2


# Table I of the paper.
TABLE_I = Scenario(L=20.0, l=5.0,
                   remote=Limits(a_min=-4.0, a_max=2.0, v_min=20.0, v_max=35.0),
                   ego=Limits(a_min=-8.0, a_max=4.0, v_min=0.0, v_max=35.0))


# --------------------------------------------------------------------------
# Kinematic primitives for model (1)-(2) under a constant input
# --------------------------------------------------------------------------

def _effective_accel(v: float, a: float, v_min: float, v_max: float) -> float:
    if a > 0 and v >= v_max:
        return 0.0
    if a < 0 and v <= v_min:
        return 0.0
    return a


def time_to_cover(d: float, v: float, a: float, v_min: float, v_max: float) -> float:
    """Time to travel distance d >= 0 from speed v under constant input a,
    saturated at [v_min, v_max]. INF if the vehicle stops first.

    With d = r1 this is tp(a), (51)-(53); with d = r1 + s it is tq(a), (57)-(59).
    """
    if d <= 0:
        return 0.0
    a = _effective_accel(v, a, v_min, v_max)
    if a == 0:
        return d / v if v > 0 else INF
    v_sat = v_max if a > 0 else v_min
    d_sat = (v_sat * v_sat - v * v) / (2 * a)      # distance until the speed saturates
    if d <= d_sat:
        return (math.sqrt(max(v * v + 2 * a * d, 0.0)) - v) / a
    if v_sat <= 0:
        return INF                                   # stops before covering d
    return (v_sat - v) / a + (d - d_sat) / v_sat


def distance_in(t: float, v: float, a: float, v_min: float, v_max: float) -> float:
    """Distance travelled in time t >= 0 from speed v under constant input a,
    saturated at [v_min, v_max]. t may be INF."""
    if t <= 0:
        return 0.0
    a = _effective_accel(v, a, v_min, v_max)
    if a == 0:
        return v * t if v > 0 else 0.0
    v_sat = v_max if a > 0 else v_min
    t_sat = (v_sat - v) / a
    if t <= t_sat:
        return v * t + 0.5 * a * t * t
    d_sat = (v_sat * v_sat - v * v) / (2 * a)
    return d_sat + (v_sat * (t - t_sat) if v_sat > 0 else 0.0)


# --------------------------------------------------------------------------
# Boundaries (Appendix B)
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class Boundaries:
    p1: float
    p2: float
    q1: float
    q2: float
    tp1: float
    tp2: float
    tq1: float
    tq2: float


def boundaries(scn: Scenario, r1: float, v1: float, v2: float,
               intent: Optional[Intent] = None) -> Boundaries:
    """p1, p2, q1, q2 at (r1, v1, v2); with `intent`, the barred versions."""
    rem = intent.restrict(scn.remote) if intent else scn.remote
    ego, s1, s2 = scn.ego, scn.s_remote, scn.s_ego

    def tp(a):  # remote reaches the zone
        return time_to_cover(r1, v1, a, rem.v_min, rem.v_max)

    def tq(a):  # remote's rear leaves the zone
        return time_to_cover(r1 + s1, v1, a, rem.v_min, rem.v_max)

    def p(t):   # (50): latest start for the ego's rear to be past the zone after t at full throttle
        return distance_in(t, v2, ego.a_max, ego.v_min, ego.v_max) - s2

    def q(t):   # (56): distance the ego covers in t braking as hard as it can
        return distance_in(t, v2, ego.a_min, ego.v_min, ego.v_max)

    tp1, tp2 = tp(rem.a_max), tp(rem.a_min)
    tq1, tq2 = tq(rem.a_min), tq(rem.a_max)
    return Boundaries(p1=p(tp1), p2=p(tp2), q1=q(tq1), q2=q(tq2), tp1=tp1, tp2=tp2, tq1=tq1, tq2=tq2)


# --------------------------------------------------------------------------
# Regions, unified chart, decision rule
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class Classification:
    P: str               # GREEN / YELLOW / RED w.r.t. merge ahead
    Q: str               # GREEN / YELLOW / RED w.r.t. merge behind
    unified: str         # Section III-A colour combination
    decision: Optional[str]   # (23): AHEAD, BEHIND, or None if no guaranteed choice
    b: Boundaries


def classify(scn: Scenario, r1: float, v1: float, r2: float, v2: float,
             intent: Optional[Intent] = None) -> Classification:
    b = boundaries(scn, r1, v1, v2, intent)
    if r1 < -scn.s_remote:
        # Outside the paper's state space: the remote has already cleared the
        # zone, so the pair can no longer conflict and the ego is "behind".
        return Classification(P=RED, Q=GREEN, unified=GREEN, decision=BEHIND, b=b)
    if r1 <= 0 and r2 >= -scn.s_ego:
        P = RED                                  # remote at/in the zone, ego not through: (P) impossible
    elif r2 < b.p1:
        P = GREEN                                # (14)
    elif r2 < b.p2:
        P = YELLOW                               # (15)
    else:
        P = RED                                  # (16)
    if r2 > b.q1:
        Q = GREEN                                # (17)
    elif r2 > b.q2:
        Q = YELLOW                               # (18)
    else:
        Q = RED                                  # (19)
    unified = GREEN if GREEN in (P, Q) else YELLOW if YELLOW in (P, Q) else RED
    decision = AHEAD if P == GREEN else BEHIND if Q == GREEN else None
    return Classification(P=P, Q=Q, unified=unified, decision=decision, b=b)


# --------------------------------------------------------------------------
# Theorem 1: communication range
# --------------------------------------------------------------------------

def comm_range(scn: Scenario) -> float:
    """r1* of (20)-(22): status received at r1 >= r1* guarantees x in Pg u Qg."""
    s, rem, ego = scn.s, scn.remote, scn.ego
    if s * ego.a_max <= 0.5 * ego.v_max ** 2:
        r_a = math.sqrt(2 * s / ego.a_max) * rem.v_max
    else:
        r_a = (s + ego.v_max ** 2 / (2 * ego.a_max)) * rem.v_max / ego.v_max
    r_b = (s - ego.v_max ** 2 / (2 * ego.a_min)) * rem.v_max / ego.v_max
    return max(r_a, r_b)


def with_remote(scn: Scenario, **kw) -> Scenario:
    """Copy of the scenario with some remote limits replaced."""
    return replace(scn, remote=replace(scn.remote, **kw))
