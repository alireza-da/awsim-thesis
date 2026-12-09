"""Longitudinal controller of Wang et al., Section V, equations (35)-(39).

Given the decision of rule (23) the ego applies a constant input:

    merge ahead   u = a_max,2                                             (36)
    merge behind  the input that brings the ego's front to the zone edge
                  exactly when the remote clears it under its slowest
                  admissible motion, i.e. at t_q1                         (37)-(39)

The input is recomputed from every new status, so "constant" means constant
between updates. Pure and ROS-free so it can be unit-tested.

Extensions beyond the paper, matching cav_v2x.conflict:

  * t_q1 = inf (a remote that may stop never certainly clears the zone):
    merging behind means stopping at the zone edge, which is Case 1, (37).
  * HOLD: rule (23) gives no action when the state is in neither green set.
    The proposal's Hold/Wait action is implemented as the same stop-at-the-edge
    input. It is a fallback, NOT a guarantee: outside Q green the ego may be
    unable to stop in time, and the result is then clamped at a_min,2.
  * `margin`: stop / arrive this far before the zone edge. 0 is the paper.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

from .conflict import AHEAD, BEHIND, Limits

HOLD = "hold"


def stop_accel(r2: float, v2: float, ego: Limits, margin: float = 0.0) -> float:
    """(37): constant deceleration that stops the ego's front `margin` before the zone edge."""
    if v2 <= 0.0:
        return 0.0
    d = r2 - margin
    if d <= 0.0:
        return ego.a_min
    return max(ego.a_min, -v2 * v2 / (2.0 * d))


def merge_behind_accel(r2: float, v2: float, tq1: float, ego: Limits, margin: float = 0.0) -> float:
    """(37)-(39): input for the ego's front to reach the zone edge at time tq1.

    r2  distance of the ego's front to the zone edge, m
    v2  ego speed, m/s
    tq1 time until the remote has cleared the zone under its slowest motion, s (may be inf)
    """
    if tq1 <= 0.0 or r2 <= 0.0:
        # The remote is already through (or, outside Q green, the ego is
        # already in the zone): nothing to wait for.
        return ego.a_max
    d = r2 - margin
    if math.isinf(tq1) or d <= 0.5 * tq1 * v2:
        return stop_accel(r2, v2, ego, margin)                  # Case 1

    # Case 2: no need to stop. Constant input covering d in exactly tq1.
    u = 2.0 * (d - v2 * tq1) / (tq1 * tq1)
    if u <= ego.a_max and v2 + u * tq1 <= ego.v_max:
        return max(u, ego.a_min)                                # first branch of (38) and (39)
    # Second branch of (39): accelerate to v_max, then cruise, arriving at tq1.
    slack = tq1 * ego.v_max - d
    if slack > 0.0:
        u = (ego.v_max - v2) ** 2 / (2.0 * slack)
        if u <= ego.a_max:
            return u
    return ego.a_max                                            # cannot arrive by tq1 anyway


def command(decision: Optional[str], r2: float, v2: float, tq1: float, ego: Limits,
            margin: float = 0.0) -> Tuple[float, str]:
    """(35): (acceleration, action) for a decision of rule (23); None -> HOLD."""
    if decision == AHEAD:
        return ego.a_max, AHEAD                                 # (36)
    if decision == BEHIND:
        return merge_behind_accel(r2, v2, tq1, ego, margin), BEHIND
    return stop_accel(r2, v2, ego, margin), HOLD
