"""Traffic signals for the ego (V2I), pure and ROS-free.

AWSIM's V2I publishes the current state of every signal group within 150 m of
the ego on /v2x/traffic_signals (autoware_perception_msgs/TrafficLightGroupArray,
group id = lanelet2 traffic_light regulatory element). It gives colours only,
no timing; SAE J2735 SPaT is the standard message that would carry both.

V2I is treated as TRUSTED infrastructure. Two uses:
  * the ego stops at its own red (and at amber when it can stop comfortably);
  * a remote facing red that can still stop before its stop line is assumed
    not to enter the junction while the light stays red. That is a traffic-law
    assumption about honest drivers; a red-runner (or a lying status) breaks it.
"""
from __future__ import annotations

from typing import Iterable, Optional, Tuple

# autoware_perception_msgs/TrafficLightElement
RED, AMBER, GREEN = 1, 2, 3
CIRCLE, LEFT_ARROW, RIGHT_ARROW, UP_ARROW = 1, 2, 3, 4
_ARROW_FOR_TURN = {"left": LEFT_ARROW, "right": RIGHT_ARROW, "straight": UP_ARROW, "": UP_ARROW}

GO, CAUTION, STOP = "go", "amber", "stop"


def aspect(elements: Iterable[Tuple[int, int]], turn: str) -> Optional[str]:
    """What a group's lit elements [(color, shape)] mean for a lane turning `turn`.
    A green arrow for the turn overrides a red circle. None if nothing usable is lit."""
    elements = list(elements)
    if any(c == GREEN and s == _ARROW_FOR_TURN.get(turn, UP_ARROW) for c, s in elements):
        return GO
    circle = [c for c, s in elements if s == CIRCLE]
    if not circle:
        return STOP if elements else None          # only arrows lit, none for this turn
    if GREEN in circle:
        return GO
    if AMBER in circle:
        return CAUTION
    if RED in circle:
        return STOP
    return None


def can_stop(v: float, d: float, decel: float) -> bool:
    """Can a vehicle at speed v stop within d metres braking at `decel` (> 0)?"""
    if v <= 0.1:
        return d >= -0.5
    return d > 0 and v * v / (2.0 * d) <= decel
