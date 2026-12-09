"""Receiver-side view of the V2X neighbourhood: what one station has HEARD.

Everything in here is a claim. The table knows nothing about ground truth,
physical transmitters or attack labels, and must stay that way: it is the
input of the decision logic and, later, of the trust module.

Pure and ROS-free. The node converts messages to the plain claims below.

Per claimed sender it keeps the newest status and intent and a few counters
that cost nothing to collect and are obvious trust features later (sequence
gaps, non-increasing stamps, malformed intents).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Dict, List, Optional


@dataclass(frozen=True)
class StatusClaim:
    sender_id: int
    msg_count: int
    stamp: float            # claimed generation time, sim seconds
    x: float                # map frame, m
    y: float
    heading: float          # rad
    speed: float            # m/s
    acceleration: float     # m/s^2
    yaw_rate: float         # rad/s
    length: float           # m
    width: float            # m

    def advanced(self, dt: float) -> "StatusClaim":
        """Dead-reckoned to stamp + dt at constant speed and heading (dt is one message period at most)."""
        if dt <= 0.0:
            return self
        d = max(0.0, self.speed) * dt
        return replace(self, stamp=self.stamp + dt,
                       x=self.x + d * math.cos(self.heading), y=self.y + d * math.sin(self.heading))


@dataclass(frozen=True)
class IntentClaim:
    sender_id: int
    msg_count: int
    stamp: float            # start of the interval
    valid_until: float
    speed_min: float
    speed_max: float
    accel_min: float
    accel_max: float

    def well_formed(self) -> bool:
        vals = (self.stamp, self.valid_until, self.speed_min, self.speed_max, self.accel_min, self.accel_max)
        return (all(math.isfinite(v) for v in vals) and self.valid_until > self.stamp
                and 0.0 <= self.speed_min <= self.speed_max and self.accel_min <= self.accel_max)


@dataclass
class Neighbor:
    sender_id: int
    status: Optional[StatusClaim] = None
    status_rx: float = 0.0          # receive time of `status`
    intent: Optional[IntentClaim] = None
    intent_rx: float = 0.0
    n_status: int = 0               # accepted
    n_intent: int = 0
    gaps: int = 0                   # missing msg_count values (loss, or a sender skipping)
    not_newer: int = 0              # messages whose stamp did not advance (reordering, replay)
    malformed: int = 0              # intents with inconsistent bounds


def _gap(prev_count: int, count: int) -> int:
    return max(0, ((count - prev_count) & 0xFFFFFFFF) - 1)


class NeighborTable:
    def __init__(self):
        self.neighbors: Dict[int, Neighbor] = {}

    def _get(self, sid: int) -> Neighbor:
        nb = self.neighbors.get(sid)
        if nb is None:
            nb = self.neighbors[sid] = Neighbor(sid)
        return nb

    def on_status(self, c: StatusClaim, rx_time: float) -> bool:
        """Adopt a status if it is newer than the one held. Returns whether it was adopted."""
        nb = self._get(c.sender_id)
        if nb.status is not None:
            if c.stamp <= nb.status.stamp:
                nb.not_newer += 1
                return False
            nb.gaps += _gap(nb.status.msg_count, c.msg_count)
        nb.status, nb.status_rx = c, rx_time
        nb.n_status += 1
        return True

    def on_intent(self, c: IntentClaim, rx_time: float) -> bool:
        nb = self._get(c.sender_id)
        if not c.well_formed():
            nb.malformed += 1
            return False
        if nb.intent is not None:
            if c.stamp <= nb.intent.stamp:
                nb.not_newer += 1
                return False
            nb.gaps += _gap(nb.intent.msg_count, c.msg_count)
        nb.intent, nb.intent_rx = c, rx_time
        nb.n_intent += 1
        return True

    def fresh(self, now: float, max_age_s: float) -> List[Neighbor]:
        """Neighbours whose newest status is at most max_age_s old (by its claimed stamp)."""
        return [nb for nb in self.neighbors.values()
                if nb.status is not None and now - nb.status.stamp <= max_age_s]

    @staticmethod
    def intent_at(nb: Neighbor, now: float) -> Optional[IntentClaim]:
        """The neighbour's intent if its interval covers `now`, else None (status-only fallback)."""
        i = nb.intent
        return i if i is not None and i.stamp <= now <= i.valid_until else None

    def prune(self, now: float, forget_after_s: float):
        """Forget senders not heard for forget_after_s (despawned, out of range)."""
        for sid in [s for s, nb in self.neighbors.items()
                    if now - max(nb.status_rx, nb.intent_rx) > forget_after_s]:
            del self.neighbors[sid]
