"""Online reduction of "ego on its route, remote somewhere on the map" to
Wang's 1-D state (r1, r2, s1, s2) for every conflict zone they may share.

tools/conflict_baseline.py does this in hindsight, with the lanes each vehicle
really drove. Online the remote's future route is unknown, so every lane
sequence it could follow within the horizon is considered (route uncertainty
handled conservatively: one encounter per reachable zone).

Works on anything shaped like cav_v2x.lanemap.LaneMap (`lanes[id].length`,
`.following`, `.conflicting`, `candidates()`, `zone_on()`), so it is testable
without lanelet2.

Not covered: a remote on the ego's OWN lane (car following). Lanes do not
conflict with themselves, so no zone is produced; the charts are about
crossing and merging paths.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from .lanemap import TrackedPath, conflict_zones


class EgoRoute:
    """The ego's lane sequence with one arc-length coordinate."""

    def __init__(self, lmap, lanes: Sequence[int]):
        if not lanes:
            raise ValueError("empty route")
        missing = [l for l in lanes if l not in lmap.lanes]
        if missing:
            raise ValueError(f"route lanelets not in the map: {missing}")
        offsets, s = [], 0.0
        for lid in lanes:
            offsets.append(s)
            s += lmap.lanes[lid].length
        self.path = TrackedPath(lanes=list(lanes), offsets=offsets)
        self.length = s
        self._index: Dict[int, List[int]] = {}
        for i, lid in enumerate(lanes):
            self._index.setdefault(lid, []).append(i)
        # (traffic_light id, route arc of its stop line, turn of that lane), in route order
        self.stops = [(g, off + a, lmap.lanes[lid].turn)
                      for lid, off in zip(lanes, offsets) for g, a in getattr(lmap.lanes[lid], "stops", ())]

    def locate(self, lmap, x: float, y: float, heading: float, hint: Optional[float] = None) -> Optional[float]:
        """Route arc length of a pose, or None if it matches no route lane.
        `hint` (the previous result) resolves lanes that overlap or repeat."""
        best = None
        for score, lid, arc in lmap.candidates(x, y, heading):
            for i in self._index.get(lid, ()):
                s = self.path.offsets[i] + arc
                cost = score if hint is None else abs(s - hint)
                if best is None or cost < best[0]:
                    best = (cost, s)
        return None if best is None else best[1]


def straight_route(lmap, start_lane: int, hops: int = 25) -> List[int]:
    """Fallback route: follow successors, preferring straight continuations.
    Mirrors the intent of ClaudeBridge's RouteBuilder but on the lanelet graph,
    so it is NOT guaranteed to equal the route the ego actually drives; pass
    the real lanelet ids (tools/ego_route.py) for experiments."""
    lanes = [start_lane]
    for _ in range(hops):
        nxt = [l for l in lmap.lanes[lanes[-1]].following if l not in lanes]
        if not nxt:
            break
        straight = [l for l in nxt if lmap.lanes[l].turn in ("", "straight")]
        lanes.append((straight or nxt)[0])
    return lanes


def branches(lmap, lane_id: int, arc: float, horizon_m: float, max_branches: int = 32) -> List[List[int]]:
    """Every lane sequence a vehicle at `arc` on `lane_id` can follow until it
    has `horizon_m` of road ahead (or the road ends)."""
    out: List[List[int]] = []

    def walk(seq: List[int], ahead: float):
        if len(out) >= max_branches:
            return
        nxt = [l for l in lmap.lanes[seq[-1]].following if l not in seq]
        if ahead >= horizon_m or not nxt:
            out.append(seq)
            return
        for l in nxt:
            walk(seq + [l], ahead + lmap.lanes[l].length)

    walk([lane_id], lmap.lanes[lane_id].length - arc)
    return out


@dataclass(frozen=True)
class Encounter:
    """One conflict zone shared by the ego's route and a possible remote path."""
    lane_ego: int
    lane_remote: int
    r1: float       # remote FRONT to its zone entry, m (<= 0: inside)
    s1: float       # zone length along the remote's path + remote length
    r2: float       # ego FRONT to its zone entry, m
    s2: float       # zone length along the ego's path + ego length
    # Signal stop lines on the remote's path between its front and the zone:
    # ((traffic_light id, distance from the remote's front, turn of that lane), ...)
    stops: Tuple[Tuple[int, float, str], ...] = ()


def encounters(lmap, route: EgoRoute, ego_arc: float, ego_length: float,
               starts: Sequence[Tuple[int, float]], remote_length: float,
               horizon_m: float = 100.0) -> List[Encounter]:
    """Zones ahead of both vehicles, nearest to the ego first.

    ego_arc   route arc length of the ego's CENTRE
    starts    lane matches of the remote's CENTRE: [(lane id, arc on that lane)]
    A zone reachable along several remote paths is reported once, with the
    path that puts the remote closest to it.
    """
    best: Dict[Tuple[int, int], Encounter] = {}
    for lane_id, arc in starts:
        for seq in branches(lmap, lane_id, arc, horizon_m + remote_length):
            offsets, s = [], 0.0
            for lid in seq:
                offsets.append(s)
                s += lmap.lanes[lid].length
            for z in conflict_zones(lmap, route.path, TrackedPath(lanes=seq, offsets=offsets)):
                s2 = (z.a_out - z.a_in) + ego_length
                s1 = (z.b_out - z.b_in) + remote_length
                r2 = z.a_in - (ego_arc + 0.5 * ego_length)
                r1 = z.b_in - (arc + 0.5 * remote_length)
                if r2 < -s2 or r1 < -s1:            # one of them is already through
                    continue
                if r2 > horizon_m or r1 > horizon_m:
                    continue
                key = (z.lane_a, z.lane_b)
                front = arc + 0.5 * remote_length
                stops = tuple((g, off + a - front, lmap.lanes[lid].turn)
                              for lid, off in zip(seq, offsets) for g, a in getattr(lmap.lanes[lid], "stops", ())
                              if -0.5 <= off + a - front and off + a <= z.b_in + 0.5)
                if key not in best or r1 < best[key].r1:
                    best[key] = Encounter(z.lane_a, z.lane_b, r1, s1, r2, s2, stops)
    return sorted(best.values(), key=lambda e: e.r2)
