"""Lanelet2 road geometry in AWSIM's map frame, for conflict analysis.

Wang et al. reduce a two-vehicle interaction to 1-D motion along each
vehicle's path towards a fixed conflict zone. This module supplies that
reduction from the Autoware lanelet2 map:

  * lane matching   (x, y, heading) -> (lanelet, arc length along its centerline)
  * path tracking   a vehicle's sequence of traversed lanelets, linked by the
                    routing graph, with a single arc-length coordinate
  * conflict zones  where two paths' lanelets overlap (crossings, merges,
                    turns across oncoming traffic): the interval of each path's
                    arc length that lies inside the other lane

Coordinates: Autoware maps store each point's map-frame position in the
`local_x` / `local_y` tags (the MGRS grid-cell offset), which is the frame of
/awsim/ground_truth/actors. They replace lanelet2's own projection on load.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from matplotlib.path import Path as Polygon

DEFAULT_MAP = "/map/lanelet2_map.osm"


@dataclass
class Lane:
    id: int
    center: np.ndarray            # (N, 2) centerline
    arc: np.ndarray               # (N,) cumulative arc length
    polygon: Polygon              # lane area (left bound + reversed right bound)
    bbox: Tuple[float, float, float, float]
    speed_limit: float            # m/s
    turn: str                     # "", "left", "right", "straight"
    following: List[int] = field(default_factory=list)
    conflicting: List[int] = field(default_factory=list)
    stops: List[Tuple[int, float]] = field(default_factory=list)   # (traffic_light regulatory element id, stop-line arc)

    @property
    def length(self) -> float:
        return float(self.arc[-1])

    def project(self, x: float, y: float) -> Tuple[float, float, float]:
        """(arc length, signed lateral offset, centerline heading) of the closest point."""
        a, b = self.center[:-1], self.center[1:]
        d = b - a
        seg2 = np.maximum((d * d).sum(1), 1e-12)
        t = np.clip(((np.array([x, y]) - a) * d).sum(1) / seg2, 0.0, 1.0)
        proj = a + d * t[:, None]
        dist2 = ((proj - (x, y)) ** 2).sum(1)
        i = int(np.argmin(dist2))
        heading = math.atan2(d[i, 1], d[i, 0])
        side = d[i, 0] * (y - a[i, 1]) - d[i, 1] * (x - a[i, 0])
        return float(self.arc[i] + t[i] * math.sqrt(seg2[i])), math.copysign(math.sqrt(dist2[i]), side), heading

    def contains(self, pts: np.ndarray) -> np.ndarray:
        return self.polygon.contains_points(pts)


def _angle_diff(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


class LaneMap:
    def __init__(self, path: str = DEFAULT_MAP):
        import lanelet2
        from lanelet2.io import Origin
        from lanelet2.projection import UtmProjector

        lmap, _ = lanelet2.io.loadRobust(path, UtmProjector(Origin(35.68, 139.69)))
        for p in lmap.pointLayer:
            if "local_x" in p.attributes:
                p.x, p.y = float(p.attributes["local_x"]), float(p.attributes["local_y"])
        rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                              lanelet2.traffic_rules.Participants.Vehicle)
        graph = lanelet2.routing.RoutingGraph(lmap, rules)

        self.lanes: Dict[int, Lane] = {}
        for ll in lmap.laneletLayer:
            if ll.attributes["subtype"] != "road":
                continue
            c = np.array([(p.x, p.y) for p in ll.centerline])
            arc = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(c, axis=0).T))))
            poly = np.array([(p.x, p.y) for p in ll.leftBound] + [(p.x, p.y) for p in reversed(ll.rightBound)])
            attrs = ll.attributes
            self.lanes[ll.id] = Lane(
                id=ll.id, center=c, arc=arc, polygon=Polygon(poly),
                bbox=(poly[:, 0].min(), poly[:, 1].min(), poly[:, 0].max(), poly[:, 1].max()),
                speed_limit=float(attrs["speed_limit"]) / 3.6 if "speed_limit" in attrs else 0.0,
                turn=attrs["turn_direction"] if "turn_direction" in attrs else "",
                following=[x.id for x in graph.following(ll)],
                conflicting=[x.id for x in graph.conflicting(ll)])
            lane = self.lanes[ll.id]
            for tl in ll.trafficLights():
                if tl.stopLine is not None:
                    mx = float(np.mean([p.x for p in tl.stopLine]))
                    my = float(np.mean([p.y for p in tl.stopLine]))
                    stop = min(max(lane.project(mx, my)[0], 0.0), lane.length)
                else:
                    stop = lane.length
                lane.stops.append((tl.id, stop))
        for lane in self.lanes.values():
            lane.following = [i for i in lane.following if i in self.lanes]
            lane.conflicting = [i for i in lane.conflicting if i in self.lanes]
        self._zone_cache: Dict[Tuple[int, int], Optional[Tuple[float, float]]] = {}

    # -- matching ---------------------------------------------------------------

    def candidates(self, x: float, y: float, heading: float, max_heading: float = 0.6,
                   max_offset: float = 2.5) -> List[Tuple[float, int, float]]:
        """Lanes the pose could be on: (score, lane id, arc), best first.
        Score = lateral offset + 5 m per radian of heading mismatch."""
        out = []
        for lane in self.lanes.values():
            x0, y0, x1, y1 = lane.bbox
            if not (x0 - max_offset <= x <= x1 + max_offset and y0 - max_offset <= y <= y1 + max_offset):
                continue
            arc, off, h = lane.project(x, y)
            dh = _angle_diff(heading, h)
            if abs(off) <= max_offset and dh <= max_heading and -1.0 <= arc <= lane.length + 1.0:
                out.append((abs(off) + 5.0 * dh, lane.id, arc))
        return sorted(out)

    # -- conflict zones -----------------------------------------------------------

    def zone_on(self, lane_id: int, other_id: int, clearance: float = 2.0,
                step: float = 0.25) -> Optional[Tuple[float, float]]:
        """Arc-length interval of `lane_id`'s centerline where a vehicle on it
        would touch a vehicle on `other_id`: centerline points within
        `clearance` (= sum of the two half-widths, ~1.8 m for cars, plus margin)
        of the other lane's centerline. This is the swept-path intersection.

        Lane POLYGON overlap is not used: at intersections lanelet areas overlap
        well beyond where bodies can touch (stop lines inside the crossing lane's
        area), which made vehicles waiting at a stop line count as "in the zone"
        for minutes."""
        key = (lane_id, other_id)
        if key not in self._zone_cache:
            lane, other = self.lanes[lane_id], self.lanes[other_id]
            s = np.arange(0.0, lane.length + 1e-9, step)
            pts = np.column_stack([np.interp(s, lane.arc, lane.center[:, 0]), np.interp(s, lane.arc, lane.center[:, 1])])
            a, d = other.center[:-1], np.diff(other.center, axis=0)
            seg2 = np.maximum((d * d).sum(1), 1e-12)
            rel = pts[:, None, :] - a[None, :, :]
            t = np.clip((rel * d[None]).sum(2) / seg2[None], 0.0, 1.0)
            dist = np.sqrt(((rel - t[..., None] * d[None]) ** 2).sum(2)).min(1)
            close = dist <= clearance
            self._zone_cache[key] = (float(s[close].min()), float(s[close].max())) if close.any() else None
        return self._zone_cache[key]


# ---------------------------------------------------------------------------
# Paths: a vehicle's traversed lanelets with one arc-length coordinate
# ---------------------------------------------------------------------------

@dataclass
class TrackedPath:
    lanes: List[int] = field(default_factory=list)
    offsets: List[float] = field(default_factory=list)   # path arc length at each lane's start
    samples: List[Tuple[float, float, float]] = field(default_factory=list)   # (t, path arc of centre, speed)

    def lane_index(self, lane_id: int) -> int:
        return self.lanes.index(lane_id)


def track_paths(lmap: LaneMap, track: Sequence[Tuple[float, float, float, float, float]]) -> List[TrackedPath]:
    """Split one vehicle's ground-truth track [(t, x, y, heading, speed)] into
    lanelet paths. Continuity rule: stay on the current lane while it remains a
    candidate, otherwise move to a candidate among its successors (up to two
    hops); anything else starts a new path (teleport, lost match)."""
    paths: List[TrackedPath] = []
    cur: Optional[TrackedPath] = None
    for t, x, y, h, v in track:
        cands = lmap.candidates(x, y, h)
        if not cands:
            cur = None
            continue
        by_id = {lid: arc for _, lid, arc in cands}
        nxt = None
        if cur is not None:
            last = cur.lanes[-1]
            at_end = last in by_id and by_id[last] >= lmap.lanes[last].length - 0.5
            succ_matched = any(lid in by_id for lid in lmap.lanes[last].following)
            if last in by_id and not (at_end and succ_matched):
                nxt = (last, by_id[last])
            else:
                hop1 = lmap.lanes[last].following
                hop2 = [b for a in hop1 for b in lmap.lanes[a].following]
                for lid in hop1 + hop2:
                    if lid in by_id:
                        if lid in hop2:                    # skipped a short lane in one frame
                            mid = next(a for a in hop1 if lid in lmap.lanes[a].following)
                            cur.offsets.append(cur.offsets[-1] + lmap.lanes[cur.lanes[-1]].length)
                            cur.lanes.append(mid)
                        cur.offsets.append(cur.offsets[-1] + lmap.lanes[cur.lanes[-1]].length)
                        cur.lanes.append(lid)
                        nxt = (lid, by_id[lid])
                        break
        if nxt is None:
            _, lid, arc = cands[0]
            cur = TrackedPath(lanes=[lid], offsets=[0.0])
            paths.append(cur)
            nxt = (lid, arc)
        lid, arc = nxt
        cur.samples.append((t, cur.offsets[cur.lanes.index(lid)] + arc, v))
    return paths


@dataclass(frozen=True)
class Zone:
    """A conflict zone between two paths, as arc-length intervals on each."""
    lane_a: int
    lane_b: int
    a_in: float
    a_out: float
    b_in: float
    b_out: float


def conflict_zones(lmap: LaneMap, pa: TrackedPath, pb: TrackedPath, min_len: float = 0.5) -> List[Zone]:
    """Zones where path A's lanes overlap path B's lanes. Overlapping pieces on
    consecutive lanes of the same path are merged into one zone."""
    raw = []
    for ia, la in enumerate(pa.lanes):
        conf = set(lmap.lanes[la].conflicting)
        for ib, lb in enumerate(pb.lanes):
            if lb not in conf:
                continue
            za, zb = lmap.zone_on(la, lb), lmap.zone_on(lb, la)
            if za is None or zb is None or za[1] - za[0] < min_len or zb[1] - zb[0] < min_len:
                continue
            raw.append(Zone(la, lb, pa.offsets[ia] + za[0], pa.offsets[ia] + za[1],
                            pb.offsets[ib] + zb[0], pb.offsets[ib] + zb[1]))
    raw.sort(key=lambda z: z.a_in)
    merged: List[Zone] = []
    for z in raw:
        if merged and z.a_in <= merged[-1].a_out + 1.0 and \
                min(z.b_out, merged[-1].b_out) + 1.0 >= max(z.b_in, merged[-1].b_in):
            m = merged[-1]
            merged[-1] = Zone(m.lane_a, m.lane_b, m.a_in, max(m.a_out, z.a_out),
                              min(m.b_in, z.b_in), max(m.b_out, z.b_out))
        else:
            merged.append(z)
    return merged
