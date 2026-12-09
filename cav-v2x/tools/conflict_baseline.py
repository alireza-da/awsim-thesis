#!/usr/bin/env python3
"""Honest two-vehicle baseline: Wang's conflict charts on real AWSIM traffic.

Every pair of vehicles whose (actually traversed) lanelet paths overlap
gives a conflict zone. Along each path the pair reduces to Wang's 1-D model:
r = distance of the vehicle's FRONT to the zone entry, s = zone length along
its path + its own length. For every ground-truth frame before either vehicle
enters, the state is classified with the charts, once with each vehicle in
the ego role, both status-only and with the remote's broadcast intent.

The charts make falsifiable claims, checked against what happened next:

    P red  (merge ahead impossible for every u1, u2)  ->  the ego-role vehicle must NOT go first
    Q red  (merge behind impossible for every u1, u2) ->  the remote must NOT go first

A violation means the model's assumptions failed for that interaction:
limits too tight, intent broken, or the map/path reduction wrong. These are
exactly the false-alarm sources a trust module must not blame on senders.

Paths are taken in hindsight (the lanes each vehicle really drove), which
separates kinematic uncertainty — what the charts model — from route
uncertainty, which they do not.

    ./dev.sh python3 tools/conflict_baseline.py bags/testbed_* [--csv out.csv]
"""
import argparse
import bisect
import csv
import math
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from cav_v2x.actors import actor_from_tracked_object, station_name
from cav_v2x.conflict import AHEAD, BEHIND, GREEN, RED, YELLOW, Intent, Limits, Scenario, classify
from cav_v2x.lanemap import LaneMap, conflict_zones, track_paths

# Urban AWSIM limits, measured (tools/intent_compliance.py): NPC |a| stays within
# 3.5 m/s^2 outside rare kinematic hiccups; speed <= 16.7 m/s; vehicles do stop.
URBAN = Limits(a_min=-3.5, a_max=3.5, v_min=0.0, v_max=17.0)
HORIZON_M = 100.0          # evaluate states with both vehicles within this distance of the zone
MARGIN_M = 0.5             # a "violation" must clear the boundary by this much (20 Hz sampling)


def secs(t):
    return t.sec + t.nanosec * 1e-9


def read_bag(uri):
    topics = ["/awsim/ground_truth/actors", "/v2x/tx"]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    tracks, lengths, intents = defaultdict(list), {}, defaultdict(list)
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, types[topic])
        if topic == topics[0]:
            t = secs(m.header.stamp)
            for o in m.objects:
                a = actor_from_tracked_object(o, t)
                tracks[a.station_id].append((t, a.x, a.y, a.heading, a.speed))
                lengths[a.station_id] = a.length
        elif m.kind == m.INTENT:
            i = m.intent
            intents[i.sender_id].append((secs(i.header.stamp), secs(i.valid_until),
                                         Intent(v_lo=i.speed_min, v_hi=i.speed_max, a_lo=i.accel_min, a_hi=i.accel_max)))
    return tracks, lengths, intents


def intent_at(lst, t):
    """Latest intent of a sender that covers time t (the receiver's view, ignoring channel delay)."""
    k = bisect.bisect_right([x[0] for x in lst], t)
    for t0, t1, it in reversed(lst[:k]):
        if t <= t1:
            return it
    return None


@dataclass
class Side:
    sid: int
    t: list            # sample times
    r: list            # front distance to zone entry
    v: list
    s: float           # zone length along path + vehicle length

    def first(self, pred):
        return next((t for t, r in zip(self.t, self.r) if pred(r)), None)


def side(path, zone_in, zone_out, length, sid):
    t, r, v = [], [], []
    for ts, arc, sp in path.samples:
        t.append(ts)
        r.append(zone_in - (arc + 0.5 * length))
        v.append(sp)
    return Side(sid, t, r, v, (zone_out - zone_in) + length)


def outcome(a: Side, b: Side):
    """'a', 'b' (who cleared before the other entered), 'conflict', or None if unobservable."""
    if a.r[0] <= 0 or b.r[0] <= 0:
        return None, None, None                      # a vehicle was already inside when tracking began
    a_in, a_out = a.first(lambda r: r <= 0), a.first(lambda r: r < -a.s)
    b_in, b_out = b.first(lambda r: r <= 0), b.first(lambda r: r < -b.s)
    end_a, end_b = a.t[-1], b.t[-1]
    if a_out is not None and (b_in is None and end_b >= a_out or b_in is not None and a_out <= b_in):
        return "a", a_in, b_in
    if b_out is not None and (a_in is None and end_a >= b_out or a_in is not None and b_out <= a_in):
        return "b", a_in, b_in
    if a_in is not None and b_in is not None:
        # Both entered and neither cleared before the other entered. Only a
        # conflict if the occupancy intervals overlap while BOTH are observed:
        # a path that ends inside the zone (despawn, lane change breaking the
        # path) says nothing about who was there afterwards.
        a_end = a_out if a_out is not None else end_a
        b_end = b_out if b_out is not None else end_b
        if b_in <= a_end and a_in <= b_end:
            return "conflict", a_in, b_in
    return None, a_in, b_in


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--csv", default="", help="write one row per evaluated state")
    ap.add_argument("--a-min", type=float, default=URBAN.a_min, help="braking limit assumed for both vehicles (m/s^2)")
    ap.add_argument("--a-max", type=float, default=URBAN.a_max)
    args = ap.parse_args()
    limits = Limits(a_min=args.a_min, a_max=args.a_max, v_min=URBAN.v_min, v_max=URBAN.v_max)
    print(f"limits: a in [{limits.a_min}, {limits.a_max}] m/s^2, v in [{limits.v_min}, {limits.v_max}] m/s")

    lm = LaneMap()
    stats = Counter()
    colours = {False: Counter(), True: Counter()}
    pq = {False: Counter(), True: Counter()}          # ("P", colour) / ("Q", colour) / ("decision", d)
    viol_examples = []
    rows = []
    for uri in args.bags:
        tracks, lengths, intents = read_bag(uri)
        paths = [(sid, p) for sid, tr in tracks.items() for p in track_paths(lm, tr) if len(p.samples) > 1]
        for i in range(len(paths)):
            for j in range(i + 1, len(paths)):
                (sa, pa), (sb, pb) = paths[i], paths[j]
                if sa == sb:
                    continue
                for z in conflict_zones(lm, pa, pb):
                    A = side(pa, z.a_in, z.a_out, lengths[sa], sa)
                    B = side(pb, z.b_in, z.b_out, lengths[sb], sb)
                    res, a_in, b_in = outcome(A, B)
                    stats["zones"] += 1
                    if res is None:
                        stats["zones without observable outcome"] += 1
                        continue
                    stats[f"outcome {res}"] += 1
                    tb = dict(zip(B.t, zip(B.r, B.v)))
                    t_stop = min(x for x in (a_in, b_in) if x is not None)
                    evaluated = 0
                    for t, ra, va in zip(A.t, A.r, A.v):
                        if t >= t_stop or t not in tb:
                            continue
                        rb, vb = tb[t]
                        if not (0 < ra <= HORIZON_M and 0 < rb <= HORIZON_M):
                            continue
                        evaluated += 1
                        for ego, rem, r2, v2, r1, v1, went_first in (
                                (A, B, ra, va, rb, vb, {"a": "ego", "b": "remote"}.get(res)),
                                (B, A, rb, vb, ra, va, {"b": "ego", "a": "remote"}.get(res))):
                            scn = Scenario(L=0.0, l=0.0, remote=limits, ego=limits, s1=rem.s, s2=ego.s)
                            for with_intent in (False, True):
                                it = intent_at(intents.get(rem.sid, []), t) if with_intent else None
                                if with_intent and it is None:
                                    continue
                                c = classify(scn, r1, v1, r2, v2, it)
                                colours[with_intent][c.unified] += 1
                                pq[with_intent][("P", c.P)] += 1
                                pq[with_intent][("Q", c.Q)] += 1
                                pq[with_intent][("decision", c.decision)] += 1
                                key = "intent" if with_intent else "status"
                                bad = None
                                if went_first == "ego" and c.P == RED and r2 - c.b.p2 > MARGIN_M:
                                    bad = f"P red but ego went first (r2 - p2 = {r2 - c.b.p2:.1f} m)"
                                if went_first == "remote" and c.Q == RED and c.b.q2 - r2 > MARGIN_M:
                                    bad = f"Q red but remote went first (q2 - r2 = {c.b.q2 - r2:.1f} m)"
                                stats[f"{key} states"] += 1
                                if bad:
                                    stats[f"{key} violations"] += 1
                                    if len(viol_examples) < 12:
                                        viol_examples.append(f"{key}: ego {station_name(ego.sid)} vs {station_name(rem.sid)} "
                                                             f"t={t:.2f} r1={r1:.1f} v1={v1:.2f} r2={r2:.1f} v2={v2:.2f} "
                                                             f"s1={rem.s:.1f} s2={ego.s:.1f} {bad}")
                                if args.csv:
                                    rows.append(dict(bag=uri.rsplit("/", 1)[-1], t=round(t, 3), ego=station_name(ego.sid),
                                                     remote=station_name(rem.sid), lane_ego=z.lane_a if ego is A else z.lane_b,
                                                     r1=round(r1, 2), v1=round(v1, 3), r2=round(r2, 2), v2=round(v2, 3),
                                                     s1=round(rem.s, 2), s2=round(ego.s, 2), intent=with_intent,
                                                     P=c.P, Q=c.Q, unified=c.unified, decision=c.decision,
                                                     went_first=went_first or res, violation=bad or ""))
                    if evaluated:
                        stats["zones with evaluated states"] += 1
                        stats[f"evaluated outcome {res}"] += 1

    print(f"{len(args.bags)} bag(s)\n")
    for k in sorted(stats):
        print(f"  {k:42s} {stats[k]}")
    for wi in (False, True):
        tot = sum(colours[wi].values())
        if tot:
            print(f"\n  unified colours, {'with intent' if wi else 'status only'}: " +
                  ", ".join(f"{name} {100 * colours[wi][c] / tot:.1f}%" for c, name in ((GREEN, "green"), (YELLOW, "yellow"), (RED, "red"))) +
                  f"  ({tot} states)")
            cnt = pq[wi]
            share = lambda k: f"{100 * cnt[k] / tot:.1f}%"
            print(f"    merge ahead  P: green {share(('P', GREEN))}, yellow {share(('P', YELLOW))}, red {share(('P', RED))}")
            print(f"    merge behind Q: green {share(('Q', GREEN))}, yellow {share(('Q', YELLOW))}, red {share(('Q', RED))}")
            print(f"    decision (23): merge ahead {share(('decision', AHEAD))}, merge behind {share(('decision', BEHIND))}, "
                  f"none {share(('decision', None))}")
    if viol_examples:
        print("\n  violations (first 12):")
        for v in viol_examples:
            print("   ", v)
    if args.csv and rows:
        with open(args.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print(f"\n  {len(rows)} rows written to {args.csv}")


if __name__ == "__main__":
    sys.exit(main())
