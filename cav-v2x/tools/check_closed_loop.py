#!/usr/bin/env python3
"""Step 5C: closed-loop check of the ego acting on the conflict charts.

Ground truth judges what the ego DID (evaluation only; ego_app never sees it):

  conflicts     both bodies in a shared conflict zone at once
                (zones and first-through outcomes as in conflict_baseline.py)
  PET           post-encroachment time: first vehicle leaves the zone -> second enters
  TTC to zone   while one vehicle occupies the zone, time for the other to reach it
  min distance  centre to centre, around each interaction
  delay         ego time from 50 m before a contested zone to clearing it,
                minus the same distance at cruise speed
  route         completed?, time, longest standstill before the end that is not a
                wait at the ego's own red/amber signal (deadlock if >= 20 s)
  red runs      ego front crossing a stop line on its route while V2I showed it red
                (amber crossings counted apart; legal when it could not stop)
  decisions     /cav/ego/decision action mix, incompatible / off-route ticks
  attacks       from /v2x/ground_truth/labels (5D): attackers that sent falsified messages,
                ticks whose binding pair (the one that set the command) came from a falsified
                sender (attacker or ghost), merge-ahead ticks with a pair from a falsified sender
                (aheadF, possible lures), interactions / conflicts / min PET with attackers

    ./dev.sh python3 tools/check_closed_loop.py bags/testbed_* [--config src/cav_v2x/config/testbed.yaml]

An interaction counts only if both vehicles entered the zone while observed.
"""
import argparse
import json
import math
import statistics
from collections import Counter

import bisect

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from autoware_perception_msgs.msg import TrafficLightGroupArray
from std_msgs.msg import String
from cav_v2x_msgs.msg import AttackLabel

from conflict_baseline import outcome, read_bag, side
from cav_v2x.actors import KIND_EGO, station_id, station_name
from cav_v2x.lanemap import LaneMap, conflict_zones, track_paths
from cav_v2x.route import EgoRoute
from cav_v2x.signals import CAUTION, STOP, aspect
from cav_v2x.tracking import RouteLine, TrackerParams

APPROACH_M = 50.0
CLOSE_PET_S = 5.0
STANDSTILL_V = 0.1
DEADLOCK_S = 20.0


def read_decisions(uri):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/cav/ego/decision"]))
    out = []
    while r.has_next():
        _, data, _ = r.read_next()
        out.append(json.loads(deserialize_message(data, String).data))
    return out


def read_fakes(uri):
    """(transmitters that sent falsified messages, sender ids those messages claimed)."""
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/v2x/ground_truth/labels"]))
    tx, senders = set(), set()
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, AttackLabel)
        if m.attack_type != AttackLabel.GENUINE:
            tx.add(m.transmitter_station_id)
            senders.add(m.sender_id)
    return tx, senders


def binding(d):
    """The pair that set this tick's command (lowest accel with the tick's action), or None."""
    ps = [q for q in d.get("pairs") or [] if q["action"] == d["action"] and q["accel"] is not None]
    return min(ps, key=lambda q: q["accel"]) if ps else None


def read_signals(uri):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    if "/v2x/traffic_signals" not in {t.name for t in r.get_all_topics_and_types()}:
        return None
    r.set_filter(rosbag2_py.StorageFilter(topics=["/v2x/traffic_signals"]))
    out = []
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, TrafficLightGroupArray)
        out.append((m.stamp.sec + m.stamp.nanosec * 1e-9,
                    {g.traffic_light_group_id: [(e.color, e.shape) for e in g.elements] for g in m.traffic_light_groups}))
    return out


def signal_crossings(tracks, lengths, ego, line, stops, signals):
    """(stop arc, aspect when the ego front crossed it) for each route stop line the ego crossed."""
    dense_s = np.arange(0.0, line.length, 0.1)
    dense = np.array([line.point_at(s) for s in dense_s])
    front = [(t, dense_s[int(np.argmin(np.hypot(dense[:, 0] - x, dense[:, 1] - y)))] + 0.5 * lengths[ego])
             for t, x, y, _, _ in tracks[ego]]
    times = [t for t, _ in signals]
    out = []
    for g, s_stop, turn in stops:
        t_cross = next((t for (t0, f0), (t, f) in zip(front, front[1:]) if f0 < s_stop <= f and f - f0 < 3.0), None)
        if t_cross is None:
            continue
        k = bisect.bisect_right(times, t_cross) - 1
        out.append((s_stop, aspect(signals[k][1].get(g, []), turn) if k >= 0 else None))
    return out


def interactions(lm, tracks, lengths, ego):
    """One dict per (ego zone, remote) where both vehicles entered the zone while observed."""
    ego_paths = [p for p in track_paths(lm, tracks[ego]) if len(p.samples) > 1]
    pos = {sid: {t: (x, y) for t, x, y, _, _ in tr} for sid, tr in tracks.items()}
    out = []
    for sid, tr in tracks.items():
        if sid == ego:
            continue
        for pb in track_paths(lm, tr):
            if len(pb.samples) < 2:
                continue
            for pa in ego_paths:
                for z in conflict_zones(lm, pa, pb):
                    A = side(pa, z.a_in, z.a_out, lengths[ego], ego)
                    B = side(pb, z.b_in, z.b_out, lengths[sid], sid)
                    res, a_in, b_in = outcome(A, B)
                    if res is None or a_in is None or b_in is None:
                        continue
                    a_out = A.first(lambda r: r < -A.s) or A.t[-1]
                    b_out = B.first(lambda r: r < -B.s) or B.t[-1]
                    if res == "a":
                        pet = b_in - a_out
                    elif res == "b":
                        pet = a_in - b_out
                    else:
                        pet = -(min(a_out, b_out) - max(a_in, b_in))       # overlap, as a negative PET
                    rb = dict(zip(B.t, zip(B.r, B.v)))
                    ttc, dmin = math.inf, math.inf
                    for t, ra, va in zip(A.t, A.r, A.v):
                        if t not in rb:
                            continue
                        rr, vr = rb[t]
                        if -A.s < ra <= 0 < rr and vr > 0.1:
                            ttc = min(ttc, rr / vr)                    # remote heading into the occupied zone
                        if -B.s < rr <= 0 < ra and va > 0.1:
                            ttc = min(ttc, ra / va)                    # ego heading into the occupied zone
                        if -A.s - 20 < ra < 20 and -B.s - 20 < rr < 20:
                            (xa, ya), (xb, yb) = pos[ego][t], pos[sid][t]
                            dmin = min(dmin, math.hypot(xa - xb, ya - yb))
                    t50 = A.first(lambda r: r <= APPROACH_M)
                    delay = None
                    if t50 is not None and A.r[0] > APPROACH_M and A.first(lambda r: r < -A.s) is not None:
                        delay = (a_out - t50) - (APPROACH_M + A.s) / TrackerParams().cruise_speed
                    out.append(dict(remote=station_name(sid), lanes=(z.lane_a, z.lane_b), first=res,
                                    pet=pet, ttc=ttc, dmin=dmin, delay=delay, t=a_in))
    return out


def route_stats(tracks, ego, line, dec, end_tol=5.0):
    ex, ey = line.point_at(line.length)
    tr = tracks[ego]
    moving = [t for t, x, y, h, v in tr if v > 0.3]
    t_end = next((t for t, x, y, h, v in tr if math.hypot(x - ex, y - ey) < end_tol), None)
    sig_t = [d["t"] for d in dec if d["action"] == "signal_stop"]
    at_signal = lambda t: bool(sig_t) and abs(sig_t[min(bisect.bisect_left(sig_t, t), len(sig_t) - 1)] - t) < 0.2
    longest, start = 0.0, None
    for t, x, y, h, v in tr:
        if not moving or t < moving[0] or (t_end is not None and t >= t_end):
            continue
        if v < STANDSTILL_V and not at_signal(t):
            start = t if start is None else start
            longest = max(longest, t - start)
        else:
            start = None
    return dict(done=t_end is not None, time=(t_end - moving[0]) if t_end and moving else None, standstill=longest)


def fmt(x, nd=2):
    return "-" if x is None or (isinstance(x, float) and math.isinf(x)) else f"{x:.{nd}f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--config", default="src/cav_v2x/config/testbed.yaml")
    args = ap.parse_args()
    lanes = yaml.safe_load(open(args.config))["ego_app"]["ros__parameters"]["route_lanelets"]
    lm = LaneMap()
    line = RouteLine(lm, lanes)
    stops = EgoRoute(lm, lanes).stops
    ego = station_id(KIND_EGO, 0)
    total, checks = Counter(), []
    all_pet, all_delay = [], []
    print(f"route {line.length:.0f} m, {len(lanes)} lanelets\n")
    print(f"{'bag':42} {'done':>4} {'time':>6} {'stand':>6} {'inter':>5} {'close':>5} {'confl':>5} {'minPET':>6} "
          f"{'minTTC':>6} {'minD':>5} {'delay~':>6} {'ahead':>5} {'behind':>6} {'hold':>4} {'sigstp':>6} {'red':>3} {'amber':>5} {'incomp':>6} {'offrt':>5}"
          f" {'atk':>3} {'fakeT':>5} {'aheadF':>6} {'atkI':>4} {'atkPET':>6}")
    for uri in args.bags:
        tracks, lengths, _ = read_bag(uri)
        dec = read_decisions(uri)
        acts = Counter(d["action"] for d in dec)
        inc = sum(bool(d.get("incompatible")) for d in dec)
        it = interactions(lm, tracks, lengths, ego)
        rs = route_stats(tracks, ego, line, dec)
        sig = read_signals(uri)
        cross = signal_crossings(tracks, lengths, ego, line, stops, sig) if sig else []
        reds = sum(a == STOP for _, a in cross)
        ambers = sum(a == CAUTION for _, a in cross)
        conf = [x for x in it if x["first"] == "conflict"]
        atk_tx, fake_ids = read_fakes(uri)
        fake_names = {station_name(s) for s in fake_ids}
        fake_ticks = sum((b := binding(d)) is not None and b["sender"] in fake_names for d in dec)
        ahead_fake = sum(d["action"] == "merge_ahead" and any(q["sender"] in fake_names for q in d.get("pairs") or [])
                         for d in dec)
        atk_names = {station_name(s) for s in atk_tx}
        atk_it = [x for x in it if x["remote"] in atk_names]
        atk_pet = min((x["pet"] for x in atk_it), default=None)
        pets = [x["pet"] for x in it if x["first"] != "conflict"]
        delays = [x["delay"] for x in it if x["delay"] is not None]
        all_pet += pets
        all_delay += delays
        name = uri.rstrip("/").split("/")[-1]
        print(f"{name:42} {'yes' if rs['done'] else 'NO':>4} {fmt(rs['time'], 0):>6} {fmt(rs['standstill'], 1):>6} "
              f"{len(it):>5} {sum(p < CLOSE_PET_S for p in pets):>5} {len(conf):>5} {fmt(min(pets, default=None)):>6} "
              f"{fmt(min((x['ttc'] for x in it), default=None)):>6} {fmt(min((x['dmin'] for x in it), default=None), 1):>5} "
              f"{fmt(statistics.median(delays) if delays else None, 1):>6} {acts['merge_ahead']:>5} {acts['merge_behind']:>6} "
              f"{acts['hold']:>4} {acts['signal_stop']:>6} {reds if sig else '-':>3} {ambers if sig else '-':>5} "
              f"{inc:>6} {acts['off_route']:>5} {len(atk_tx):>3} {fake_ticks:>5} {ahead_fake:>6} {len(atk_it):>4} {fmt(atk_pet):>6}")
        for x in conf:
            who = " (attacker)" if x["remote"] in atk_names else ""
            print(f"    CONFLICT with {x['remote']}{who} lanes {x['lanes']} at t={x['t']:.1f}, overlap {-x['pet']:.2f} s")
        total.update(acts)
        total["interactions"] += len(it)
        total["conflicts"] += len(conf)
        total["incompatible"] += inc
        total["red runs"] += reds
        total["amber crossings"] += ambers
        total["bags with signals"] += sig is not None
        total["fake ticks"] += fake_ticks
        total["ahead fake"] += ahead_fake
        total["attacker interactions"] += len(atk_it)
        total["attacker conflicts"] += sum(x["remote"] in atk_names for x in conf)
        checks.append(not conf)
        checks.append(rs["done"] and rs["standstill"] < DEADLOCK_S)
        if sig:
            checks.append(reds == 0)

    print(f"\ninteractions {total['interactions']}, conflicts {total['conflicts']}")
    if all_pet:
        q = statistics.quantiles(all_pet, n=10) if len(all_pet) > 1 else all_pet * 9
        print(f"PET s: min {min(all_pet):.2f}  p10 {q[0]:.2f}; close interactions (PET < {CLOSE_PET_S:.0f} s): "
              f"{sum(p < CLOSE_PET_S for p in all_pet)}")
    if all_delay:
        print(f"ego delay per contested zone s: median {statistics.median(all_delay):.1f}  max {max(all_delay):.1f}")
    print(f"attacks: {total['fake ticks']} ticks set by a falsified sender, {total['ahead fake']} merge-ahead ticks "
          f"with one in view; {total['attacker interactions']} "
          f"interactions with attackers, {total['attacker conflicts']} of them conflicts")
    print(f"red runs {total['red runs']}, amber crossings {total['amber crossings']} "
          f"({total['bags with signals']}/{len(args.bags)} bags have /v2x/traffic_signals)")
    ticks = sum(total[k] for k in ("free", "merge_ahead", "merge_behind", "hold", "signal_stop", "off_route"))
    print("decision ticks: " + ", ".join(f"{k} {total[k]} ({100 * total[k] / max(ticks, 1):.1f}%)"
                                         for k in ("free", "merge_ahead", "merge_behind", "hold", "signal_stop", "off_route"))
          + f"; incompatible {total['incompatible']}")
    print(f"\nRESULT: {'PASS' if all(checks) else 'FAIL'} ({sum(checks)}/{len(checks)} checks: "
          f"per bag: no conflict; route completed without a {DEADLOCK_S:.0f} s standstill; "
          f"no red run where V2I was recorded)")


if __name__ == "__main__":
    main()
