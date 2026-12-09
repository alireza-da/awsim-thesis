#!/usr/bin/env python3
"""How good are the NPCs' own plans, and what does a plan-based honest intent cost?

Needs a bag recorded with NpcPlanPublisher in the scene (/awsim/ground_truth/plans).

1. Plan accuracy: speed the plan predicted at +h seconds vs the speed the NPC
   really had then (ground truth), for several h. Plans are honest but assume
   the world stays as it is (red light stays red, front car stays put), so the
   error measures how often and how much the world changed.

2. Intent trade-off: replay PlanPolicy (plan range + margins) and the nominal
   envelope against ground truth, for every NPC once per second:
     violated  = share of intents the sender itself then broke (honest false alarms)
     width     = mean width of the claimed speed / acceleration intervals
   Narrow intents are what makes Wang's charts decisive (Theorem 2);
   violations are what a trust module must not punish.

    ./dev.sh python3 tools/plan_intents.py bags/<run>
"""
import argparse
import bisect
from collections import defaultdict

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from cav_v2x.actors import KIND_NPC, actor_from_tracked_object, split_station_id
from cav_v2x.intent_policy import NominalEnvelopePolicy, PlanPolicy, plan_from_predicted_object

TOPICS = ("/awsim/ground_truth/actors", "/awsim/ground_truth/plans")


def secs(t):
    return t.sec + t.nanosec * 1e-9


def read(uri):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in TOPICS}
    if TOPICS[1] not in types:
        raise SystemExit(f"{uri}: no {TOPICS[1]} — record with NpcPlanPublisher in the scene")
    r.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))
    actors = defaultdict(list)       # sid -> [Actor]
    plans = defaultdict(list)        # sid -> [Plan]
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, types[topic])
        t = secs(m.header.stamp)
        if topic == TOPICS[0]:
            for o in m.objects:
                a = actor_from_tracked_object(o, t)
                if split_station_id(a.station_id)[0] == KIND_NPC:
                    actors[a.station_id].append(a)
        else:
            for o in m.objects:
                p = plan_from_predicted_object(o, t)
                if p is not None:
                    plans[p.station_id].append(p)
    return actors, plans


def truth_speed(track, times, t, tol=0.03):
    i = bisect.bisect_left(times, t - tol)
    if i < len(times) and abs(times[i] - t) <= tol:
        return track[i].speed
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--horizons", default="3,5")
    ap.add_argument("--margins", default="0.5:0.25,1:0.5,2:1")
    args = ap.parse_args()
    actors, plans = read(args.bag)
    times = {sid: [a.stamp for a in tr] for sid, tr in actors.items()}
    print(f"{sum(len(p) for p in plans.values())} plans from {len(plans)} NPCs; truth for {len(actors)} NPCs\n")

    # 1. accuracy
    print("1. Planned vs realised speed")
    print(f"   {'+h':>5} {'n':>7} {'|dv| p50':>9} {'p90':>6} {'p99':>6}   within 0.5 m/s   faster / slower than plan (>0.5)")
    for h in (1.0, 2.0, 3.0, 5.0):
        err = []
        for sid, ps in plans.items():
            tr = actors.get(sid)
            if not tr:
                continue
            for p in ps:
                k = int(round(h / p.dt))
                if k >= len(p.speeds):
                    continue
                v = truth_speed(tr, times[sid], p.stamp + k * p.dt)
                if v is not None:
                    err.append(v - p.speeds[k])
        e = np.array(err)
        a = np.abs(e)
        print(f"   {h:5.1f} {len(e):7d} {np.percentile(a, 50):9.2f} {np.percentile(a, 90):6.2f} {np.percentile(a, 99):6.2f}"
              f"   {100 * np.mean(a <= 0.5):10.1f}%        {100 * np.mean(e > 0.5):5.1f}% / {100 * np.mean(e < -0.5):.1f}%")

    # 2. trade-off
    print("\n2. Honest intent trade-off (one intent per NPC per second, window fully observed)")
    print(f"   {'policy':>32} {'violated':>9} {'speed width':>12} {'accel width':>12}   n")
    for H in (float(x) for x in args.horizons.split(",")):
        policies = [("envelope +-3.5", NominalEnvelopePolicy(horizon_s=H))]
        for mm in args.margins.split(","):
            mv, ma = (float(x) for x in mm.split(":"))
            policies.append((f"plan +-{mv:g} m/s, +-{ma:g} m/s^2", PlanPolicy(horizon_s=H, margin_v=mv, margin_a=ma, use_released=False)))
            policies.append((f"plan+released +-{mv:g}, +-{ma:g}", PlanPolicy(horizon_s=H, margin_v=mv, margin_a=ma)))
        for name, pol in policies:
            n = bad = 0
            wv, wa = [], []
            for sid, tr in actors.items():
                ps = plans.get(sid, [])
                pt = [p.stamp for p in ps]
                ts = times[sid]
                next_t = ts[0]
                for i, a in enumerate(tr):
                    if a.stamp < next_t or a.stamp + H > ts[-1]:
                        continue
                    next_t = a.stamp + 1.0
                    j = bisect.bisect_right(pt, a.stamp) - 1
                    plan = ps[j] if j >= 0 else None
                    if isinstance(pol, PlanPolicy) and (plan is None or a.stamp - plan.stamp > pol.max_age_s):
                        continue                       # evaluate plan policies only where a plan exists
                    claim = pol.intent(a, plan) if isinstance(pol, PlanPolicy) else pol.intent(a)
                    lo, hi = i, bisect.bisect_right(ts, claim.valid_until)
                    w = tr[lo:hi]
                    out = any(x.speed < claim.speed_min - 0.05 or x.speed > claim.speed_max + 0.05 or
                              x.acceleration < claim.accel_min - 0.05 or x.acceleration > claim.accel_max + 0.05
                              for x in w)
                    n += 1
                    bad += out
                    wv.append(claim.speed_max - claim.speed_min)
                    wa.append(claim.accel_max - claim.accel_min)
            if n:
                print(f"   {f'H={H:g}s ' + name:>32} {100 * bad / n:8.2f}% {np.mean(wv):9.2f} m/s {np.mean(wa):8.2f} m/s^2  {n}")
        print()


if __name__ == "__main__":
    main()
