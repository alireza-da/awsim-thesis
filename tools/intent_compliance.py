#!/usr/bin/env python3
"""Honest-baseline statistics from recorded testbed bags.

For every intent an honest OBU broadcast on /v2x/tx, compare the claim
(speed and acceleration bounds over [stamp, valid_until], Wang Def. 2) with
what that vehicle actually did, from /awsim/ground_truth/actors. This is
the false-alarm floor of any detector that treats "broke its intent" as
evidence of misbehaviour.

Also reports the empirical motion envelope of AWSIM traffic, to calibrate the
remote-vehicle limits of the conflict analysis (Table I is highway traffic).

    ./dev.sh python3 tools/intent_compliance.py bags/testbed_*
"""
import argparse
import bisect
import sys
from collections import defaultdict

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from cav_v2x.actors import KIND_NPC, actor_from_tracked_object, split_station_id

TOPICS = ("/awsim/ground_truth/actors", "/v2x/tx")


def secs(t):
    return t.sec + t.nanosec * 1e-9


def read_bag(uri):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in TOPICS}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))
    tracks = defaultdict(list)          # sid -> [(t, speed, accel)]
    intents = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, types[topic])
        if topic == TOPICS[0]:
            t = secs(msg.header.stamp)
            for o in msg.objects:
                a = actor_from_tracked_object(o, t)
                tracks[a.station_id].append((t, a.speed, a.acceleration))
        elif msg.kind == msg.INTENT:
            intents.append(msg.intent)
    return tracks, intents


GLITCH_A = 10.0   # |a| above this in a single 20 Hz sample is a position hiccup of AWSIM's kinematic NPCs


def sweep(all_tracks, envelopes, horizon=5.0, period=1.0, speed_cap=25.0):
    """Replay NominalEnvelopePolicy with other limits against ground truth: what
    fraction of 5 s windows (one per second per NPC) would an honest sender break?"""
    print(f"\nEnvelope sweep (windows every {period:.0f} s per NPC, {horizon:.0f} s horizon; "
          f"'clean' ignores single-sample |a| > {GLITCH_A:.0f} hiccups)")
    print(f"  {'claimed accel range':>22}   violated windows   clean")
    for decel, accel in envelopes:
        n = bad = bad_clean = 0
        for tr in all_tracks:
            arr = np.asarray(tr)
            t = arr[:, 0]
            start, end = t[0], t[-1] - horizon
            k = start
            while k <= end:
                lo, hi = np.searchsorted(t, k), np.searchsorted(t, k + horizon, side="right")
                v0 = arr[lo, 1]
                w = arr[lo:hi]
                vmin, vmax = max(0.0, v0 - decel * horizon), min(speed_cap, v0 + accel * horizon)
                out = (w[:, 2] < -decel - 0.05) | (w[:, 2] > accel + 0.05) | (w[:, 1] < vmin - 0.05) | (w[:, 1] > vmax + 0.05)
                n += 1
                bad += bool(out.any())
                bad_clean += bool((out & (np.abs(w[:, 2]) <= GLITCH_A)).any())
                k += period
        print(f"  {f'[-{decel:g}, +{accel:g}] m/s^2':>22}   {100 * bad / n:6.2f}%          {100 * bad_clean / n:6.2f}%   ({n} windows)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--sweep", default="2:3,3:3.5,3.5:3.5,4:4,5:4",
                    help="decel:accel envelopes to replay against ground truth ('' to skip)")
    ap.add_argument("--tol-v", type=float, default=0.05, help="m/s slack on speed bounds")
    ap.add_argument("--tol-a", type=float, default=0.05, help="m/s^2 slack on acceleration bounds")
    args = ap.parse_args()

    n_int = n_bad = n_bad_v = n_bad_a = 0
    n_samp = n_samp_bad = 0
    overshoot_a, overshoot_v = [], []
    all_v, all_a, moving_v = [], [], []
    senders = set()
    claims = []
    npc_tracks = []
    for uri in args.bags:
        tracks, intents = read_bag(uri)
        for sid, tr in tracks.items():
            if split_station_id(sid)[0] != KIND_NPC:
                continue
            npc_tracks.append(tr)
            arr = np.array(tr)
            all_v.append(arr[:, 1])
            all_a.append(arr[:, 2])
            moving_v.append(arr[arr[:, 1] > 0.5, 1])
        end_of_bag = max(tr[-1][0] for tr in tracks.values())
        for it in intents:
            if split_station_id(it.sender_id)[0] != KIND_NPC:
                continue
            t0, t1 = secs(it.header.stamp), secs(it.valid_until)
            if t1 > end_of_bag:
                continue                                  # window not fully observed
            tr = tracks.get(it.sender_id)
            if not tr:
                continue
            times = [x[0] for x in tr]
            lo, hi = bisect.bisect_left(times, t0), bisect.bisect_right(times, t1)
            window = tr[lo:hi]
            if not window or tr[-1][0] < t1 - 0.1:
                continue                                  # despawned mid-window
            senders.add(it.sender_id)
            claims.append(it)
            n_int += 1
            bad_v = bad_a = False
            for _, v, a in window:
                n_samp += 1
                ov = max(it.speed_min - v, v - it.speed_max, 0.0)
                oa = max(it.accel_min - a, a - it.accel_max, 0.0)
                bv, ba = ov > args.tol_v, oa > args.tol_a
                n_samp_bad += bv or ba
                if bv:
                    overshoot_v.append(ov)
                if ba:
                    overshoot_a.append(oa)
                bad_v |= bv
                bad_a |= ba
            n_bad += bad_v or bad_a
            n_bad_v += bad_v
            n_bad_a += bad_a

    if not n_int:
        print("no complete intent windows found")
        sys.exit(1)
    v, a, vm = np.concatenate(all_v), np.concatenate(all_a), np.concatenate(moving_v)
    pct = lambda x, ps: " · ".join(f"p{p} {np.percentile(x, p):.2f}" for p in ps)

    print(f"{len(args.bags)} bag(s), {len(senders)} NPC senders, {n_int} complete intent windows, {n_samp} truth samples\n")
    claimed = sorted({(round(i.accel_min, 2), round(i.accel_max, 2)) for i in claims})
    desc = (f"claimed accel range(s): {claimed} m/s^2" if len(claimed) <= 3 else
            f"{len(claimed)} distinct claims; mean width speed "
            f"{np.mean([i.speed_max - i.speed_min for i in claims]):.2f} m/s, accel "
            f"{np.mean([i.accel_max - i.accel_min for i in claims]):.2f} m/s^2")
    print(f"Intent compliance of honest senders ({desc})")
    print(f"  intents violated:          {n_bad} / {n_int} = {100 * n_bad / n_int:.1f}%")
    print(f"    acceleration bound:      {n_bad_a} ({100 * n_bad_a / n_int:.1f}%)")
    print(f"    speed bound:             {n_bad_v} ({100 * n_bad_v / n_int:.1f}%)")
    print(f"  samples outside the claim: {n_samp_bad} / {n_samp} = {100 * n_samp_bad / n_samp:.2f}%")
    if overshoot_a:
        print(f"  accel overshoot (m/s^2):   {pct(overshoot_a, (50, 90, 99, 100))}")
    if overshoot_v:
        print(f"  speed overshoot (m/s):     {pct(overshoot_v, (50, 90, 99, 100))}")

    print("\nEmpirical NPC motion envelope (all samples)")
    print(f"  speed (m/s):               {pct(v, (1, 50, 99, 100))}")
    print(f"  speed while moving:        {pct(vm, (1, 5, 50, 99))}")
    print(f"  stopped (< 0.5 m/s):       {100 * np.mean(v < 0.5):.1f}% of samples")
    print(f"  acceleration (m/s^2):      {pct(a, (0, 0.1, 1, 50, 99, 99.9, 100))}")
    print(f"  single-sample hiccups:     {int(np.sum(np.abs(a) > GLITCH_A))} samples with |a| > {GLITCH_A:.0f} m/s^2")
    print(f"  outside Table I remote limits a in [-4, 2]: {100 * np.mean((a < -4) | (a > 2)):.2f}% of samples; "
          f"v in [20, 35]: {100 * np.mean((v >= 20) & (v <= 35)):.1f}% inside")

    if args.sweep:
        envs = [tuple(float(x) for x in e.split(":")) for e in args.sweep.split(",")]
        sweep(npc_tracks, envs)


if __name__ == "__main__":
    main()
