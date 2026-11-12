#!/usr/bin/env python3
"""Is AWSIM's NPC traffic actually flowing? Per-minute summary of a bag.

AWSIM's traffic simulator can gridlock at an intersection; stuck NPCs keep
their spawn slots (Max Vehicle Count) forever, so the remaining traffic
thins out and two-vehicle interactions disappear. This reports when it happens.

A vehicle is "stuck" from the moment it stops (< 0.5 m/s) and never moves
again until the end of the bag, if that lasts at least --stuck-s seconds.

    ./dev.sh python3 tools/traffic_health.py bags/testbed_<stamp>
"""
import argparse

import numpy as np

from cav_v2x.actors import KIND_NPC, split_station_id, station_name
from conflict_baseline import read_bag


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--stuck-s", type=float, default=60.0)
    ap.add_argument("--bin-s", type=float, default=60.0)
    args = ap.parse_args()

    tracks, _, _ = read_bag(args.bag)        # (t, x, y, heading, speed)
    npcs = {sid: np.array(tr) for sid, tr in tracks.items() if split_station_id(sid)[0] == KIND_NPC}
    t0 = min(a[0, 0] for a in npcs.values())
    t1 = max(a[-1, 0] for a in npcs.values())

    stuck_since = {}
    for sid, a in npcs.items():
        moving = np.where(a[:, 4] >= 0.5)[0]
        start = a[moving[-1] + 1, 0] if len(moving) and moving[-1] + 1 < len(a) else (a[0, 0] if not len(moving) else None)
        if start is not None and a[-1, 0] >= t1 - 1.0 and a[-1, 0] - start >= args.stuck_s:
            stuck_since[sid] = start

    print(f"{len(npcs)} NPCs over {t1 - t0:.0f} s; {len(stuck_since)} end the bag stuck (stopped >= {args.stuck_s:.0f} s until the end)")
    for sid, ts in sorted(stuck_since.items(), key=lambda x: x[1]):
        a = npcs[sid]
        print(f"  {station_name(sid):7s} stuck from t+{ts - t0:5.0f} s at ({a[-1, 1]:.0f}, {a[-1, 2]:.0f})")

    print(f"\n  {'minute':>6} {'NPCs':>5} {'moving':>7} {'stuck':>6}")
    k = t0
    while k < t1:
        present = moving_n = 0
        for sid, a in npcs.items():
            m = (a[:, 0] >= k) & (a[:, 0] < k + args.bin_s)
            if m.any():
                present += 1
                moving_n += bool((a[m, 4] >= 0.5).any())
        stuck = sum(1 for ts in stuck_since.values() if ts <= k + args.bin_s)
        print(f"  {(k - t0) / 60:6.0f} {present:5d} {moving_n:7d} {stuck:6d}")
        k += args.bin_s


if __name__ == "__main__":
    main()
