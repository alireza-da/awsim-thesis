#!/usr/bin/env python3
"""What do attacks do to Wang's conflict charts? Truth vs what was broadcast.

For every state of every two-vehicle approach (as in conflict_baseline.py)
where the REMOTE is an attacker whose latest transmission was falsified, the
chart is computed twice for the ego-role vehicle:

    truth   : remote's true r1, v1 and its genuine intent (/v2x/obu)
    claimed : remote's broadcast status and intent (/v2x/tx), i.e. what a
              receiver that trusts V2X would use

and the merge-ahead decision is compared:

    LURE   claimed P green, truth P not green  -> a trusting ego merges ahead when
                                                  it is not guaranteed safe (dangerous)
    BLOCK  claimed P not green, truth P green  -> a trusting ego yields needlessly (cost)

The claimed r1 is the true r1 minus the falsification's component along the
remote's path direction (a falsified position need not lie on any lane).
Ghost (Sybil) stations have no true counterpart and are reported separately.

    ./dev.sh python3 tools/attack_impact.py bags/<attack run>
"""
import argparse
import bisect
import math
from collections import Counter, defaultdict

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from cav_v2x_msgs.msg import AttackLabel, V2xTransmission

from cav_v2x.actors import actor_from_tracked_object
from cav_v2x.conflict import GREEN, Intent, Scenario, classify
from cav_v2x.lanemap import LaneMap, conflict_zones, track_paths
from conflict_baseline import HORIZON_M, URBAN, outcome, side


def secs(t):
    return t.sec + t.nanosec * 1e-9


def to_intent(i):
    return Intent(v_lo=i.speed_min, v_hi=i.speed_max, a_lo=i.accel_min, a_hi=i.accel_max)


def read(uri):
    topics = ["/awsim/ground_truth/actors", "/v2x/obu", "/v2x/tx", "/v2x/ground_truth/labels"]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    tracks, lengths = defaultdict(list), {}
    genuine_intents = defaultdict(list)               # sender -> [(t0, t1, Intent)]
    sent = defaultdict(list)                          # physical sender -> [(t, kind, payload)] as broadcast (own id only)
    fake = set()                                      # (sender, kind, count, stamp) falsified
    attack = None
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, types[topic])
        if topic == topics[0]:
            t = secs(m.header.stamp)
            for o in m.objects:
                a = actor_from_tracked_object(o, t)
                tracks[a.station_id].append((t, a.x, a.y, a.heading, a.speed))
                lengths[a.station_id] = a.length
        elif topic == topics[1]:
            if m.kind == V2xTransmission.INTENT:
                i = m.intent
                genuine_intents[i.sender_id].append((secs(i.header.stamp), secs(i.valid_until), to_intent(i)))
        elif topic == topics[2]:
            p = m.status if m.kind == V2xTransmission.STATUS else m.intent
            if p.sender_id == m.transmitter_station_id and not m.targets:
                sent[m.transmitter_station_id].append((secs(p.header.stamp), m.kind, p))
        else:
            if m.attack_type != AttackLabel.GENUINE:
                attack = m.attack
                fake.add((m.sender_id, m.kind, m.msg_count, round(secs(m.header.stamp), 6)))
    return tracks, lengths, genuine_intents, sent, fake, attack


def latest(lst, t, kind):
    """Newest broadcast payload of `kind` at or before t."""
    for ts, k, p in reversed(lst[:bisect.bisect_right([x[0] for x in lst], t)]):
        if k == kind:
            return ts, p
    return None


def intent_at(lst, t):
    k = bisect.bisect_right([x[0] for x in lst], t)
    for t0, t1, it in reversed(lst[:k]):
        if t <= t1:
            return it
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    args = ap.parse_args()
    tracks, lengths, gint, sent, fake, attack = read(args.bag)
    print(f"attack: {attack}; falsified transmissions: {len(fake)}")
    lm = LaneMap()
    paths = [(sid, p) for sid, tr in tracks.items() for p in track_paths(lm, tr) if len(p.samples) > 1]
    pos = {sid: {round(t, 6): (x, y, h) for t, x, y, h, _ in tr} for sid, tr in tracks.items()}

    stats = Counter()
    examples = []
    for i in range(len(paths)):
        for j in range(len(paths)):
            (se, pe), (sr, pr) = paths[i], paths[j]
            if se == sr or sr not in sent:
                continue
            for z in conflict_zones(lm, pe, pr):
                E = side(pe, z.a_in, z.a_out, lengths[se], se)
                R = side(pr, z.b_in, z.b_out, lengths[sr], sr)
                res, e_in, r_in = outcome(E, R)
                if res is None:
                    continue
                tr = dict(zip(R.t, zip(R.r, R.v)))
                t_stop = min(x for x in (e_in, r_in) if x is not None)
                scn = Scenario(L=0.0, l=0.0, remote=URBAN, ego=URBAN, s1=R.s, s2=E.s)
                for t, r2, v2 in zip(E.t, E.r, E.v):
                    if t >= t_stop or t not in tr:
                        continue
                    r1, v1 = tr[t]
                    if not (0 < r2 <= HORIZON_M and 0 < r1 <= HORIZON_M):
                        continue
                    st = latest(sent[sr], t, V2xTransmission.STATUS)
                    it = latest(sent[sr], t, V2xTransmission.INTENT)
                    if st is None:
                        continue
                    s_fake = (sr, V2xTransmission.STATUS, st[1].msg_count, round(st[0], 6)) in fake
                    i_fake = it is not None and (sr, V2xTransmission.INTENT, it[1].msg_count, round(it[0], 6)) in fake
                    if not (s_fake or i_fake):
                        continue
                    # claimed state: the broadcast status, mapped onto the remote's path
                    true_at_stamp = pos[sr].get(round(st[0], 6))
                    if true_at_stamp is None:
                        continue
                    tx_, ty_, th_ = true_at_stamp
                    along = (st[1].position.x - tx_) * math.cos(th_) + (st[1].position.y - ty_) * math.sin(th_)
                    r1_claim = r1 - along
                    v1_claim = st[1].speed
                    truth = classify(scn, r1, v1, r2, v2, intent_at(gint.get(sr, []), t))
                    claimed = classify(scn, max(r1_claim, 1e-3), v1_claim, r2, v2,
                                       to_intent(it[1]) if it is not None and secs(it[1].valid_until) >= t else None)
                    stats["states"] += 1
                    if claimed.P == GREEN and truth.P != GREEN:
                        stats["LURE"] += 1
                        if len(examples) < 6:
                            examples.append(f"t={t:.2f} r1 {r1:.1f}->{r1_claim:.1f} v1 {v1:.1f}->{v1_claim:.1f} r2 {r2:.1f} v2 {v2:.1f}: "
                                            f"truth P={truth.P}, claimed P={claimed.P}")
                    elif claimed.P != GREEN and truth.P == GREEN:
                        stats["BLOCK"] += 1
                    elif claimed.P != truth.P:
                        stats["other change"] += 1
                    else:
                        stats["unchanged"] += 1

    n = stats["states"]
    print(f"\nstates with an attacking remote whose latest message was falsified: {n}")
    if n:
        for k in ("LURE", "BLOCK", "other change", "unchanged"):
            print(f"  {k:13s} {stats[k]:7d}  ({100 * stats[k] / n:.1f}%)")
        for e in examples:
            print("   lure:", e)


if __name__ == "__main__":
    main()
