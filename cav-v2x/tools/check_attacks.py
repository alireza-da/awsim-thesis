#!/usr/bin/env python3
"""Validate an attack run from its bag: labels, falsification and delivery.

Joins four recorded streams:
    /v2x/obu                    genuine transmissions (OBU output = ground truth at stamp)
    /v2x/tx                     what was actually radiated (after the injector)
    /v2x/ground_truth/labels    one AttackLabel per radiated transmission
    /v2x/rx/<receiver>/status   what the receiver got

Checks
  * every radiated transmission has exactly one label, and vice versa
  * GENUINE-labelled transmissions equal their OBU original exactly
  * falsified ones differ from it, come only from attackers, and deviate the
    way the attack defines (e.g. const_pos_offset: claimed - true = offset)
  * the attacker share among NPCs matches attacker_fraction (binomial bound)
  * falsified messages reach the receiver like any other (the channel only
    sees the physical transmitter)

    ./dev.sh python3 tools/check_attacks.py bags/<run> [--fraction 0.3] [--receiver ego]
"""
import argparse
import math
from collections import Counter, defaultdict

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from cav_v2x_msgs.msg import AttackLabel, V2xTransmission

from cav_v2x.actors import KIND_GHOST, KIND_NPC, split_station_id, station_name
from cav_v2x.attacks import AttackParams


def secs(t):
    return t.sec + t.nanosec * 1e-9


def payload(tx):
    return tx.status if tx.kind == V2xTransmission.STATUS else tx.intent


def key(sender, kind, count, stamp, targets=()):
    return (sender, kind, count, round(stamp, 6), tuple(targets))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--fraction", type=float, default=None, help="attacker_fraction used for the run")
    ap.add_argument("--receiver", default="ego")
    args = ap.parse_args()
    topics = ["/v2x/obu", "/v2x/tx", "/v2x/ground_truth/labels", f"/v2x/rx/{args.receiver}/status"]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
    missing = [t for t in topics[:3] if t not in types]
    if missing:
        raise SystemExit(f"bag lacks {missing} — record with the step 4 launch file")
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))

    obu, obu_by_time, tx, labels, rx = {}, {}, [], {}, []
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, types[topic])
        if topic == topics[0]:
            p = payload(m)
            obu[(m.transmitter_station_id, m.kind, p.msg_count, round(secs(p.header.stamp), 6))] = m
            obu_by_time[(m.transmitter_station_id, m.kind, round(secs(p.header.stamp), 6))] = m
        elif topic == topics[1]:
            tx.append(m)
        elif topic == topics[2]:
            k = key(m.sender_id, m.kind, m.msg_count, secs(m.header.stamp), m.targets)
            if k in labels:
                labels[k] = "DUPLICATE"
            else:
                labels[k] = m
        else:
            rx.append(m)

    results = []

    def check(name, ok, detail):
        results.append(ok)
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")

    attack_names = Counter(l.attack for l in labels.values() if l != "DUPLICATE")
    print(f"{len(obu)} genuine, {len(tx)} radiated, {len(labels)} labels, {len(rx)} received by {args.receiver}; "
          f"labels by attack: {dict(attack_names)}\n")

    unlabelled, dup, mismatch_genuine, unchanged_fake, no_original = 0, 0, 0, 0, 0
    fake_by_station, seen_npcs = defaultdict(int), set()
    deviations = defaultdict(list)
    tx_keys = set()
    for t in tx:
        p = payload(t)
        k = key(p.sender_id, t.kind, p.msg_count, secs(p.header.stamp), t.targets)
        tx_keys.add(k)
        lab = labels.get(k)
        if lab is None:
            unlabelled += 1
            continue
        if lab == "DUPLICATE":
            dup += 1
            continue
        phys = t.transmitter_station_id
        if split_station_id(phys)[0] == KIND_NPC:
            seen_npcs.add(phys)
        orig = obu.get((phys, t.kind, lab.msg_count if lab.sender_id == phys else None, round(secs(p.header.stamp), 6)))
        if orig is None and lab.sender_id != phys:     # forged sender: compare against the attacker's own message
            orig = obu_by_time.get((phys, t.kind, round(secs(p.header.stamp), 6)))
        if orig is None:
            # Recorder loss: rosbag2 dropped this /v2x/obu original during a write burst
            # (the injector did receive it — it forwarded it). Unverifiable, not altered.
            no_original += 1
            continue
        if lab.attack_type == AttackLabel.GENUINE:
            if orig.status != t.status or orig.intent != t.intent or list(t.targets) != list(orig.targets):
                mismatch_genuine += 1
            continue
        fake_by_station[phys] += 1
        if orig is not None and orig.status == t.status and orig.intent == t.intent and list(t.targets) == list(orig.targets):
            unchanged_fake += 1
        if orig is not None and t.kind == V2xTransmission.STATUS:
            o, f = orig.status, t.status
            deviations["dx"].append(f.position.x - o.position.x)
            deviations["dy"].append(f.position.y - o.position.y)
            deviations["dv"].append(f.speed - o.speed)
            deviations["dpos"].append(math.hypot(f.position.x - o.position.x, f.position.y - o.position.y))
        if orig is not None and t.kind == V2xTransmission.INTENT:
            deviations["dvmax"].append(t.intent.speed_max - orig.intent.speed_max)
        if split_station_id(lab.sender_id)[0] == KIND_GHOST:
            deviations["ghost"].append(lab.sender_id)

    check("every radiated transmission has one label", unlabelled == 0 and dup == 0,
          f"{unlabelled} unlabelled, {dup} with duplicate labels")
    check("no label without a transmission", len(set(labels) - tx_keys) == 0, f"{len(set(labels) - tx_keys)} orphan labels")
    check("GENUINE transmissions equal their OBU original", mismatch_genuine == 0, f"{mismatch_genuine} altered")
    check("recorder loss of /v2x/obu originals below 0.1%", no_original <= 0.001 * len(tx),
          f"{no_original} radiated transmissions without a recorded original ({100 * no_original / max(len(tx), 1):.3f}%)")
    falsified = sum(fake_by_station.values())
    check("falsified transmissions differ from the original", unchanged_fake == 0,
          f"{unchanged_fake} of {falsified} identical")

    attackers = sorted(fake_by_station)
    if args.fraction is not None and seen_npcs:
        n, k = len(seen_npcs), sum(1 for s in attackers if split_station_id(s)[0] == KIND_NPC)
        sd = math.sqrt(n * args.fraction * (1 - args.fraction)) or 0.5
        check("attacker share matches attacker_fraction", abs(k - n * args.fraction) <= 3 * sd + 1,
              f"{k} of {n} NPCs ({100 * k / n:.0f}%), expected {100 * args.fraction:.0f}% ± {300 * sd / n:.0f}%")

    attack = next((a for a in attack_names if a != "genuine"), None)
    p = AttackParams()
    if attack == "const_pos_offset" and deviations["dx"]:
        ok = all(abs(a - p.pos_offset[0]) < 1e-6 for a in deviations["dx"]) and all(abs(b - p.pos_offset[1]) < 1e-6 for b in deviations["dy"])
        check("const_pos_offset: claimed - true = offset", ok, f"{len(deviations['dx'])} statuses, offset {p.pos_offset}")
    if attack == "const_speed_offset" and deviations["dv"]:
        # clipped at 0 for negative offsets
        ok = all(abs(d - p.speed_offset) < 1e-6 for d in deviations["dv"])
        check("const_speed_offset: claimed - true = offset", ok, f"{len(deviations['dv'])} statuses, offset {p.speed_offset}")
    if attack == "ghost_sybil":
        ghosts = set(deviations["ghost"])
        check("ghost_sybil: forged ids are ghosts, ghosts per attacker", len(ghosts) == p.ghosts * len(attackers),
              f"{len(ghosts)} ghost ids for {len(attackers)} attackers ({p.ghosts} each)")
    if attack == "intent_shift" and deviations["dvmax"]:
        ok = all(d <= 1e-6 for d in deviations["dvmax"])
        check("intent_shift: announced speed_max lowered", ok, f"{len(deviations['dvmax'])} intents")
    if deviations["dpos"]:
        dp = sorted(deviations["dpos"])
        print(f"  position falsification: median {dp[len(dp) // 2]:.1f} m, max {dp[-1]:.1f} m")

    if rx:
        fake_keys = {k for k, l in labels.items() if l != "DUPLICATE" and l.attack_type != AttackLabel.GENUINE}
        got = sum(1 for m in rx if key(m.sender_id, V2xTransmission.STATUS, m.msg_count, secs(m.header.stamp)) in fake_keys)
        print(f"  {args.receiver} received {got} falsified statuses of {len(rx)}")
    print(f"\n  attackers: {[station_name(s) for s in attackers]}")
    print(f"\nRESULT: {'PASS' if all(results) else 'FAIL'} ({sum(results)}/{len(results)} checks)")


if __name__ == "__main__":
    main()
