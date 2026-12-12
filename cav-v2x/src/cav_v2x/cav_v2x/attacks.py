"""Attack catalogue for the V2X attack injector.

One attack type per run, applied to every transmission of the stations chosen
as attackers (VeReMi convention). Each attack transforms an attacker's genuine
transmission into zero or more transmissions; the physical transmitter
(`V2xTransmission.transmitter_station_id`) is never altered, so the channel
still decides range and loss from where the attacker really is.

Status attacks follow VeReMi Extension (Kamel, Wolf, van der Heijden, Kargl,
Lagraa, Ellinger, Kemmerich, "VeReMi Extension: A Dataset for Comparable
Evaluation of Misbehavior Detection in VANETs", ICC 2020), numbered as there.
They falsify status only; the attacker's intents stay genuine, so status/intent
inconsistency is itself a detection cue. Intent attacks are the thesis's own:
shifting the announced bounds, and equivocation (different intents to
different receivers), which is the Byzantine fault proper.

Not implemented: VeReMi's DoS variants (13-15, 17-19). The channel has no
bandwidth or congestion model, so a flood would be free and meaningless here.

Conventions. Positions are map-frame metres, speeds m/s, times sim seconds.
Every transformed transmission keeps the attacker's own stamp (it is sent
now) and its own msg_count sequence, so attacks cannot be spotted by stale
timestamps or sequence gaps alone, except where that is the attack.
"""
from __future__ import annotations

import copy
import math
import random
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Tuple

from cav_v2x_msgs.msg import AttackLabel, V2xTransmission

from .actors import KIND_GHOST, split_station_id, station_id


def _secs(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


@dataclass
class AttackParams:
    """All tunables, flat so they map 1:1 to ROS parameters (`attack.<name>`)."""
    const_pos: Tuple[float, ...] = ()            # (x, y); empty = where the attacker is when the attack starts
    pos_offset: Tuple[float, float] = (25.0, 0.0)
    random_pos_range: float = 300.0              # half-width of the square around the attack-start position
    random_pos_offset_range: float = 50.0
    const_speed: float = 0.0
    speed_offset: float = 8.0
    random_speed_max: float = 17.0
    random_speed_offset_range: float = 5.0
    stop_after_s: float = 5.0
    replay_delay_s: float = 2.0
    delay_s: float = 2.0
    ghosts: int = 3
    ghost_spacing: float = 12.0
    intent_speed_shift: float = -4.0             # negative: claims it will be slower than it plans
    intent_accel_shift: float = -1.5
    equivocation_shift: float = 4.0


@dataclass
class Context:
    """What an attacker can know: everything it has heard plus its own state."""
    now: float
    history: Dict[int, Deque[Tuple[float, object]]]     # sender -> (stamp, genuine V2xStatus)
    receivers: List[int]


class Attack:
    type_id = AttackLabel.GENUINE
    name = "genuine"

    def __init__(self, params: AttackParams, rng: random.Random):
        self.p = params
        self.rng = rng
        self.start: Dict[int, dict] = {}          # per-attacker state captured at attack start

    def _state(self, sid: int, tx: V2xTransmission) -> dict:
        if sid not in self.start:
            s = tx.status
            self.start[sid] = {"t": _secs(s.header), "x": s.position.x, "y": s.position.y}
        return self.start[sid]

    def on_status(self, tx: V2xTransmission, ctx: Context) -> List[V2xTransmission]:
        return [tx]

    def on_intent(self, tx: V2xTransmission, ctx: Context) -> List[V2xTransmission]:
        return [tx]


def _copy(tx: V2xTransmission) -> V2xTransmission:
    return copy.deepcopy(tx)


def _replace_kinematics(dst, src):
    """Copy the claimed kinematic content of status `src` into status `dst`."""
    dst.position.x, dst.position.y, dst.position.z = src.position.x, src.position.y, src.position.z
    dst.heading, dst.speed, dst.acceleration, dst.yaw_rate = src.heading, src.speed, src.acceleration, src.yaw_rate


# ---------------------------------------------------------------------------- position

class ConstPos(Attack):
    type_id, name = AttackLabel.CONST_POS, "const_pos"

    def on_status(self, tx, ctx):
        st = self._state(tx.transmitter_station_id, tx)
        out = _copy(tx)
        x, y = self.p.const_pos[:2] if len(self.p.const_pos) >= 2 else (st["x"], st["y"])
        out.status.position.x, out.status.position.y = x, y
        return [out]


class ConstPosOffset(Attack):
    type_id, name = AttackLabel.CONST_POS_OFFSET, "const_pos_offset"

    def on_status(self, tx, ctx):
        out = _copy(tx)
        out.status.position.x += self.p.pos_offset[0]
        out.status.position.y += self.p.pos_offset[1]
        return [out]


class RandomPos(Attack):
    type_id, name = AttackLabel.RANDOM_POS, "random_pos"

    def on_status(self, tx, ctx):
        st = self._state(tx.transmitter_station_id, tx)
        out = _copy(tx)
        r = self.p.random_pos_range
        out.status.position.x = st["x"] + self.rng.uniform(-r, r)
        out.status.position.y = st["y"] + self.rng.uniform(-r, r)
        return [out]


class RandomPosOffset(Attack):
    type_id, name = AttackLabel.RANDOM_POS_OFFSET, "random_pos_offset"

    def on_status(self, tx, ctx):
        out = _copy(tx)
        r = self.p.random_pos_offset_range
        out.status.position.x += self.rng.uniform(-r, r)
        out.status.position.y += self.rng.uniform(-r, r)
        return [out]


# ---------------------------------------------------------------------------- speed

class ConstSpeed(Attack):
    type_id, name = AttackLabel.CONST_SPEED, "const_speed"

    def on_status(self, tx, ctx):
        out = _copy(tx)
        out.status.speed, out.status.acceleration = max(0.0, self.p.const_speed), 0.0
        return [out]


class ConstSpeedOffset(Attack):
    type_id, name = AttackLabel.CONST_SPEED_OFFSET, "const_speed_offset"

    def on_status(self, tx, ctx):
        out = _copy(tx)
        out.status.speed = max(0.0, out.status.speed + self.p.speed_offset)
        return [out]


class RandomSpeed(Attack):
    type_id, name = AttackLabel.RANDOM_SPEED, "random_speed"

    def on_status(self, tx, ctx):
        out = _copy(tx)
        out.status.speed = self.rng.uniform(0.0, self.p.random_speed_max)
        return [out]


class RandomSpeedOffset(Attack):
    type_id, name = AttackLabel.RANDOM_SPEED_OFFSET, "random_speed_offset"

    def on_status(self, tx, ctx):
        out = _copy(tx)
        r = self.p.random_speed_offset_range
        out.status.speed = max(0.0, out.status.speed + self.rng.uniform(-r, r))
        return [out]


# ---------------------------------------------------------------------------- behaviour

class EventualStop(Attack):
    """After stop_after_s, claims to be standing still where it was at that moment."""
    type_id, name = AttackLabel.EVENTUAL_STOP, "eventual_stop"

    def on_status(self, tx, ctx):
        sid = tx.transmitter_station_id
        st = self._state(sid, tx)
        t = _secs(tx.status.header)
        if t - st["t"] < self.p.stop_after_s:
            return [tx]
        if "stop" not in st:
            st["stop"] = (tx.status.position.x, tx.status.position.y, tx.status.position.z)
        out = _copy(tx)
        out.status.position.x, out.status.position.y, out.status.position.z = st["stop"]
        out.status.speed = out.status.acceleration = out.status.yaw_rate = 0.0
        return [out]


def _latest_before(hist, t):
    """Newest (stamp, status) in a deque with stamp <= t."""
    best = None
    for item in hist:
        if item[0] <= t:
            best = item
        else:
            break
    return best


class Disruptive(Attack):
    """Rebroadcasts, under its own id, the latest status of a random other station."""
    type_id, name = AttackLabel.DISRUPTIVE, "disruptive"

    def on_status(self, tx, ctx):
        me = tx.transmitter_station_id
        others = [s for s, h in ctx.history.items() if s != me and h and ctx.now - h[-1][0] <= 1.0]
        if not others:
            return [tx]
        src = ctx.history[self.rng.choice(sorted(others))][-1][1]
        out = _copy(tx)
        _replace_kinematics(out.status, src)
        return [out]


class DataReplay(Attack):
    """Rebroadcasts, under its own id, a fixed target's status from replay_delay_s ago.
    Target = the nearest other station when the attack starts (re-chosen if it disappears)."""
    type_id, name = AttackLabel.DATA_REPLAY, "data_replay"

    def on_status(self, tx, ctx):
        me = tx.transmitter_station_id
        st = self._state(me, tx)
        tgt = st.get("target")
        if tgt is None or not ctx.history.get(tgt) or ctx.now - ctx.history[tgt][-1][0] > 1.0:
            cands = [(math.hypot(h[-1][1].position.x - tx.status.position.x, h[-1][1].position.y - tx.status.position.y), s)
                     for s, h in ctx.history.items() if s != me and h and ctx.now - h[-1][0] <= 1.0]
            if not cands:
                return [tx]
            tgt = st["target"] = min(cands)[1]
        old = _latest_before(ctx.history[tgt], ctx.now - self.p.replay_delay_s)
        if old is None:
            return [tx]
        out = _copy(tx)
        _replace_kinematics(out.status, old[1])
        return [out]


class DelayedMessages(Attack):
    """Sends its own genuine content from delay_s ago, stamped as current."""
    type_id, name = AttackLabel.DELAYED_MESSAGES, "delayed_messages"

    def on_status(self, tx, ctx):
        old = _latest_before(ctx.history.get(tx.transmitter_station_id, ()), ctx.now - self.p.delay_s)
        if old is None:
            return [tx]
        out = _copy(tx)
        _replace_kinematics(out.status, old[1])
        return [out]


class GhostSybil(Attack):
    """Keeps sending its genuine messages AND forges `ghosts` extra stations: a phantom
    platoon at ghost_spacing intervals ahead of it on its heading, same speed and
    intent. Ghost ids are KIND_GHOST station ids; no vehicle exists behind them."""
    type_id, name = AttackLabel.GHOST_SYBIL, "ghost_sybil"

    def __init__(self, params, rng):
        super().__init__(params, rng)
        self.counts: Dict[Tuple[int, int], int] = {}

    def ghost_ids(self, attacker: int) -> List[int]:
        _, aid = split_station_id(attacker)
        return [station_id(KIND_GHOST, ((aid & 0xFFFFF) << 4) | i) for i in range(self.p.ghosts)]

    def _count(self, gid, kind):
        # Same numbering as the OBU emulator: 0, 1, 2, ... per (station, kind).
        k = (gid, kind)
        c = self.counts.get(k, 0)
        self.counts[k] = (c + 1) & 0xFFFFFFFF
        return c

    def on_status(self, tx, ctx):
        out = [tx]
        h = tx.status.heading
        for i, gid in enumerate(self.ghost_ids(tx.transmitter_station_id)):
            g = _copy(tx)
            d = self.p.ghost_spacing * (i + 1)
            g.status.position.x += d * math.cos(h)
            g.status.position.y += d * math.sin(h)
            g.status.sender_id = gid
            g.status.msg_count = self._count(gid, V2xTransmission.STATUS)
            out.append(g)
        return out

    def on_intent(self, tx, ctx):
        out = [tx]
        for gid in self.ghost_ids(tx.transmitter_station_id):
            g = _copy(tx)
            g.intent.sender_id = gid
            g.intent.msg_count = self._count(gid, V2xTransmission.INTENT)
            out.append(g)
        return out


# ---------------------------------------------------------------------------- intent

def _shift_intent(intent, dv: float, da: float):
    intent.speed_min = max(0.0, intent.speed_min + dv)
    intent.speed_max = max(intent.speed_min, intent.speed_max + dv)
    intent.accel_min += da
    intent.accel_max = max(intent.accel_min, intent.accel_max + da)


class IntentShift(Attack):
    """Announces speed / acceleration bounds shifted by (intent_speed_shift,
    intent_accel_shift). Negative = "I will be slower than I am going to be":
    lures a yielding vehicle into merging ahead."""
    type_id, name = AttackLabel.INTENT_SHIFT, "intent_shift"

    def on_intent(self, tx, ctx):
        out = _copy(tx)
        _shift_intent(out.intent, self.p.intent_speed_shift, self.p.intent_accel_shift)
        return [out]


class IntentEquivocation(Attack):
    """Tells different receivers different intents: receivers at even positions of
    `receivers` get bounds shifted by -equivocation_shift, odd ones by +shift,
    each as a transmission targeted at that receiver alone. With one receiver
    this degenerates to an intent shift."""
    type_id, name = AttackLabel.INTENT_EQUIVOCATION, "intent_equivocation"

    def on_intent(self, tx, ctx):
        out = []
        for k, rx in enumerate(r for r in ctx.receivers if r != tx.transmitter_station_id):
            t = _copy(tx)
            sign = -1.0 if k % 2 == 0 else 1.0
            _shift_intent(t.intent, sign * self.p.equivocation_shift, sign * self.p.equivocation_shift / 2)
            t.targets = [rx]
            out.append(t)
        return out or [tx]


CATALOGUE = {cls.name: cls for cls in (
    ConstPos, ConstPosOffset, RandomPos, RandomPosOffset, ConstSpeed, ConstSpeedOffset, RandomSpeed,
    RandomSpeedOffset, EventualStop, Disruptive, DataReplay, DelayedMessages, GhostSybil,
    IntentShift, IntentEquivocation)}

STATUS_ATTACKS = sorted(n for n, c in CATALOGUE.items() if c.on_status is not Attack.on_status)
INTENT_ATTACKS = sorted(n for n, c in CATALOGUE.items() if c.on_intent is not Attack.on_intent)


def make_attack(name: str, params: AttackParams, rng: random.Random) -> Attack:
    if name not in CATALOGUE:
        raise ValueError(f"unknown attack {name!r}; known: {sorted(CATALOGUE)}")
    return CATALOGUE[name](params, rng)


def _fields(tx: V2xTransmission):
    if tx.kind == V2xTransmission.STATUS:
        m = tx.status
        return (m.sender_id, m.position.x, m.position.y, m.position.z, m.heading, m.speed,
                m.acceleration, m.yaw_rate, m.length, m.width, tuple(tx.targets))
    m = tx.intent
    return (m.sender_id, m.valid_until.sec, m.valid_until.nanosec, m.speed_min, m.speed_max,
            m.accel_min, m.accel_max, tuple(tx.targets))


def is_falsified(genuine: V2xTransmission, out: V2xTransmission) -> bool:
    """True when `out` claims something `genuine` does not: different content,
    a different (forged) sender, or a different audience. The label therefore
    means "this claim is false", not merely "an attacker sent it": an attacker
    whose falsification happens to equal the truth (const_speed 0 while
    stopped, a replay before any history exists) sends a genuine message."""
    return _fields(genuine) != _fields(out)


class History:
    """Rolling store of genuine statuses heard, per sender (what an attacker can replay)."""

    def __init__(self, keep_s: float = 10.0):
        self.keep_s = keep_s
        self.data: Dict[int, Deque[Tuple[float, object]]] = {}

    def add(self, status):
        t = _secs(status.header)
        d = self.data.setdefault(status.sender_id, deque())
        d.append((t, copy.deepcopy(status)))
        while d and t - d[0][0] > self.keep_s:
            d.popleft()

    def forget(self, sid: int):
        self.data.pop(sid, None)

    def present(self, now: float, within_s: float = 1.0) -> List[int]:
        """Senders heard within `within_s` of `now`: the stations currently on air."""
        return sorted(sid for sid, d in self.data.items() if d and now - d[-1][0] <= within_s)
