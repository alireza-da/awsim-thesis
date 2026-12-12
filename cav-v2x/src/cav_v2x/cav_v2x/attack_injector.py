"""Attack injector: sits between the OBU emulator and the channel.

    /v2x/obu  (honest V2xTransmission from every OBU)
        -> attack_injector ->  /v2x/tx                    (what is actually radiated)
                               /v2x/ground_truth/labels   (AttackLabel per transmission)

With `attack: none` (the default) every transmission is forwarded untouched
and labelled GENUINE, so the honest baseline is the same pipeline with the
injector inert. Otherwise the stations chosen as attackers have every
transmission passed through the configured attack (see attacks.py); everyone
else is forwarded untouched.

Choosing attackers. `attackers` names stations explicitly ("npc12", "ego");
`attacker_fraction` additionally makes each NPC an attacker with that
probability, decided by a hash of (seed, station id), so the same seed picks
the same NPCs regardless of spawn order. Attacks start `start_after_s` after
the injector first hears anything.

Labels mean "this transmission's claim is false" (attacks.is_falsified), not
"an attacker sent it". They are ground truth for scoring detectors and are
never delivered to receivers.
"""
import random
from dataclasses import fields

import rclpy
from rclpy.node import Node
from cav_v2x_msgs.msg import AttackLabel, V2xTransmission

from .actors import KIND_NPC, parse_station_name, split_station_id, station_name
from .attacks import AttackParams, Context, History, is_falsified, make_attack
from .obu_emulator import V2X_QOS, stamp_seconds


def _payload(tx):
    return tx.status if tx.kind == V2xTransmission.STATUS else tx.intent


class AttackInjector(Node):
    def __init__(self):
        super().__init__("attack_injector")
        p = self.declare_parameters("", [
            ("in_topic", "/v2x/obu"),
            ("out_topic", "/v2x/tx"),
            ("labels_topic", "/v2x/ground_truth/labels"),
            ("attack", "none"),
            ("attackers", [""]),            # ROS 2 cannot declare an empty string array; "" entries are ignored
            ("attacker_fraction", 0.0),
            ("start_after_s", 0.0),
            ("receivers", ["ego"]),         # equivocation targets; keep equal to the channel's receivers.
                                            # "*" = every station heard in the last second
            ("history_s", 10.0),
            ("seed", 0),
        ])
        cfg = {x.name: x.value for x in p}
        defaults = AttackParams()
        # Full names: Humble's declare_parameters(namespace, ...) ignores YAML overrides.
        ap = self.declare_parameters("", [
            (f"attack_params.{f.name}", list(getattr(defaults, f.name)) if isinstance(getattr(defaults, f.name), tuple)
             else getattr(defaults, f.name)) for f in fields(AttackParams)])
        values = {x.name.split(".", 1)[1]: x.value for x in ap}
        for f in fields(AttackParams):
            if isinstance(getattr(defaults, f.name), tuple):
                values[f.name] = tuple(values[f.name] or ())
        self._params = AttackParams(**values)

        self._seed = cfg["seed"]
        self._attack = None if cfg["attack"] in ("", "none") else make_attack(
            cfg["attack"], self._params, random.Random(f"{self._seed}:attack"))
        self._explicit = {parse_station_name(n) for n in cfg["attackers"] if n}
        self._fraction = cfg["attacker_fraction"]
        self._start_after = cfg["start_after_s"]
        self._all_receivers = "*" in cfg["receivers"]
        self._receivers = [parse_station_name(n) for n in cfg["receivers"] if n and n != "*"]
        self._history = History(cfg["history_s"])
        self._t0 = None
        self._attackers_seen = set()
        self._stats = {"in": 0, "out": 0, "falsified": 0}

        self._tx = self.create_publisher(V2xTransmission, cfg["out_topic"], V2X_QOS)
        self._labels = self.create_publisher(AttackLabel, cfg["labels_topic"], V2X_QOS)
        self.create_subscription(V2xTransmission, cfg["in_topic"], self._on_tx, V2X_QOS)
        self.create_timer(10.0, self._log_stats)
        who = sorted(station_name(s) for s in self._explicit)
        self.get_logger().info(
            f"attack: {cfg['attack']}" + (f", attackers {who} + {self._fraction:.0%} of NPCs (seed {self._seed}), "
                                          f"start after {self._start_after} s, params {self._params}"
                                          if self._attack else " (honest pass-through)"))

    def is_attacker(self, sid: int) -> bool:
        if self._attack is None:
            return False
        if sid in self._explicit:
            return True
        return split_station_id(sid)[0] == KIND_NPC and \
            random.Random(f"{self._seed}:{sid}").random() < self._fraction

    def _on_tx(self, tx: V2xTransmission):
        self._stats["in"] += 1
        payload = _payload(tx)
        now = stamp_seconds(payload.header)
        if self._t0 is None:
            self._t0 = now
        if tx.kind == V2xTransmission.STATUS:
            self._history.add(tx.status)        # genuine content, as heard

        sid = tx.transmitter_station_id
        outs = [tx]
        if now - self._t0 >= self._start_after and self.is_attacker(sid):
            self._attackers_seen.add(sid)
            receivers = self._history.present(now) if self._all_receivers else self._receivers
            ctx = Context(now=now, history=self._history.data, receivers=receivers)
            outs = (self._attack.on_status if tx.kind == V2xTransmission.STATUS else self._attack.on_intent)(tx, ctx)

        for out in outs:
            self._tx.publish(out)
            fake = is_falsified(tx, out)
            o = _payload(out)
            label = AttackLabel()
            label.header = o.header
            label.transmitter_station_id = sid
            label.sender_id = o.sender_id
            label.kind = out.kind
            label.msg_count = o.msg_count
            label.attack_type = self._attack.type_id if fake else AttackLabel.GENUINE
            label.attack = self._attack.name if fake else "genuine"
            label.targets = list(out.targets)
            self._labels.publish(label)
            self._stats["out"] += 1
            self._stats["falsified"] += fake

    def _log_stats(self):
        s = self._stats
        self.get_logger().info(f"in {s['in']} | out {s['out']}, falsified {s['falsified']} | "
                               f"attackers active: {sorted(station_name(x) for x in self._attackers_seen)}")


def main():
    rclpy.init()
    node = AttackInjector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
