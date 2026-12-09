"""Ego application: the receiving side of the testbed. This is what makes the
ego a CONNECTED vehicle.

    /v2x/rx/ego/status, /v2x/rx/ego/intent      what the ego HEARS (claims)
    ego's own pose and speed                    stand-in for localisation
        -> neighbour table -> conflict zones on the ego's route
        -> Wang's charts (cav_v2x.conflict) -> rule (23) -> controller (35)-(39)
        -> /cav/ego/decision            std_msgs/String, one JSON object per tick
           /control/command/control_cmd autoware_control_msgs/Control (Autoware's interface)
           /control/command/gear_cmd    autoware_vehicle_msgs/GearCommand

This version TRUSTS every message: it is the paper's ego, and therefore the
baseline that a trust module has to beat. The trust module slots in between
the neighbour table and the charts.

CLOSED LOOP. The node drives the ego through AWSIM's stock Autoware input
(AccelVehicleRos2Input), the same contract Autoware's controller uses, so
Autoware can later replace it without AWSIM changes. Steering and cruise
speed come from cav_v2x.tracking. The applied acceleration is
min(cruise, chart command), except during merge ahead, where the ego
applies a_max (up to v_max) as the paper assumes, overriding the corner
speed. Run with ego_app:=false for the V2X layer alone.

What the node may and may not read. It uses V2X claims and the ego's OWN
state. Its only use of /awsim/ground_truth/actors is the ego's own entry, as
a perfect localisation. It never reads another vehicle's ground truth,
/v2x/tx, /v2x/obu or the attack labels.

Several remotes. Each (remote, zone) pair is analysed on its own, as in the
paper, and the lowest commanded acceleration wins. That is conservative for
yielding but can contradict a merge-ahead guarantee held against another
remote; such ticks are flagged `incompatible` in the output rather than
resolved. Joint feasibility is open design work.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from autoware_perception_msgs.msg import TrackedObjects, TrafficLightGroupArray
from cav_v2x_msgs.msg import V2xIntent, V2xStatus
from autoware_control_msgs.msg import Control
from autoware_vehicle_msgs.msg import GearCommand
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .actors import actor_from_tracked_object, decode_object_id, parse_station_name, station_name
from .conflict import AHEAD, GREEN, Intent, Limits, Scenario, classify
from .controller import command, stop_accel
from .lanemap import DEFAULT_MAP, LaneMap
from .neighbors import IntentClaim, NeighborTable, StatusClaim
from .obu_emulator import V2X_QOS, stamp_seconds
from .route import EgoRoute, encounters, straight_route
from .signals import CAUTION, STOP, aspect, can_stop
from .tracking import RouteLine, cruise_accel, steer

# AccelVehicleRos2Input subscribes reliable + transient local; a volatile publisher would not match.
CONTROL_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)


def _secs(t) -> float:
    return t.sec + t.nanosec * 1e-9


def _num(x: float):
    """JSON-safe number: inf/nan become null."""
    return round(x, 3) if math.isfinite(x) else None


class EgoApp(Node):
    def __init__(self):
        super().__init__("ego_app")
        p = self.declare_parameters("", [
            ("receiver", "ego"),
            ("rx_prefix", "/v2x/rx"),
            ("actors_topic", "/awsim/ground_truth/actors"),
            ("map_path", DEFAULT_MAP),
            ("route_lanelets", [0]),            # ROS 2 cannot declare an empty int array; 0 entries are ignored
            ("rate_hz", 20.0),                  # also the steering rate
            ("max_status_age_s", 0.5),          # older statuses are ignored (5 missed messages at 10 Hz)
            ("forget_after_s", 5.0),
            ("horizon_m", 100.0),
            ("use_intent", True),
            ("stop_margin_m", 2.0),
            # Brief lane-match losses (the demo route cuts between parallel lanelets 17/18)
            # are bridged by dead-reckoning the route arc on the ego's own speed.
            ("arc_hold_s", 1.0),
            # Remote limits: measured urban AWSIM envelope (tools/intent_compliance.py).
            ("remote_a_min", -3.5), ("remote_a_max", 3.5), ("remote_v_max", 17.0),
            # Ego limits. AWSIM's AccelVehicle does not clamp the commanded acceleration;
            # the Lexus tracked +5.2 / -4.2 m/s^2 (2026-12-09 bags), so these are deliverable.
            ("ego_a_min", -4.0), ("ego_a_max", 2.5), ("ego_v_max", 8.0),
            ("fail_brake", -3.0),               # off route, or on shutdown
            # V2I traffic signals (trusted infrastructure, see cav_v2x.signals).
            ("use_signals", True),
            ("signals_topic", "/v2x/traffic_signals"),
            ("signal_max_age_s", 1.0),          # older states count as unknown (no constraint)
            ("amber_decel", 3.0),               # stop at amber only if this braking suffices
            ("signal_margin_m", 1.0),           # stop this far before the stop line
            ("decision_topic", "/cav/ego/decision"),
            ("control_topic", "/control/command/control_cmd"),
            ("gear_topic", "/control/command/gear_cmd"),
        ])
        c = self._cfg = {x.name: x.value for x in p}
        self._sid = parse_station_name(c["receiver"])
        self._remote = Limits(a_min=c["remote_a_min"], a_max=c["remote_a_max"], v_min=0.0, v_max=c["remote_v_max"])
        self._ego_lim = Limits(a_min=c["ego_a_min"], a_max=c["ego_a_max"], v_min=0.0, v_max=c["ego_v_max"])

        self._lmap = LaneMap(c["map_path"])
        self._preds = {}
        for lane in self._lmap.lanes.values():
            for nxt in lane.following:
                self._preds.setdefault(nxt, set()).add(lane.id)
        self._route = None
        self._line = None
        self._arc = None                    # last MATCHED route arc and its time
        self._arc_t = None
        self._ego = None                    # the ego's own latest Actor
        self._table = NeighborTable()
        self._signals = {}                  # traffic_light id -> (receive time, [(color, shape)])
        self._stats = {"ticks": 0, "off_route": 0, "unmatched": 0, "pairs": 0, "bad_intent": 0, "incompatible": 0,
                       "arc_held": 0, "red_remote": 0, "signal_stop": 0,
                       "diverge_behind": 0}

        base = f"{c['rx_prefix']}/{station_name(self._sid)}"
        self.create_subscription(V2xStatus, f"{base}/status", self._on_status, V2X_QOS)
        self.create_subscription(V2xIntent, f"{base}/intent", self._on_intent, V2X_QOS)
        self.create_subscription(TrackedObjects, c["actors_topic"], self._on_actors, qos_profile_sensor_data)
        if c["use_signals"]:
            self.create_subscription(TrafficLightGroupArray, c["signals_topic"], self._on_signals, 10)
        self._decision = self.create_publisher(String, c["decision_topic"], V2X_QOS)
        self._control = self.create_publisher(Control, c["control_topic"], CONTROL_QOS)
        self._gear = self.create_publisher(GearCommand, c["gear_topic"], CONTROL_QOS)
        self._gear.publish(GearCommand(command=GearCommand.DRIVE))     # latched (transient local)
        self.create_timer(1.0 / c["rate_hz"], self._tick)
        self.create_timer(10.0, self._log_stats)
        self.get_logger().info(
            f"ego app (trusting):{len(self._lmap.lanes)} lanes, listening on {base}/*, "
            f"remote a [{self._remote.a_min}, {self._remote.a_max}] v <= {self._remote.v_max}, "
            f"ego a [{self._ego_lim.a_min}, {self._ego_lim.a_max}] v <= {self._ego_lim.v_max}")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ inputs

    def _on_actors(self, msg: TrackedObjects):
        # Own state only: every other object in this message is ground truth the ego must not see.
        t = stamp_seconds(msg.header)
        for obj in msg.objects:
            if decode_object_id(obj.object_id.uuid) == self._sid:
                self._ego = actor_from_tracked_object(obj, t)
                return

    def _on_signals(self, msg: TrafficLightGroupArray):
        now = self._now()
        for g in msg.traffic_light_groups:
            self._signals[g.traffic_light_group_id] = (now, [(e.color, e.shape) for e in g.elements])

    def _aspect(self, group: int, turn: str, now: float):
        got = self._signals.get(group)
        if got is None or now - got[0] > self._cfg["signal_max_age_s"]:
            return None
        return aspect(got[1], turn)

    def _held_by_red(self, e, speed: float, now: float) -> bool:
        """The remote faces red before the zone and can still stop for it: it will not enter while red."""
        return self._cfg["use_signals"] and any(
            self._aspect(g, turn, now) == STOP and can_stop(speed, d, -self._remote.a_min) for g, d, turn in e.stops)

    def _signal_command(self, front: float, v: float, now: float):
        """Ego's own signals ahead on the route: (accel, (id, distance, aspect)) of the most restrictive one."""
        best = (math.inf, None)
        if not self._cfg["use_signals"]:
            return best
        for g, s, turn in self._route.stops:
            d = s - front - self._cfg["signal_margin_m"]
            if d < -self._cfg["signal_margin_m"] or d > self._cfg["horizon_m"]:
                continue
            a = self._aspect(g, turn, now)
            if a == STOP and can_stop(v, d, -self._ego_lim.a_min) or a == CAUTION and can_stop(v, d, self._cfg["amber_decel"]):
                u = stop_accel(d, v, self._ego_lim)
                if u < best[0]:
                    best = (u, (g, round(d, 2), a))
        return best

    def _on_status(self, m: V2xStatus):
        self._table.on_status(StatusClaim(
            sender_id=m.sender_id, msg_count=m.msg_count, stamp=stamp_seconds(m.header),
            x=m.position.x, y=m.position.y, heading=m.heading, speed=m.speed,
            acceleration=m.acceleration, yaw_rate=m.yaw_rate, length=m.length, width=m.width), self._now())

    def _on_intent(self, m: V2xIntent):
        self._table.on_intent(IntentClaim(
            sender_id=m.sender_id, msg_count=m.msg_count, stamp=stamp_seconds(m.header),
            valid_until=_secs(m.valid_until), speed_min=m.speed_min, speed_max=m.speed_max,
            accel_min=m.accel_min, accel_max=m.accel_max), self._now())

    # ------------------------------------------------------------------ route

    def _ensure_route(self, ego) -> bool:
        if self._route is not None:
            return True
        lanes = [int(l) for l in self._cfg["route_lanelets"] if l]
        if lanes:
            source = "route_lanelets"
        else:
            cands = self._lmap.candidates(ego.x, ego.y, ego.heading)
            if not cands:
                return False
            lanes, source = straight_route(self._lmap, cands[0][1]), "straight-ahead fallback (may differ from the driven route)"
        self._route = EgoRoute(self._lmap, lanes)
        self._line = RouteLine(self._lmap, lanes)
        self.get_logger().info(f"ego route from {source}: {len(lanes)} lanelets, {self._route.length:.0f} m: {lanes}")
        return True

    # ------------------------------------------------------------------ decision

    def _intent_for(self, nb, now):
        if not self._cfg["use_intent"]:
            return None
        ic = self._table.intent_at(nb, now)
        if ic is None:
            return None
        it = Intent(v_lo=ic.speed_min, v_hi=ic.speed_max, a_lo=ic.accel_min, a_hi=ic.accel_max)
        lim = it.restrict(self._remote)
        if lim.v_min > lim.v_max or lim.a_min > lim.a_max:
            self._stats["bad_intent"] += 1      # claim lies wholly outside the physical limits
            return None
        return it

    def _tick(self):
        ego = self._ego
        if ego is None or not self._ensure_route(ego):
            return
        now = self._now()
        self._stats["ticks"] += 1
        self._table.prune(now, self._cfg["forget_after_s"])
        out = {"t": round(now, 3), "v2": round(ego.speed, 3)}

        arc = self._route.locate(self._lmap, ego.x, ego.y, ego.heading, self._arc)
        held = arc is None and self._arc is not None and now - self._arc_t <= self._cfg["arc_hold_s"]
        if held:
            arc = self._arc + ego.speed * (now - self._arc_t)
            self._stats["arc_held"] += 1
        elif arc is None:
            # Lost the route for longer than arc_hold_s: brake (fail-safe).
            self._stats["off_route"] += 1
            out.update(action="off_route", accel=None, pairs=[])
            self._decision.publish(String(data=json.dumps(out)))
            self.send(self._cfg["fail_brake"], 0.0)
            return
        else:
            self._arc, self._arc_t = arc, now

        pairs, unmatched = [], 0
        fresh = [nb for nb in self._table.fresh(now, self._cfg["max_status_age_s"]) if nb.sender_id != self._sid]
        for nb in fresh:
            st = nb.status.advanced(now - nb.status.stamp)
            cands = self._lmap.candidates(st.x, st.y, st.heading)
            if not cands:
                unmatched += 1                  # claimed pose is on no lane
                continue
            starts = [(lid, a) for score, lid, a in cands[:3] if score <= cands[0][0] + 1.0]
            intent = self._intent_for(nb, now)
            for e in encounters(self._lmap, self._route, arc, ego.length, starts, st.length, self._cfg["horizon_m"]):
                if self._held_by_red(e, st.speed, now):
                    self._stats["red_remote"] += 1
                    continue
                # Lanes that split from a common lanelet overlap at the split. A remote farther
                # from that zone than the ego is behind it on the shared approach: it cannot
                # get there first without overtaking (car following, outside Wang's model).
                # shortcut: assumes the remote comes via the shared predecessor; a lane with
                # several predecessors could also be reached from elsewhere.
                if e.r1 > e.r2 and self._preds.get(e.lane_ego, set()) & self._preds.get(e.lane_remote, set()):
                    self._stats["diverge_behind"] += 1
                    continue
                scn = Scenario(L=0.0, l=0.0, remote=self._remote, ego=self._ego_lim, s1=e.s1, s2=e.s2)
                c = classify(scn, e.r1, st.speed, e.r2, ego.speed, intent)
                accel, action = command(c.decision, e.r2, ego.speed, c.b.tq1, self._ego_lim, self._cfg["stop_margin_m"])
                pairs.append(dict(
                    sender=station_name(nb.sender_id), lane_ego=e.lane_ego, lane_remote=e.lane_remote,
                    r1=_num(e.r1), v1=_num(st.speed), r2=_num(e.r2), s1=_num(e.s1), s2=_num(e.s2),
                    intent=intent is not None, P=c.P, Q=c.Q, unified=c.unified,
                    p1=_num(c.b.p1), p2=_num(c.b.p2), q1=_num(c.b.q1), q2=_num(c.b.q2), tq1=_num(c.b.tq1),
                    action=action, accel=_num(accel), age=_num(now - nb.status.stamp)))

        self._stats["unmatched"] += unmatched
        self._stats["pairs"] += len(pairs)
        if pairs:
            chosen = min(pairs, key=lambda q: q["accel"])
            accel, action = chosen["accel"], chosen["action"]
        else:
            accel, action = self._ego_lim.a_max, "free"
        sig_accel, sig = self._signal_command(arc + 0.5 * ego.length, ego.speed, now)
        if sig_accel < accel:
            accel, action = sig_accel, "signal_stop"
            self._stats["signal_stop"] += 1
        # Someone must be passed (ahead is the only guaranteed choice against them)
        # while the winning command is weaker than full throttle.
        incompatible = accel < self._ego_lim.a_max and any(q["action"] == AHEAD and q["Q"] != GREEN for q in pairs)
        self._stats["incompatible"] += incompatible

        st = steer(self._line, ego.x, ego.y, ego.heading, arc, ego.speed)
        cruise = cruise_accel(ego.speed, st, self._route.length - arc)
        if action == AHEAD:
            cmd = accel if ego.speed < self._ego_lim.v_max else min(0.0, cruise)
        else:
            cmd = min(cruise, accel)
        out.update(arc=round(arc, 2), arc_held=held, action=action, accel=accel, cmd=round(cmd, 3),
                   steer=round(st, 4), incompatible=bool(incompatible), signal=sig,
                   neighbors=len(fresh), unmatched=unmatched, pairs=pairs)
        self._decision.publish(String(data=json.dumps(out)))
        self.send(cmd, st)

    def send(self, accel: float, steer_angle: float):
        m = Control()
        m.stamp = m.lateral.stamp = m.longitudinal.stamp = self.get_clock().now().to_msg()
        m.lateral.steering_tire_angle = float(steer_angle)
        m.longitudinal.acceleration = float(accel)
        m.longitudinal.is_defined_acceleration = True
        self._control.publish(m)

    def _log_stats(self):
        s = self._stats
        self.get_logger().info(
            f"ticks {s['ticks']} (off route {s['off_route']}, arc held {s['arc_held']}) | neighbours known {len(self._table.neighbors)} | "
            f"pairs {s['pairs']}, unmatched claims {s['unmatched']}, unusable intents {s['bad_intent']}, "
            f"incompatible ticks {s['incompatible']} | red-held remote pairs {s['red_remote']}, signal-stop ticks {s['signal_stop']}")


def main():
    # Keep the context alive on SIGINT so the final brake command can still be sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = EgoApp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():          # a take() racing launch's SIGINT shutdown is not a crash
            raise
    finally:
        # shortcut: AWSIM holds the last command forever, so only a clean exit brakes the ego;
        # a hard crash leaves it driving. Add a watchdog on the AWSIM side if that matters.
        if rclpy.ok():
            node.send(node._cfg["fail_brake"], 0.0)
            time.sleep(0.2)     # let the reliable writer deliver it
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
