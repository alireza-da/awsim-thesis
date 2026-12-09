"""Policies that turn an actor's current state into an honest intent claim.

Wang et al. (Definition 2) let a vehicle announce bounds on its future speed
and acceleration. An NPC in AWSIM has no announced plan, so its "honest"
intent has to be derived. The default policy here is a *nominal kinematic
envelope*: the speed range reachable under AWSIM's nominal NPC acceleration
and deceleration over the horizon.

The envelope is calibrated on measured AWSIM traffic, not on the NPC config.
The configured nominal values (+3 / -2 m/s^2) are exceeded routinely: in
three recorded runs (23 NPCs, 167k samples, tools/intent_compliance.py) NPCs
reached -3.0 / +3.3 m/s^2 (p0.1 / p99.9), and an honest sender claiming
[-2, +3] broke 18.8% of its 5 s intents. Claiming [-3.5, +3.5] leaves 0.30%,
all from one NPC's 2 s kinematic hiccup (single-frame position glitches of
AWSIM's NPC motion, |a| up to 65 m/s^2). NPCs can also brake at
SuddenDeceleration / AbsoluteDeceleration (4 / 20 m/s^2) when cut off.

So honest senders still occasionally make false claims. That is a real
property of the testbed: a trust module must not read every intent violation
as malice. Measure it rather than hide it.
"""
import math
from dataclasses import dataclass
from typing import Optional

from .actors import Actor

# Measured envelope of AWSIM NPC traffic (see docstring).
CALIBRATED_ACCELERATION = 3.5
CALIBRATED_DECELERATION = 3.5


@dataclass(frozen=True)
class Intent:
    valid_until: float
    speed_min: float
    speed_max: float
    accel_min: float
    accel_max: float


@dataclass(frozen=True)
class NominalEnvelopePolicy:
    horizon_s: float = 5.0
    accel_max: float = CALIBRATED_ACCELERATION
    decel_max: float = CALIBRATED_DECELERATION
    speed_cap: float = 25.0

    def intent(self, actor: Actor) -> Intent:
        v = actor.speed
        return Intent(
            valid_until=actor.stamp + self.horizon_s,
            speed_min=max(0.0, v - self.decel_max * self.horizon_s),
            speed_max=min(self.speed_cap, v + self.accel_max * self.horizon_s),
            accel_min=-self.decel_max,
            accel_max=self.accel_max,
        )


# ---------------------------------------------------------------------------
# Plan-based honest intent
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Plan:
    """A vehicle's own short-term plan: planned speed at stamp + k * dt."""
    station_id: int
    stamp: float
    dt: float
    speeds: tuple          # m/s, speeds[0] = speed at stamp
    released: tuple = ()   # same, if every stop point vanished now (upper bound); may be empty

    def window(self, t0: float, t1: float, released: bool = False):
        """Planned speeds and accelerations over [t0, t1] (clipped to the plan)."""
        prof = self.released if released else self.speeds
        k0 = max(0, int((t0 - self.stamp) / self.dt))
        k1 = min(len(prof) - 1, int(math.ceil((t1 - self.stamp) / self.dt)))
        v = prof[k0:k1 + 1]
        a = [(v[i + 1] - v[i]) / self.dt for i in range(len(v) - 1)]
        return v, a


def plan_from_predicted_object(obj, stamp: float) -> Optional[Plan]:
    """Decode NpcPlanPublisher's PredictedObject: planned speeds from the spacing
    of the front-centre poses (the first speed is the current speed)."""
    from .actors import decode_object_id
    k = obj.kinematics
    if not k.predicted_paths:
        return None
    p = k.predicted_paths[0]
    dt = p.time_step.sec + p.time_step.nanosec * 1e-9
    if dt <= 0 or len(p.path) < 2:
        return None
    v0 = k.initial_twist_with_covariance.twist.linear.x

    def profile(path):
        # Mean planned speed over each interval, taken as the speed at its end. (Inverting
        # means into point speeds, v[k+1] = 2*mean - v[k], alternates and amplifies error.)
        xs = [(q.position.x, q.position.y) for q in path]
        return tuple([v0] + [math.hypot(b[0] - a[0], b[1] - a[1]) / dt for a, b in zip(xs, xs[1:])])

    released = profile(k.predicted_paths[1].path) if len(k.predicted_paths) > 1 else ()
    return Plan(station_id=decode_object_id(obj.object_id.uuid), stamp=stamp, dt=dt,
                speeds=profile(p.path), released=released)


@dataclass(frozen=True)
class PlanPolicy:
    """Honest intent from the sender's own plan: the planned speed and acceleration
    ranges over the horizon, widened by margins. With `use_released`, the upper
    bounds come from the released profile (what the sender does if its stop points
    vanish), because plans assume the world stays as it is and their errors are
    mostly "went faster than planned" (lights turn green). Falls back to `fallback`
    when no usable plan covers the request (e.g. the ego, or a stale plan)."""
    horizon_s: float = 3.0
    margin_v: float = 1.0
    margin_a: float = 0.5
    max_age_s: float = 0.5
    use_released: bool = True
    fallback: NominalEnvelopePolicy = NominalEnvelopePolicy()

    def intent(self, actor: Actor, plan: Optional[Plan] = None) -> Intent:
        if plan is None or not (0.0 <= actor.stamp - plan.stamp <= self.max_age_s):
            return self.fallback.intent(actor)
        t0, t1 = actor.stamp, actor.stamp + self.horizon_s
        v, a = plan.window(t0, t1)
        if len(v) < 2:
            return self.fallback.intent(actor)
        v = list(v) + [actor.speed]                 # the claim must cover where the sender is now
        v_hi, a_hi = v, a
        if self.use_released and plan.released:
            rv, ra = plan.window(t0, t1, released=True)
            v_hi, a_hi = v + list(rv), a + ra
        return Intent(valid_until=min(t1, plan.stamp + plan.dt * (len(plan.speeds) - 1)),
                      speed_min=max(0.0, min(v) - self.margin_v),
                      speed_max=max(v_hi) + self.margin_v,
                      accel_min=min(a + [0.0]) - self.margin_a,
                      accel_max=max(a_hi + [0.0]) + self.margin_a)
