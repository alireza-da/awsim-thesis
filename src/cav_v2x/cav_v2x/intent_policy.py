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
from dataclasses import dataclass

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
