"""Policies that turn an actor's current state into an honest intent claim.

Wang et al. (Definition 2) let a vehicle announce bounds on its future speed
and acceleration. An NPC in AWSIM has no announced plan, so its "honest"
intent has to be derived. The default policy here is a *nominal kinematic
envelope*: the speed range reachable under AWSIM's nominal NPC acceleration
and deceleration over the horizon.

This is a placeholder, and it is not always true. AWSIM NPCs can brake at
SuddenDeceleration (4 m/s^2) and AbsoluteDeceleration (20 m/s^2); when they
do, an honest NPC under this policy has made a false claim. That is a real
property of the testbed, not a bug in this code: a trust module must not read
every intent violation as malice. Measure it rather than hide it.
"""
from dataclasses import dataclass

from .actors import Actor

# AWSIM NpcVehicleConfig defaults (URP demo scene).
AWSIM_NPC_ACCELERATION = 3.0
AWSIM_NPC_DECELERATION = 2.0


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
    accel_max: float = AWSIM_NPC_ACCELERATION
    decel_max: float = AWSIM_NPC_DECELERATION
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
