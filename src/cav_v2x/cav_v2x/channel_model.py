"""Per-link V2X channel model: range, loss and delay.

Pure and seedable so experiments are reproducible and the behaviour can be
unit-tested without ROS. Deliberately simple — a ROS topic is perfect
broadcast, which cannot represent loss, latency or receiver-specific delivery,
and this adds exactly those. It is not a PHY model (no fading, interference or
channel congestion); for that see ns-3 based tools such as ms-van3t.

Loss grows from `base_loss` at zero distance to `edge_loss` at `range_m`,
quadratically, mimicking SNR falling with distance. Beyond `range_m` nothing
is delivered. Delay is uniform in [delay_mean - jitter, delay_mean + jitter],
clamped at zero.
"""
from dataclasses import dataclass
import random


@dataclass(frozen=True)
class ChannelConfig:
    range_m: float = 300.0
    base_loss: float = 0.0
    edge_loss: float = 0.0
    delay_mean: float = 0.005
    delay_jitter: float = 0.002

    def __post_init__(self):
        if self.range_m <= 0:
            raise ValueError("range_m must be positive")
        for name in ("base_loss", "edge_loss"):
            p = getattr(self, name)
            if not 0.0 <= p <= 1.0:
                raise ValueError(f"{name} must be in [0, 1], got {p}")
        if self.delay_mean < 0 or self.delay_jitter < 0:
            raise ValueError("delay_mean and delay_jitter must be non-negative")


# Outcome of one transmitter->receiver link.
DELIVERED = "delivered"
OUT_OF_RANGE = "out_of_range"
LOST = "lost"


def loss_probability(cfg: ChannelConfig, distance_m: float) -> float:
    if distance_m > cfg.range_m:
        return 1.0
    f = (distance_m / cfg.range_m) ** 2
    return cfg.base_loss + (cfg.edge_loss - cfg.base_loss) * f


class Channel:
    def __init__(self, cfg: ChannelConfig, seed: int = 0):
        self.cfg = cfg
        self._rng = random.Random(seed)

    def link(self, distance_m: float):
        """Decide one link. Returns (outcome, delay_s); delay_s is None unless delivered.

        The RNG is consumed in a fixed pattern per call (loss draw, then delay
        draw only when delivered), so a given seed and call sequence always
        reproduces the same outcomes.
        """
        if distance_m > self.cfg.range_m:
            return OUT_OF_RANGE, None
        if self._rng.random() < loss_probability(self.cfg, distance_m):
            return LOST, None
        lo = max(0.0, self.cfg.delay_mean - self.cfg.delay_jitter)
        hi = self.cfg.delay_mean + self.cfg.delay_jitter
        return DELIVERED, self._rng.uniform(lo, hi)
