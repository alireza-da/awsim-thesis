import math

import pytest

from cav_v2x.channel_model import (DELIVERED, LOST, OUT_OF_RANGE, Channel, ChannelConfig,
                                   loss_probability)


def test_beyond_range_is_never_delivered():
    ch = Channel(ChannelConfig(range_m=100.0), seed=1)
    assert all(ch.link(100.01)[0] == OUT_OF_RANGE for _ in range(100))


def test_ideal_channel_delivers_everything_in_range():
    ch = Channel(ChannelConfig(range_m=100.0, base_loss=0.0, edge_loss=0.0), seed=1)
    assert all(ch.link(d)[0] == DELIVERED for d in (0.0, 50.0, 100.0))


def test_loss_probability_is_quadratic_between_base_and_edge():
    cfg = ChannelConfig(range_m=200.0, base_loss=0.1, edge_loss=0.5)
    assert loss_probability(cfg, 0.0) == pytest.approx(0.1)
    assert loss_probability(cfg, 100.0) == pytest.approx(0.1 + 0.4 * 0.25)
    assert loss_probability(cfg, 200.0) == pytest.approx(0.5)
    assert loss_probability(cfg, 200.1) == 1.0


def test_empirical_loss_matches_configured_probability():
    cfg = ChannelConfig(range_m=100.0, base_loss=0.3, edge_loss=0.3)
    ch = Channel(cfg, seed=7)
    n = 20000
    lost = sum(ch.link(50.0)[0] == LOST for _ in range(n))
    # 0.3 +/- ~4 standard errors
    assert abs(lost / n - 0.3) < 4 * math.sqrt(0.3 * 0.7 / n)


def test_delay_stays_within_mean_plus_minus_jitter():
    ch = Channel(ChannelConfig(delay_mean=0.010, delay_jitter=0.004), seed=3)
    delays = [ch.link(10.0)[1] for _ in range(2000)]
    assert min(delays) >= 0.006 - 1e-12
    assert max(delays) <= 0.014 + 1e-12


def test_delay_is_clamped_at_zero():
    ch = Channel(ChannelConfig(delay_mean=0.001, delay_jitter=0.005), seed=3)
    assert all(ch.link(10.0)[1] >= 0.0 for _ in range(500))


def test_same_seed_reproduces_outcomes():
    cfg = ChannelConfig(range_m=100.0, base_loss=0.2, edge_loss=0.6)
    a, b = Channel(cfg, seed=42), Channel(cfg, seed=42)
    dists = [5.0 * i % 120 for i in range(300)]
    assert [a.link(d) for d in dists] == [b.link(d) for d in dists]


@pytest.mark.parametrize("kwargs", [
    {"range_m": 0.0}, {"base_loss": -0.1}, {"edge_loss": 1.5}, {"delay_mean": -1.0},
])
def test_invalid_config_is_rejected(kwargs):
    with pytest.raises(ValueError):
        ChannelConfig(**kwargs)
