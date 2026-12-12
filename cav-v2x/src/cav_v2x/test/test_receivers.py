"""5E: every present station as a receiver (channel) and as an equivocation target (injector)."""
from types import SimpleNamespace

import rclpy

from cav_v2x.attacks import History
from cav_v2x.channel_emulator import ChannelEmulator
from test_attacks import A, B, EGO, status_tx


def test_history_present_lists_stations_heard_recently():
    h = History()
    h.add(status_tx(A, 10.0).status)
    h.add(status_tx(B, 8.5).status)          # last heard 1.5 s ago: gone
    assert h.present(10.0) == [A]


def _deliveries(receivers, tx, present=(A, B, EGO), before=()):
    rclpy.init(args=["--ros-args", "-p", f"receivers:={receivers}"])
    try:
        n = ChannelEmulator()
        for sids in (before, present):            # `before`: an earlier tick's stations
            n._actors = {sid: SimpleNamespace(x=float(k), y=0.0) for k, sid in enumerate(sids)}
            n._queue.clear()
            n._on_tx(tx)
        got = {rx for _, _, rx, _, _ in n._queue}
        assert got <= set(n._receivers)       # every delivery has its inbox publishers
        assert n._stats["unknown_rx"] == 0
        n.destroy_node()
        return got
    finally:
        rclpy.shutdown()


def test_wildcard_delivers_to_every_present_station_but_the_sender():
    assert _deliveries("['*']", status_tx(A, 0.0)) == {B, EGO}


def test_wildcard_forgets_despawned_stations():
    assert _deliveries("['*']", status_tx(A, 0.0), present=(A, EGO), before=(A, B, EGO)) == {EGO}


def test_targets_still_restrict_wildcard_delivery():
    tx = status_tx(A, 0.0)
    tx.targets = [B]
    assert _deliveries("['*']", tx) == {B}


def test_explicit_receivers_unchanged():
    assert _deliveries("['ego']", status_tx(A, 0.0)) == {EGO}
