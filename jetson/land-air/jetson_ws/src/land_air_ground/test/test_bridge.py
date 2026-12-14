from types import SimpleNamespace

import pytest

from land_air_ground.bridge import LinkGate


class SimLink:
    def __init__(self):
        self.now = 1.0
        self.gate = LinkGate(lambda: self.now)

    def report(self, **changes):
        self.now += 0.01
        wall_us = int(self.now * 1e6)
        fields = dict(timestamp=wall_us, mode_epoch=1, ground_mode=True, rc_valid=True,
                      auto_permitted=True, manual_override=False, propulsion_inhibited=True,
                      tracks_active=self.gate.active, fault_flags=0,
                      ack_sequence=self.gate.sequence, ack_session_id=self.gate.session_id)
        fields.update(changes)
        self.gate.observe(SimpleNamespace(**fields), wall_us)

    def start(self):
        self.report()
        assert self.gate.command(0., 0., False) == (0., 0., False)
        self.report()
        assert not self.gate.reason
        assert self.gate.command(.12, -.1, True) == (.12, -.1, True)
        self.report()
        assert not self.gate.reason


def test_probe_required_before_motion():
    link = SimLink()
    assert link.gate.command(.1, .1, True) == (0., 0., False)
    link.report()
    assert link.gate.reason  # unsynchronized epoch
    link.gate.command(.1, .1, False)
    link.report()
    assert link.gate.command(.1, .1, True) == (.1, .1, True)


@pytest.mark.parametrize('change', [
    dict(mode_epoch=2), dict(ground_mode=False), dict(rc_valid=False), dict(auto_permitted=False),
    dict(manual_override=True), dict(fault_flags=4), dict(propulsion_inhibited=False),
    dict(ack_session_id=0), dict(ack_sequence=99), dict(tracks_active=False),
    dict(timestamp=0), dict(timestamp=2_000_000),
])
def test_loss_of_authority_is_latched(change):
    link = SimLink()
    link.start()
    link.report(**change)
    assert link.gate.reason
    assert link.gate.command(.2, .2, True) == (0., 0., False)


def test_fresh_status_cannot_keep_a_frozen_ack_alive():
    link = SimLink()
    link.start()
    old = link.gate.sequence
    for _ in range(3):
        link.now += .045
        link.report(ack_sequence=old)
        link.gate.command(.1, .1, True)
    assert link.gate.reason
    assert not link.gate.active


def test_timeout_then_new_disabled_probe_and_operator_reset():
    link = SimLink()
    link.start()
    link.now += .22
    link.report()  # delayed callback must not hide the outage
    assert link.gate.command(.2, .2, True) == (0., 0., False)
    link.report()
    assert link.gate.reason
    link.gate.reset()
    assert link.gate.command(.2, .2, True) == (.2, .2, True)


@pytest.mark.parametrize('value', [float('nan'), float('inf'), .31, -.31])
def test_invalid_speed_disables_both_tracks(value):
    link = SimLink()
    link.start()
    assert link.gate.command(.1, value, True) == (0., 0., False)
    assert link.gate.reason
