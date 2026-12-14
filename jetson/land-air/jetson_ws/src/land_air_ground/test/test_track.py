"""Exercise the fold-capable firmware over MAVLink 2 without real USB hardware."""
import struct
import sys

import pytest

from land_air_ground import bench, track
from test_usb import MemoryPort, heartbeat, peer, receive, report


class TrackPort(MemoryPort):
    """A report describes the board's state one tick before the request."""

    def __init__(self, solo=False):
        super().__init__()
        self.sender = peer()
        self.now = 1.
        self.commands = []
        self.stamp, self.epoch = 1_000_000, 7
        self.channel = self.session = self.seq = self.reason = self.source = 0
        self.flags = 0x17
        self.peaks = (-32768, -32768)
        self.positions = (1141, 2959, 910, 910)
        self.solo = solo
        self.magic, self.kind = (b'LAS3', 0xca7a) if solo else (b'LAF2', 0xca76)
        self.fault = ''

    def wait(self, seconds):
        self.now += seconds

    def write(self, data):
        msg, = self.sender.parse_buffer(data)
        assert (msg.get_srcSystem(), msg.get_srcComponent()) == (42, 191)
        if msg.get_type() == 'HEARTBEAT':
            receive(self, self.sender, heartbeat(self.sender))
            return len(data)
        assert msg.get_type() == 'TUNNEL' and msg.payload_type == (0xca79 if self.solo else 0xca75)
        assert (msg.target_system, msg.target_component, msg.payload_length) == (1, 1, 37)
        magic, session, epoch, stamp, seq, left, right, active = struct.unpack_from(
            '<4sQQQIhhB', bytes(msg.payload))
        assert magic == (b'LAS3' if self.solo else b'LAF2')
        self.commands.append((session, seq, left, right, active))
        if seq:
            assert epoch == self.epoch and 0 < stamp <= self.stamp
        else:
            assert not any((session, epoch, stamp, left, right, active))
        self.stamp += 30_000
        payload = struct.pack('<4sQQQIBBBhhhhhhB', self.magic, self.stamp, self.epoch,
                              self.session, self.seq, self.flags, self.channel, self.reason,
                              *self.peaks, *self.positions, self.source)
        if not active or self.fault != 'lost reply':
            receive(self, self.sender, report(self.sender, payload, kind=self.kind))
        if session and self.fault != 'no handshake':
            self.session, self.seq = session, seq
            self.source = 1 if self.fault == 'manual' else 2
            if active:
                assert (left, right) in ((1, 0), (0, 1))
                self.flags, self.peaks = 0x57, (left*80, -right*80)
                if self.fault == 'interrupt':
                    raise KeyboardInterrupt
                if self.fault == 'fold moved':
                    self.positions = (1141, 2959, 2050, 2050)
            elif self.flags == 0x57:
                self.flags, self.reason = 0x17, 9
                if self.fault == 'invalid receipt':
                    self.source = 0
        elif not session and seq:
            assert stamp == self.stamp - 30_000
            assert (seq, left, right, active) == (1, 0, 0, 0)
            self.epoch += int(self.fault != 'same epoch')
            self.session, self.seq, self.source, self.reason = 0, 1, 0, 20
            if self.fault != 'still active':
                self.flags = 0x13
        return len(data)


@pytest.fixture(params=[False, True], ids=['LAF2', 'LAS3'])
def rig(monkeypatch, request):
    port = TrackPort(request.param)
    monkeypatch.setattr(bench, 'sleep', port.wait)
    monkeypatch.setattr(sys.stdin, 'isatty', lambda: True)
    monkeypatch.setattr('builtins.input', lambda _: 'SOLO' if port.solo else 'YES')
    cls = track.SoloLink if port.solo else track.TrackLink
    link = cls(port, clock=lambda: port.now)
    yield link, port
    link.close()


def test_status_during_ground_conversion_is_read_only(rig):
    link, port = rig
    port.reason = 12
    port.positions = (1141, 2959, -32768, 910)
    status = link.status()
    assert '变形中' in status.describe() and '无采样' in status.describe()
    assert not status.aligned()
    link.close()
    assert port.commands == [(0, 0, 0, 0, 0)]


@pytest.mark.parametrize('side,expected,target', [('left', (1, 0), 910), ('right', (0, 1), 2050)])
def test_pulse_after_confirmation_and_second_idle_query(rig, side, expected, target):
    link, port = rig
    port.positions = (1141-35, 2959+35, target+35, target)
    final = link.pulse(side, link.status())
    assert port.commands[:2] == [(0, 0, 0, 0, 0)]*2
    writes = [cmd for cmd in port.commands if cmd[0]]
    assert [cmd[1:] for cmd in writes[:2]] == [(1, 0, 0, 0), (2, 0, 0, 0)]
    assert [cmd[2:] for cmd in writes[2:-1]] == [(*expected, 1)]*6
    assert writes[-1] == (final.session, final.seq, 0, 0, 0)
    assert (final.source, final.reason, final.flags) == (2, 9, 0x17)
    bench.verify_peaks(final, side)


@pytest.mark.parametrize('field,value', [
    ('magic', b'LAB1'), ('magic', b'LAV2'), ('kind', 0xca74),
    ('source', 2), ('source', 3), ('channel', 2), ('reason', 12), ('flags', 0x57),
    ('positions', (1141, 2959, 1000, 1000)), ('positions', (1105, 2959, 910, 910)),
    ('positions', (1141, 2995, 910, 910)), ('positions', (1141, 2959, 946, 910)),
])
def test_wrong_protocol_owner_posture_or_channel_never_request_access(rig, field, value):
    link, port = rig
    setattr(port, field, value)
    with pytest.raises(RuntimeError):
        link.pulse('left', link.status())
    assert not any(cmd[1] for cmd in port.commands)


@pytest.mark.parametrize('fault', ['pipe', 'cancel', 'epoch', 'armed', 'manual', 'target'])
def test_prompt_requires_explicit_interactive_yes_and_rechecks(rig, monkeypatch, fault):
    link, port = rig
    monkeypatch.setattr(sys.stdin, 'isatty', lambda: fault != 'pipe')

    def confirm(_):
        assert fault != 'pipe'
        port.wait(4.)
        if fault == 'epoch':
            port.epoch += 1
        if fault == 'armed':
            receive(port, port.sender, port.sender.heartbeat_encode(2, 12, 128, 0, 3))
            link.next_heartbeat = port.now + .5
        if fault == 'manual':
            port.source = 1
        if fault == 'target':
            port.positions = (1141, 2959, 2050, 2050)
        if fault == 'cancel':
            return 'YES' if port.solo else 'SOLO'
        return 'SOLO' if port.solo else 'YES'

    monkeypatch.setattr('builtins.input', confirm)
    with pytest.raises(RuntimeError):
        link.pulse('right', link.status())
    assert not any(cmd[1] for cmd in port.commands)


@pytest.mark.parametrize('fault', ['no handshake', 'manual', 'lost reply', 'interrupt',
                                   'fold moved', 'invalid receipt'])
def test_bad_session_or_motion_error_never_restarts(rig, fault):
    link, port = rig
    port.fault = fault
    with pytest.raises(KeyboardInterrupt if fault == 'interrupt' else RuntimeError):
        link.pulse('left', link.status())
    writes = [cmd for cmd in port.commands if cmd[0]]
    assert writes[-1][2:] == (0, 0, 0)
    if fault in ('no handshake', 'manual'):
        assert not any(cmd[-1] for cmd in writes)
    elif fault != 'invalid receipt':
        assert 1 <= sum(cmd[-1] for cmd in writes) <= 2


@pytest.mark.parametrize('fault', ['', 'same epoch', 'still active'])
def test_standalone_stop_only_accepts_new_epoch_and_inactive_receipt(rig, fault):
    link, port = rig
    port.fault = fault
    port.session, port.seq, port.source, port.flags = 77, 3, 2, 0x57
    first = link.status()
    if fault:
        with pytest.raises(RuntimeError):
            link.revoke(first)
    else:
        assert link.revoke(first).reason == 20
    assert [cmd for cmd in port.commands if cmd[1]] == [(0, 1, 0, 0, 0)]


@pytest.mark.parametrize('field', ['magic', 'kind'])
def test_no_cross_protocol_or_automatic_fallback(rig, field):
    link, port = rig
    other = TrackPort(not port.solo)
    setattr(port, field, getattr(other, field))
    with pytest.raises(RuntimeError, match='bash land.sh rc'):
        link.status()
    assert not any(cmd[1] for cmd in port.commands)


@pytest.mark.parametrize('reason, phrase', [(21, '断电重启'), (22, '台架自检'),
                                             (23, '折叠'), (24, '外部停车')])
def test_interlocks_do_not_prompt_or_grant(rig, monkeypatch, reason, phrase):
    link, port = rig
    port.reason = reason
    monkeypatch.setattr('builtins.input', lambda _: pytest.fail('blocked operation prompted'))
    with pytest.raises(RuntimeError, match=phrase):
        link.pulse('left', link.status())
    assert port.commands == [(0, 0, 0, 0, 0)]


@pytest.mark.parametrize('reason', [11, 15])
def test_solo_wait_indication_does_not_require_radio(rig, reason):
    link, port = rig
    port.reason = reason
    text = link.status().describe()
    assert ('等待台架稳定' in text) == port.solo


def test_cli_selects_only_explicit_firmware_and_warns_before_motion(rig, monkeypatch, capsys):
    link, port = rig
    cls = track.SoloLink if port.solo else track.TrackLink
    monkeypatch.setattr(cls, 'open', lambda: link)
    monkeypatch.setattr(sys, 'argv', ['track.py'] + (['--solo'] if port.solo else []) + ['right'])

    def confirm(prompt):
        for phrase in ('无遥控', '独立断电', '拆桨', '架空', '机械固定', 'SOLO') if port.solo else ('YES', '两杆回中'):
            assert phrase in prompt
        assert not any(cmd[1] for cmd in port.commands)
        return 'SOLO' if port.solo else 'YES'

    monkeypatch.setattr('builtins.input', confirm)
    track.main()
    out = capsys.readouterr().out
    assert ('SOLO STOP ACK' if port.solo else 'TRACK STOP ACK') in out
    if port.solo:
        assert 'CH1、CH2' not in out and '不表示接收到遥控信号' in out
    else:
        assert '无需额外授权通道' in out
