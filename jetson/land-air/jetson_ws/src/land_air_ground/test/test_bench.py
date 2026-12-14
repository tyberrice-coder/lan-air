"""Exercise real MAVLink frames on an in-memory port with a one-frame ACK lag."""
import struct

import pytest

from land_air_ground import bench
from test_usb import MemoryPort, heartbeat, peer, receive, report


class BenchPort(MemoryPort):
    def __init__(self):
        super().__init__()
        self.sender = peer()
        self.now = 1.
        self.commands = []
        self.stamp = 1_000_000
        self.channel, self.reason, self.flags = 2, 0, 0x17
        self.session = self.seq = 0
        self.peaks = (-32768, -32768)
        self.fault = ''

    def wait(self, seconds):
        self.now += seconds

    def write(self, data):
        msg, = self.sender.parse_buffer(data)
        assert (msg.get_srcSystem(), msg.get_srcComponent()) == (42, 191)
        if msg.get_type() == 'HEARTBEAT':
            receive(self, self.sender, heartbeat(self.sender))
            return len(data)
        assert msg.get_type() == 'TUNNEL' and msg.payload_type == 0xca73
        assert (msg.target_system, msg.target_component, msg.payload_length) == (1, 1, 37)
        fields = struct.unpack_from('<4sQQQIhhB', bytes(msg.payload))
        magic, session, epoch, challenge, seq, left, right, active = fields
        assert magic == b'LAB1'
        self.commands.append((self.now, seq, left, right, active))
        if session:
            assert epoch == 7 and challenge <= self.stamp
            assert (left, right, active) in ((0, 0, 0), (1, 0, 1), (0, 1, 1))
        else:
            assert not any(fields[1:])

        if not (self.fault == 'duplicate on stop' and self.flags == 0x57 and not active):
            self.stamp += 30_000
        payload = struct.pack('<4sQQQIBBBhh', b'LAB1', self.stamp, 7, self.session,
                              self.seq, self.flags, self.channel, self.reason, *self.peaks)
        kind = 0xca72 if self.fault == 'old firmware' else 0xca74
        if self.fault != 'lose active reply' or not active:
            receive(self, self.sender, report(self.sender, payload, kind=kind))
        if session and self.fault != 'no ack':
            self.session = session + int(self.fault == 'foreign session')
            self.seq = seq
            if active:
                self.peaks = (left * 80, -right * 80)
                self.flags = 0x57
                if self.fault == 'interrupt':
                    raise KeyboardInterrupt
                if self.fault == 'release':
                    self.flags, self.reason = 0x13, 6
            elif self.flags == 0x57:
                self.flags, self.reason = 0x17, 9
                if self.fault == 'wrong stop ack':
                    self.seq -= 1
        return len(data)


@pytest.fixture
def rig(monkeypatch):
    port = BenchPort()
    monkeypatch.setattr(bench, 'sleep', port.wait)
    link = bench.BenchLink(port, clock=lambda: port.now)
    yield link, port
    link.close()


def test_status_never_requests_a_session(rig):
    link, port = rig
    port.reason = 11
    assert link.status().reason == 11
    link.close()
    assert [c[1:] for c in port.commands] == [(0, 0, 0, 0)]


@pytest.mark.parametrize('side, expected', [('left', (1, 0)), ('right', (0, 1))])
def test_pulse_requires_zero_ack_and_one_side_then_verified_stop(rig, side, expected):
    link, port = rig
    result = link.pulse(side, link.status())
    active = [c for c in port.commands if c[-1]]
    assert len(active) == 6
    assert {c[2:4] for c in active} == {expected}
    assert [c[1:] for c in port.commands[:3]] == [(0, 0, 0, 0), (1, 0, 0, 0), (2, 0, 0, 0)]
    assert port.commands[1][0] - port.commands[0][0] >= .029
    stop = [c for c in port.commands if c[1]][-1]
    assert stop[0] - active[0][0] == pytest.approx(.18)
    assert stop[1:] == (result.seq, 0, 0, 0)
    assert result.reason == 9 and result.flags == 0x17
    assert (result.left, result.right) == (expected[0]*80, -expected[1]*80)


def test_same_stamp_on_stop_retries_query_only(rig):
    link, port = rig
    port.fault = 'duplicate on stop'
    final = link.pulse('left', link.status())
    assert final.reason == 9
    assert port.commands[-1][1:] == (0, 0, 0, 0)
    assert port.commands[-2][1:] == (final.seq, 0, 0, 0)


@pytest.mark.parametrize('fault', ['no ack', 'foreign session', 'old firmware',
                                   'not authorized', 'wrong channel', 'expired', 'armed'])
def test_no_motion_if_handshake_fails(rig, fault):
    link, port = rig
    port.fault = fault
    if fault == 'not authorized':
        port.reason = 11
    if fault == 'wrong channel':
        port.channel = 9
    with pytest.raises(RuntimeError):
        first = link.status()
        if fault == 'expired':
            port.wait(.2)
        if fault == 'armed':
            receive(port, port.sender, port.sender.heartbeat_encode(2, 12, 128, 0, 3))
        link.pulse('right', first)
    assert not any(c[-1] for c in port.commands)


@pytest.mark.parametrize('fault', ['interrupt', 'release', 'lose active reply', 'wrong stop ack'])
def test_fault_requests_zero_and_never_restarts(rig, fault):
    link, port = rig
    port.fault = fault
    with pytest.raises(KeyboardInterrupt if fault == 'interrupt' else RuntimeError):
        link.pulse('left', link.status())
    writes = [c for c in port.commands if c[1]]
    assert any(c[-1] for c in writes)
    assert writes[-1][2:] == (0, 0, 0)
    if fault != 'wrong stop ack':
        assert sum(c[-1] for c in writes) <= 2
