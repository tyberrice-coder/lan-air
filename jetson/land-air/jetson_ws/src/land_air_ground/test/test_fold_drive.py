"""Calibrated ground drive uses LAV2 only. No real serial devices."""
import os
import struct
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from land_air_ground import usb_mavlink as usb
from test_usb import MemoryPort, heartbeat, peer, receive, report


class FoldPort(MemoryPort):
    def __init__(self):
        super().__init__()
        self.sender = peer()
        self.now = 1.
        self.commands = []
        self.stamp, self.epoch, self.flags = 1_000_000, 7, 0x17
        self.session = self.seq = 0
        self.fault = ''

    def wait(self, seconds):
        self.now += seconds

    def reply(self):
        self.stamp += 25_000
        payload = struct.pack('<4sQQQIB', b'LAV2', self.stamp, self.epoch,
                              self.session, self.seq, self.flags)
        receive(self, self.sender, report(self.sender, payload,
                                         kind=0xca72 if self.fault == 'legacy' else 0xca78))

    def write(self, data):
        msg, = self.sender.parse_buffer(data)
        if msg.get_type() == 'HEARTBEAT':
            receive(self, self.sender, heartbeat(self.sender))
            return len(data)
        assert msg.get_type() == 'TUNNEL' and msg.payload_type == 0xca77
        assert (msg.get_srcSystem(), msg.get_srcComponent()) == (42, 191)
        assert (msg.target_system, msg.target_component, msg.payload_length) == (1, 1, 37)
        fields = struct.unpack_from('<4sQQQIhhB', bytes(msg.payload))
        magic, session, epoch, challenge, seq, left, right, active = fields
        assert magic == b'LAV2'
        self.commands.append(fields[1:])
        if not session:
            assert not any(fields[1:])
        if self.fault != 'offline':
            self.reply()  # Firmware replies before the next control tick.
        if session and self.fault != 'no ack':
            self.session, self.seq = session, seq
            self.flags = 0x57 if active else 0x17
        return len(data)


@pytest.fixture
def rig(monkeypatch):
    port = FoldPort()
    monkeypatch.setattr(usb, 'sleep', port.wait)
    monkeypatch.setattr(usb.sys, 'stdin', SimpleNamespace(isatty=lambda: True))
    monkeypatch.setattr('builtins.input', lambda _: 'YES')
    link = usb.FoldDriveBridge(port, clock=lambda: port.now)
    yield link, port
    link.close()


def test_fresh_challenge_after_interactive_delay_and_separate_start(rig, monkeypatch):
    link, port = rig

    def approve(_):
        assert port.commands == [(0,) * 7]
        port.wait(8.)
        return 'YES'

    monkeypatch.setattr('builtins.input', approve)
    link.send(.1, .1, True)
    assert not port.commands
    link.authorize()
    assert port.commands[:2] == [(0,) * 7] * 2
    assert port.commands[2] == (link.gate.session_id, 7, 1_050_000, 1, 0, 0, 0)
    assert link.ready() and link.report.ack_sequence == 1
    link.send(.1, .1, True)
    assert port.commands[-1][-3:] == (0, 0, 0)
    link.reset()
    for _ in range(12):
        port.wait(.05)
        link.send(.12, -.08, True)
        assert link.ready(), link.reason
        assert port.commands[-1][-3:] == (120, -80, 1)
    link.send(.1, .1, False)
    assert link.phase == 'finished' and not link.ready()
    assert [row for row in port.commands if row[0]][-1][-3:] == (0, 0, 0)
    count = len(port.commands)
    link.reset()
    link.send(.1, .1, True)
    assert len(port.commands) == count
    with pytest.raises(RuntimeError):
        link.authorize()


@pytest.mark.parametrize('fault', ['busy', 'not ready', 'epoch', 'legacy', 'offline',
                                   'refuse', 'pipe', 'zero epoch', 'armed'])
def test_never_claim_without_fresh_free_session_and_confirmation(rig, monkeypatch, fault):
    link, port = rig
    port.fault = fault
    if fault == 'pipe':
        monkeypatch.setattr(usb.sys.stdin, 'isatty', lambda: False)

    def approve(_):
        if fault == 'epoch':
            port.epoch += 1
        elif fault == 'busy':
            port.session = 33
        elif fault == 'not ready':
            port.flags = 0x13
        elif fault == 'zero epoch':
            port.epoch = 0
        elif fault == 'armed':
            receive(port, port.sender, port.sender.heartbeat_encode(2, 12, 128, 0, 3))
        return 'yes' if fault == 'refuse' else 'YES'

    monkeypatch.setattr('builtins.input', approve)
    with pytest.raises(RuntimeError):
        link.authorize()
    link.reset()
    link.send(.1, .1, True)
    link.close()
    assert port.commands and not any(row[0] for row in port.commands)


def test_claim_timeout_only_one_disabled_request(rig):
    link, port = rig
    port.fault = 'no ack'
    with pytest.raises(RuntimeError):
        link.authorize()
    link.reset()
    link.send(.12, .12, True)
    assert [row[-3:] for row in port.commands if row[0]] == [(0, 0, 0)]


def test_idle_reads_between_commands_cannot_extend_control(rig):
    link, port = rig
    link.authorize()
    count = len(port.commands)
    for _ in range(11):
        port.wait(.01)
        link.poll()
    assert len(port.commands) > count
    assert not any(row[0] for row in port.commands[count:])
    assert not link.ready() and '超时' in link.reason


def test_unconfirmed_stop_requires_operator_inspection(rig):
    link, port = rig
    link.authorize()
    link.reset()
    link.send(.12, .12, True)
    port.fault = 'offline'
    link.finish()
    assert not link.ready() and '未确认停止' in link.reason
    link.reset()
    assert not link.ready()


@pytest.mark.skipif(os.environ.get('LAND_ISOLATED_CHECK') != 'yes', reason='Use bash land.sh check')
@pytest.mark.parametrize('offline', [False, True])
def test_ros_fold_opens_calibrated_session_but_needs_start_and_route(rig, monkeypatch, offline):
    rclpy = pytest.importorskip('rclpy')
    from land_air_ground.control import Config
    from land_air_ground.node import GroundNode
    from std_srvs.srv import Trigger

    link, port = rig
    monkeypatch.setenv('LAND_FOLD_USB', '1')
    monkeypatch.setattr(usb.FoldDriveBridge, 'open', staticmethod(lambda: link))
    monkeypatch.setattr(usb.UsbBridge, 'open', staticmethod(lambda: pytest.fail('legacy port selected')))
    cfg = Config.load(Path(__file__).resolve().parents[1] / 'config/ground.yaml')
    rclpy.init(args=[])
    try:
        with pytest.raises(ValueError, match='calibration'):
            GroundNode(None, replace(cfg, calibrated=False), 'usb')
        node = GroundNode(None, replace(cfg, calibrated=True), 'usb')
        try:
            assert node.bridge is link and link.phase == 'idle'
            assert not node.start(None, Trigger.Response()).success
            node.tick()
            if offline:
                port.fault = 'offline'
            result = node.stop(None, Trigger.Response())
            assert result.success == (not offline)
            assert (link.phase == 'finished') == (not offline)
            if offline:
                assert '停止未确认' in result.message
            assert not any(row[-1] for row in port.commands)
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize('moving', [False, True])
@pytest.mark.parametrize('fault', ['takeover', 'permission', 'fault', 'session',
                                   'epoch', 'timeout', 'armed', 'heartbeat'])
def test_loss_is_sticky_even_after_a_subsequent_good_report(rig, moving, fault):
    link, port = rig
    link.authorize()
    if moving:
        link.reset()
        link.send(.1, .1, True)
        assert link.ready()
    if fault == 'takeover':
        port.flags |= 8
    elif fault == 'permission':
        port.flags &= ~4
    elif fault == 'fault':
        port.flags |= 32
    elif fault == 'session':
        port.session, port.seq = 0, 0
    elif fault == 'epoch':
        port.epoch += 1
    elif fault == 'timeout':
        port.wait(.16)
    elif fault == 'heartbeat':
        link.heartbeat_at = port.now - 3.
    elif fault == 'armed':
        receive(port, port.sender, port.sender.heartbeat_encode(2, 12, 128, 0, 3))
    port.reply()
    port.epoch, port.flags, port.session, port.seq = 7, 0x17, link.gate.session_id, link.gate.sequence
    port.reply()
    assert not link.ready() and link.error
    count = len(port.commands)
    link.reset()
    link.send(.1, .1, True)
    assert not link.ready() and len(port.commands) == count
