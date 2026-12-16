"""Read-only PX4 console and standard telemetry, with no real serial device."""
import struct

import pytest

from land_air_ground import rc_check
from test_usb import MemoryPort, peer, receive


class Board(MemoryPort):
    def __init__(self):
        super().__init__()
        self.sender = peer()
        self.now = 1.
        self.requests = []
        self.silent = self.armed = self.drop_rc = False

    def sleep(self, t):
        self.now += t

    def write(self, data):
        msg, = self.sender.parse_buffer(data)
        kind = msg.get_type()
        if kind == 'HEARTBEAT':
            receive(self, self.sender, self.sender.heartbeat_encode(2, 12, 128 if self.armed else 0, 0, 3))
            if not self.drop_rc:
                raw = [1500, 1500, 1000, 1500, 1500, 1000, 2000, 1500] + [65535]*10
                receive(self, self.sender, self.sender.rc_channels_encode(int(self.now*1000), 8, *raw, 95))
        elif kind == 'PARAM_REQUEST_READ':
            assert (msg.target_system, msg.target_component, msg.param_id) == (1, 1, 'SYS_AUTOSTART')
            value = struct.unpack('<f', struct.pack('<i', 4050))[0]
            receive(self, self.sender, self.sender.param_value_encode(b'SYS_AUTOSTART', value, 6, 1, 0))
        else:
            assert kind == 'SERIAL_CONTROL' and msg.device == 10 and not msg.baudrate
            assert data[1] == 81 and data[89:91] == bytes([1, 1])
            raw = bytes(msg.data[:msg.count])
            self.requests.append(raw)
            if not raw:
                assert msg.flags == 0
                return len(data)
            assert msg.flags == 6
            if self.silent:
                return len(data)
            outputs = {
                b'\n': b'NuttShell\nnsh> ',
                b'param show SYS_AUTOSTART\n': b'x + SYS_AUTOSTART [1,1] : 4050',
                b'param show RC_PORT_CONFIG\n': b'x + RC_PORT_CONFIG [2,2] : 300',
                b'param show RC_INPUT_PROTO\n': b'x + RC_INPUT_PROTO [3,3] : 2',
                b'param show COM_RC_IN_MODE\n': b'x + COM_RC_IN_MODE [4,4] : 3',
                b'rc_input status\n': b'INFO  [rc_input] RC state: found: SBUS',
                b'listener input_rc\n': b'rc_lost: False\nrc_failsafe: False\nchannel_count: 8',
                b'listener rc_channels\n': b'signal_lost: False\nchannels: [0, 0, -1, 0, 0, -1, 1, 0]',
                b'air_ground_vehicle status\n': b'',
                b'listener land_air_status\n': b'Topic land_air_status did not match any known topics',
            }
            payload = raw + outputs[raw] + b'\r\nnsh> '
            for i in range(0, len(payload), 13):
                part = payload[i:i+13]
                receive(self, self.sender, self.sender.serial_control_encode(10, 1, 0, 0,
                                                                          len(part), part.ljust(70, b'\0')))
        return len(data)


@pytest.fixture
def rig(monkeypatch):
    port = Board()
    clock = type('Clock', (), {'sleep': port.sleep})
    monkeypatch.setattr(rc_check, 'time', clock)
    link = rc_check.RadioCheck(port, clock=lambda: port.now)
    yield link, port
    link.close()


def test_original_ch11_and_dedicated_console(rig, capsys):
    link, port = rig
    link.run()
    link.close()
    assert port.closed
    assert port.requests == [b'', b'\n', *(s.encode()+b'\n' for s in rc_check.CHECKS), b'']
    out = capsys.readouterr().out
    for item in ('SYS_AUTOSTART=4050', 'CH6=1000 CH7=2000', '未知主题', 'found: SBUS',
                 'rc_lost: False', 'CH6=-1', 'CH7=1'):
        assert item in out


def test_usb1_read_only_rc(monkeypatch, capsys):
    port = Board()
    monkeypatch.setattr(rc_check, 'time', type('Clock', (), {'sleep': port.sleep}))
    link = rc_check.CH11RadioCheck(port, clock=lambda: port.now)
    link.run()
    link.close()
    assert port.closed
    assert port.requests.count(b'rc_input status\n') == 2
    assert all(line.strip().startswith((b'param show ',b'listener ',b'rc_input status',b'air_ground_vehicle status'))
               for line in port.requests if line.strip())
    out = capsys.readouterr().out
    assert 'land_air_status' not in out and 'RC_INPUT_PROTO [3,3] : 2' in out
    assert 'RC_PORT_CONFIG [2,2] : 300' in out and 'COM_RC_IN_MODE [4,4] : 3' in out


def test_console_timeout_still_shows_param(rig, capsys):
    link, port = rig
    port.silent = port.drop_rc = True
    link.run()
    link.close()
    out = capsys.readouterr().out
    assert 'RC_CHANNELS 未收到' in out and 'SYS_AUTOSTART=4050' in out
    assert port.requests == [b'', b'\n', b'']


def test_no_shell_when_armed(rig):
    link, port = rig
    port.armed = True
    with pytest.raises(RuntimeError, match='已解锁'):
        link.run()
    link.close()
    assert port.requests == []


def test_rejects_extra_commands(rig):
    link, port = rig
    with pytest.raises(ValueError):
        link._console_packet('version')
    assert not port.requests


def test_unpublished_and_fresh_topics():
    show = rc_check.summary
    assert '尚未发布' in show('listener land_air_status', 'never published')
    assert 'variant: 4' in show('listener land_air_status', 'owner: 0\nvariant: 4\nreason: 15')
    info = show('listener land_air_status', 'reason: 7\nfault_id: 3\nfault_reg: 33\nfault_value: 1')
    assert all(word in info for word in ('fault_id: 3', 'fault_reg: 33', 'fault_value: 1'))
    assert 'pos3: 1141' in show('listener land_air_status', 'owner: 0\npos3: 1141\nreason: 0')
    assert 'searching for signal' in show('rc_input status', 'RC state: searching for signal: DSM')
