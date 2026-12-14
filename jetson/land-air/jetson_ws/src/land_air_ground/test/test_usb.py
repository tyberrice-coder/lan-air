"""USB tests only use virtual peers, never open a real flight controller."""
import os
import io
import pty
import shutil
import struct
import subprocess
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from land_air_ground.usb_mavlink import (
    COMMAND, REPORT, MAGIC, REQUEST, RESPONSE, HOST_SYS, HOST_COMP,
    UsbBridge, find_port,
)


def test_unique_usb_selection():
    kakute = SimpleNamespace(device='/dev/ttyACM3', vid=0x3162, pid=0x0050)
    other = SimpleNamespace(device='/dev/ttyACM0', vid=123, pid=0x0050)
    assert find_port('', [kakute, other]) == kakute.device
    for devices in ([other], [kakute, kakute]):
        with pytest.raises(ValueError):
            find_port('', devices)
    with pytest.raises(ValueError):
        find_port('udp:localhost:9000', [])


class MemoryPort(io.BytesIO):
    def __init__(self):
        super().__init__()
        self.rx = bytearray()

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        data = bytes(self.rx[:n])
        del self.rx[:n]
        return data

    def pop(self, parser):
        data = self.getvalue()
        self.seek(0)
        self.truncate()
        return parser.parse_buffer(data) or []


def peer():
    mav = pytest.importorskip('pymavlink.dialects.v20.common')
    buf = io.BytesIO()
    return mav.MAVLink(buf, srcSystem=1, srcComponent=1)


def receive(port, sender, message):
    port.rx.extend(message.pack(sender))


def heartbeat(sender):
    return sender.heartbeat_encode(2, 12, 0, 0, 3)


def report(sender, payload, target=HOST_SYS, kind=REPORT):
    return sender.tunnel_encode(target, HOST_COMP, kind, len(payload), payload.ljust(128, bytes(1)))


def test_usb_wrong_system_and_corrupt_frame():
    sender = peer()
    port = MemoryPort()
    link = UsbBridge(port)
    sender.srcSystem = 3
    receive(port, sender, heartbeat(sender))
    link.send(.1, .1, True)
    assert [m.get_type() for m in port.pop(sender)] == ['HEARTBEAT']
    sender.srcSystem = 1
    receive(port, sender, heartbeat(sender))
    link.send(.1, .1, True)
    m, = port.pop(sender)
    assert m.payload_type == COMMAND and m.target_system == m.target_component == 1
    assert REQUEST.unpack_from(bytes(m.payload))[-3:] == (0, 0, 0)
    payload = RESPONSE.pack(MAGIC, 1000, 1000, 0, 0, 23)
    for bad in (report(sender, payload, target=43), report(sender, payload, kind=COMMAND),
                report(sender, payload[:20]), report(sender, b'____'+payload[4:])):
        receive(port, sender, bad)
    receive(port, sender, report(sender, payload))
    port.rx[-1] ^= 1
    link.poll()
    assert link.report is None and not link.ready()
    port.close()
    link.poll()
    assert link.error and not link.ready()


@pytest.mark.parametrize('operation', ['usb', 'usb-probe', 'diagnostic'])
def test_real_usb_cli_on_pseudoterminal(operation):
    sender = peer()
    pytest.importorskip('serial')
    root = Path(__file__).resolve().parents[4]
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    try:
        op = 'usb' if operation == 'usb' else 'usb-probe'
        child = subprocess.Popen(['bash', str(root/'land.sh'), op, os.ttyname(slave)],
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 env=dict(os.environ, LAND_SYSID='1'), text=True)
        try:
            deadline = time.monotonic()+6
            received = []
            ack_session = ack_seq = 0
            now_us = 1000000
            while time.monotonic() < deadline and child.poll() is None:
                try:
                    msgs = sender.parse_buffer(os.read(master, 4096)) or []
                except BlockingIOError:
                    time.sleep(.01)
                    continue
                for m in msgs:
                    received.append(m.get_type())
                    if m.get_type() == 'HEARTBEAT':
                        os.write(master, heartbeat(sender).pack(sender))
                    elif m.get_type() == 'TUNNEL':
                        assert m.payload_type == COMMAND
                        magic, session, epoch, challenge, seq, l, r, active = REQUEST.unpack_from(bytes(m.payload))
                        assert magic == MAGIC and (l, r, active) == (0, 0, 0)
                        flags = 23 if operation == 'usb-probe' else 51
                        payload = RESPONSE.pack(MAGIC, now_us, 7, ack_session, ack_seq, flags)
                        os.write(master, report(sender, payload).pack(sender))
                        if epoch == 7 and challenge == now_us - 50000:
                            ack_session, ack_seq = session, seq
                        now_us += 50000
            output = child.communicate(timeout=1)[0]
            assert 'PX4 HEARTBEAT OK' in output, output
            if operation == 'usb':
                assert child.returncode == 0 and set(received) == {'HEARTBEAT'}
            elif operation == 'diagnostic':
                assert child.returncode != 0 and 'USB STATUS OK' in output
                assert 'ZERO ACK OK' not in output
            else:
                assert child.returncode == 0 and 'USB ZERO ACK OK' in output, output
                assert set(received) == {'HEARTBEAT', 'TUNNEL'}
        finally:
            if child.poll() is None:
                child.kill()
                child.wait()
    finally:
        os.close(master)
        os.close(slave)


@pytest.mark.skipif(not shutil.which('g++'), reason='optional C++ protocol verification')
def test_usb_cross_language_ack_and_timeout(tmp_path):
    sender = peer()
    source = Path(__file__).resolve().parent / 'usb_peer/wire_sim.cpp'
    exe = tmp_path/'peer'
    subprocess.run(['g++', '-std=c++14', '-Wall', '-Werror', str(source), '-o', str(exe)], check=True)
    with subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as board:
        port = MemoryPort()
        now = [1.]
        link = UsbBridge(port, clock=lambda: now[0])
        receive(port, sender, heartbeat(sender))

        def step(drive):
            link.send(.12, -.06, drive)
            frames = [m for m in port.pop(sender) if m.get_type() == 'TUNNEL']
            m, = frames
            assert m.get_srcSystem() == HOST_SYS and m.get_srcComponent() == HOST_COMP
            packet = bytes(m.payload[:m.payload_length])
            assert len(packet) == 37
            board.stdin.write(struct.pack('<Q', int(now[0] * 1e6)) + packet)
            board.stdin.flush()
            payload = board.stdout.read(33)
            applied = struct.unpack('<hh', board.stdout.read(4))
            receive(port, sender, report(sender, payload))
            now[0] += .005
            link.poll()
            now[0] += .045
            return applied

        try:
            for i in range(6):
                assert step(False) == (0, 0)
            assert link.ready(), link.reason
            for i in range(10):
                assert step(True) == (120, -60)
                assert link.ready(), link.reason
            assert link.report.tracks_active
            now[0] += .16
            assert not link.ready()
            assert step(True) == (0, 0)
            for i in range(5):
                assert step(False) == (0, 0)
            assert not link.ready()
            link.reset()
            assert link.ready()
            assert step(True) == (120, -60)
            assert step(False) == (0, 0)
            link.close()
        finally:
            board.stdin.close()
            assert board.wait(timeout=2) == 0
