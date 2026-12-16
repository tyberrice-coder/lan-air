"""Offline MAVLink 2 peer. This module does not touch a serial port."""
import contextlib
import io
import struct
import sys
import unittest
from unittest.mock import patch

from land_air_ground import ch11 as c
try:
    from pymavlink.dialects.v20 import common
except ImportError:
    common = None


class Peer:
    def __init__(self, fault=''):
        self.mav = common.MAVLink(io.BytesIO(), srcSystem=1, srcComponent=1)
        self.fault = fault
        self.now, self.stamp = 1., 0
        self.closed = False
        self.rx, self.ops = bytearray(), []
        self.owner = self.phase = self.kind = self.acks = 0
        self.rc = 0 if fault == 'no-rc' else 1
        if fault == 'busy':
            self.phase, self.owner = 3, 42

    def step(self, dt):
        self.now += dt

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, count):
        data = bytes(self.rx[:count])
        del self.rx[:count]
        return data

    def close(self):
        self.closed = True

    def write(self, data):
        msg, = self.mav.parse_buffer(data)
        assert (msg.get_srcSystem(), msg.get_srcComponent()) == (42, 191)
        if msg.get_type() == 'HEARTBEAT':
            self.rx.extend(self.mav.heartbeat_encode(2, 12, 128 if self.fault == 'armed' else 0, 0, 3).pack(self.mav))
            return len(data)
        assert msg.get_type() == 'TUNNEL'
        assert (msg.target_system, msg.target_component, msg.payload_type, msg.payload_length) == (1, 1, 0xca91, 21)
        magic, ticket, stamp, op = struct.unpack_from('<4sQQB', bytes(msg.payload))
        assert magic == b'CJ11' and ticket and stamp == (0 if op <= 1 else self.stamp)
        self.ops.append(op)
        if op == 1:
            self.phase = 6
        elif op == 2:
            assert self.phase == 0
            self.owner, self.phase = ticket, 1
        elif 3 <= op <= 9:
            assert self.phase == 2 and ticket == self.owner
            self.kind, self.phase = op, 3
            self.started = self.now
            if self.fault == 'interrupt':
                raise KeyboardInterrupt
            if self.fault == 'drop':
                return len(data)
            if self.fault == 'lag':
                self.step(.16)
            if self.fault == 'rc-lost':
                self.rc = 2
            if self.fault == 'owner':
                self.owner ^= 1
            if self.fault == 'kind':
                self.kind = 1
        elif op == 10:
            assert self.phase == 3 and ticket == self.owner
            if self.now - self.started >= .28:
                self.phase = 4
        else:
            assert op == 0
            if self.phase == 1:
                self.phase = 2
            elif self.phase == 4:
                self.phase, self.acks = 5, (0 if self.fault == 'no-acks' else 63)
        if not (self.fault == 'replay' and op == 2):
            self.stamp += 1000
        reason = 8 if self.phase == 6 else int(self.fault == 'offline')
        result = struct.pack('<4sQQQBBBBB', b'LGJ4' if self.fault == 'magic' else magic,
                             ticket ^ int(self.fault == 'ticket'), self.stamp, self.owner,
                             self.phase, reason, self.rc, self.kind, self.acks)
        reply = self.mav.tunnel_encode(42, 191, 0xca84 if self.fault == 'old' else 0xca92,
                                       len(result), result.ljust(128, b'\0'))
        self.rx.extend(reply.pack(self.mav))
        return len(data)


@unittest.skipIf(common is None, 'pymavlink required for in-memory wire checks')
class TestCH11(unittest.TestCase):
    def call(self, peer, name, answer='JOG', tty=True):
        client = c.Client(peer, clock=lambda: peer.now)
        with patch.object(c, 'sleep', peer.step), patch.object(sys.stdin, 'isatty', return_value=tty), \
                patch('builtins.input', return_value=answer), contextlib.redirect_stdout(io.StringIO()):
            try:
                return client.action(name)
            finally:
                client.close()

    def test_board_and_stop(self):
        for fault in ('', 'armed', 'busy'):
            peer = Peer(fault)
            self.call(peer, 'board')
            self.assertEqual(peer.ops, [0])
            self.assertTrue(peer.closed)
        peer = Peer('busy')
        self.call(peer, 'stop')
        self.assertEqual(peer.ops, [1])

    def test_one_action(self):
        actions = ('fold', 'left-track', 'right-track', 'forward', 'back', 'left', 'right')
        for op, name in enumerate(actions, 3):
            for fault in ('', 'no-rc', 'no-acks'):
                with self.subTest(name=name, fault=fault):
                    peer = Peer(fault)
                    result = self.call(peer, name, 'FOLD' if op == 3 else 'JOG')
                    self.assertEqual(peer.ops[:5], [0, 0, 2, 0, op])
                    self.assertEqual(set(peer.ops[5:-1]), {10})
                    self.assertEqual(peer.ops[-1], 0)
                    self.assertEqual(result.phase, 5)
                    self.assertEqual(result.acks, 0 if fault == 'no-acks' else 63)

    def test_refuse_before_claim(self):
        for fault in ('armed', 'busy', 'old', 'magic', 'ticket', 'offline'):
            peer = Peer(fault)
            with self.subTest(fault=fault), self.assertRaises(RuntimeError):
                self.call(peer, 'forward')
            self.assertTrue(set(peer.ops) <= {0})
        for name, tty in [('fold', True), ('forward', False)]:
            peer = Peer()
            with self.assertRaises(RuntimeError):
                self.call(peer, name, tty=tty)
            self.assertEqual(peer.ops, [0])

    def test_abort_without_replay(self):
        for fault in ('interrupt', 'drop', 'lag', 'rc-lost', 'replay', 'owner', 'kind'):
            peer = Peer(fault)
            error = KeyboardInterrupt if fault == 'interrupt' else RuntimeError
            with self.subTest(fault=fault), self.assertRaises(error):
                self.call(peer, 'forward')
            self.assertEqual(peer.ops[-1], 1)
            self.assertEqual(peer.ops.count(6), 0 if fault == 'replay' else 1)


if __name__ == '__main__':
    print('CH11-USB1 离线模拟检查，不打开串口。', flush=True)
    unittest.main()
