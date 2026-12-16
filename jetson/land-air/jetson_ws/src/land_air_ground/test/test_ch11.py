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
        self.resets = 0
        self.pending_beat = None
        self.owner = self.phase = self.kind = self.acks = 0
        self.manual = int(fault == 'manual')
        self.frames = self.amount = 0
        self.rc = 0 if fault == 'no-rc' else 1
        if fault == 'busy':
            self.phase, self.owner = 3, 42

    def step(self, dt):
        self.now += dt
        if self.pending_beat and self.now >= self.pending_beat[0]:
            self.rx.extend(self.pending_beat[1])
            self.pending_beat = None

    def reset_input_buffer(self):
        self.resets += 1
        self.rx.clear()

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
            armed = self.fault == 'armed' or (self.resets and self.fault == 'arm-after')
            frame = self.mav.heartbeat_encode(2, 12, 128 if armed else 0, 0, 3).pack(
                self.mav, force_mavlink1=bool(self.resets and self.fault == 'v1-after'))
            if self.resets and self.fault == 'heartbeat-lost':
                return len(data)
            if self.resets and self.fault == 'delayed':
                self.pending_beat = (self.now + .8, frame)
            else:
                self.rx.extend(frame)
            return len(data)
        assert msg.get_type() == 'TUNNEL'
        magic, ticket, stamp, op = struct.unpack_from('<4sQQB', bytes(msg.payload))
        extended = self.fault.startswith('usb3') and 4 <= op <= 9
        assert (msg.target_system, msg.target_component, msg.payload_type) == (1, 1, 0xca91)
        assert msg.payload_length == (23 if extended else 21)
        if extended:
            self.amount, = struct.unpack_from('<H', bytes(msg.payload), 21)
        assert magic == b'CJ11' and ticket and stamp == (0 if op <= 1 else self.stamp)
        self.ops.append(op)
        pending = 0
        if self.fault != 'stale-rc':
            self.frames += 1
        if op == 1:
            self.phase = 6
            self.manual = 1
        elif op == 11:
            self.manual = self.phase = 0
        elif op == 12:
            pending = 3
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
            if self.now - self.started >= 1.0:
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
        if self.fault != 'legacy':
            result += struct.pack('<BBHB', self.manual, 1, self.frames, pending)
            if self.fault.startswith('usb3'):
                observed = 50 if self.fault == 'usb3-moving' else 0
                result += struct.pack('<BBhhhhh', 1, 1, 0, observed, -32768, 345, 456) * 2
                result += struct.pack('<hhH', 0, 0, self.amount)
            else:
                result += struct.pack('<BBhhh', 1, 1, 0, 0, -32768) * 2
        reply = self.mav.tunnel_encode(42, 191, 0xca84 if self.fault == 'old' else 0xca92,
                                       len(result), result.ljust(128, b'\0'))
        self.rx.extend(reply.pack(self.mav))
        return len(data)


@unittest.skipIf(common is None, 'pymavlink required for in-memory wire checks')
class TestCH11(unittest.TestCase):
    def call(self, peer, name, answer='JOG', tty=True, speed=None):
        client = c.Client(peer, clock=lambda: peer.now)
        with patch.object(c, 'sleep', peer.step), patch.object(sys.stdin, 'isatty', return_value=tty), \
                patch('builtins.input', side_effect=answer if callable(answer) else None,
                      return_value=answer), contextlib.redirect_stdout(io.StringIO()):
            try:
                return client.action(name, speed)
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
        self.assertEqual(peer.ops, [1,0])

    def test_rc_handover_and_lock(self):
        peer = Peer('stale-rc')
        with self.assertRaisesRegex(RuntimeError, '尚未确认原版'):
            self.call(peer, 'stop')
        self.assertEqual(peer.manual, 1)
        peer = Peer('manual')
        with self.assertRaisesRegex(RuntimeError, '禁止 Jetson'):
            self.call(peer, 'forward')
        self.assertEqual(peer.ops, [0])
        peer = Peer('manual')
        self.assertEqual(self.call(peer, 'enable').manual, 0)
        self.assertEqual(peer.ops, [0, 11])

    def test_tracks_is_read_only_and_usb1_is_not_a_one_second_controller(self):
        peer = Peer('manual')
        state = self.call(peer, 'tracks')
        self.assertEqual(state.wheels[0].speed, 0)
        self.assertEqual(peer.ops, [0,12,0])
        self.assertEqual(self.call(Peer('legacy'), 'board').manual, -1)
        peer = Peer('legacy')
        with self.assertRaisesRegex(RuntimeError, 'USB2'):
            self.call(peer, 'forward')
        self.assertEqual(peer.ops, [0])

    def test_usb3_jog_speed_and_inspection(self):
        for amount in (1, 200, 1000, 2500):
            peer = Peer('usb3')
            result = self.call(peer, 'forward', speed=amount)
            self.assertEqual(peer.ops[:7 if amount > 200 else 5],
                             [0, 0] + ([12, 0] if amount > 200 else []) + [2, 0, 6])
            self.assertEqual(peer.amount, amount)
            self.assertEqual(result.amount, amount)
            self.assertEqual(result.wheels[1].last, 456)
        self.assertEqual(self.call(Peer('usb3'), 'forward').amount, 200)
        peer = Peer('usb3-moving')
        with self.assertRaisesRegex(RuntimeError, '静止'):
            self.call(peer, 'forward', speed=1000)
        self.assertEqual(peer.ops, [0, 0, 12, 0])

    def test_usb3_only_and_validation(self):
        for name, amount in (('fold', 1000), ('forward', 0), ('forward', 2501), ('forward', True)):
            peer = Peer('usb3')
            with self.assertRaises(ValueError):
                self.call(peer, name, speed=amount)
            self.assertEqual(peer.ops, [])
        for name, amount in (('meter', None), ('forward', 1000)):
            peer = Peer()
            with self.assertRaisesRegex(RuntimeError, 'USB3'):
                self.call(peer, name, speed=amount)
            self.assertEqual(peer.ops, [0])
        peer = Peer('usb3')
        with self.assertRaisesRegex(RuntimeError, 'stop'):
            self.call(peer, 'meter')
        self.assertEqual(peer.ops, [0])
        peer = Peer('usb3')
        peer.manual = 1
        self.call(peer, 'meter')
        self.assertEqual(set(peer.ops), {0})
        self.assertGreaterEqual(peer.now, 16.)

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

    def test_waiting_for_user_does_not_consume_heartbeat_window(self):
        for name, word in (('probe', 'CHECK'), ('forward', 'JOG'), ('fold', 'FOLD')):
            peer = Peer('delayed')
            def answer(prompt):
                peer.step(5.)
                return word
            result = self.call(peer, name, answer)
            self.assertGreaterEqual(peer.now, 6.8)
            self.assertEqual(peer.resets, 1)
            if name == 'probe':
                self.assertEqual(peer.ops, [c.QUERY, c.QUERY])
            else:
                self.assertEqual(peer.ops.count(c.ACTIONS[name]), 1)
                self.assertEqual(result.phase, c.DONE)

    def test_no_post_prompt_claim_on_stale_or_unsafe_heartbeat(self):
        for fault, error in (('heartbeat-lost', '未收到新的'), ('arm-after', '未确认锁定'),
                             ('v1-after', '协议'), ('changed-radio', '控制状态改变')):
            peer = Peer(fault)
            def answer(prompt):
                peer.step(6.)
                # A stale unlocked/locked report from the input pause is not proof of current state.
                peer.rx.extend(peer.mav.heartbeat_encode(2, 12, 0, 0, 3).pack(peer.mav))
                if fault == 'changed-radio':
                    peer.rc = 0
                return 'JOG'
            with self.subTest(fault=fault), self.assertRaisesRegex(RuntimeError, error):
                self.call(peer, 'left-track', answer)
            self.assertEqual(set(peer.ops), {c.QUERY})

    def test_diagnostic_never_claims_control(self):
        for fault in ('', 'busy', 'offline', 'no-rc'):
            peer = Peer(fault)
            self.call(peer, 'probe', 'CHECK')
            self.assertEqual(peer.ops, [c.QUERY, c.QUERY])
        peer = Peer()
        with self.assertRaises(RuntimeError):
            self.call(peer, 'probe', 'JOG')
        self.assertEqual(peer.ops, [c.QUERY])


if __name__ == '__main__':
    print('CH11-USB3 离线模拟检查，不打开串口。', flush=True)
    unittest.main()
