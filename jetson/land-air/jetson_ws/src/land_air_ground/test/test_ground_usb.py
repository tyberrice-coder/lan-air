"""In-memory MAVLink 2 peer. No ROS, real USB or hardware needed."""
import io
import struct
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from land_air_ground import bench, ground_usb as g


class Board:
    """Reply with the previous tick. Only the next query can carry an ACK."""
    def __init__(self):
        try:
            from pymavlink.dialects.v20 import common
        except ImportError as exc:
            raise unittest.SkipTest('pymavlink is required for wire tests') from exc
        self.sender = common.MAVLink(io.BytesIO(), srcSystem=1, srcComponent=1)
        self.now, self.closed, self.rx = 1., False, bytearray()
        self.commands = []
        self.mode, self.flags, self.reason = 0, 22, 0
        self.epoch, self.session, self.seq = 11, 0, 0
        self.left = self.right = self.fault = 0
        self.magic, self.kind = b'LGD4', 0xca82
        self.finish = self.pending = None
        self.failure = ''
        self.beats = 0

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        result = bytes(self.rx[:n])
        del self.rx[:n]
        return result

    def close(self):
        self.closed = True

    def sleep(self, t):
        self.now += t
        if self.pending and self.now >= self.pending[0]:
            _, cmd = self.pending
            self.pending = None
            self.execute(*cmd)
        if self.finish and self.now >= self.finish:
            self.finish = None
            self.flags |= 5 | (128 if self.mode == 1 else 0)
            self.reason = self.left = self.right = 0

    def execute(self, op, session, seq, left, right):
        if op in (1, 2, 3):
            self.epoch += 1
            self.mode = op - 1
            self.flags &= 23
            self.reason = 0
        self.session, self.seq = session, seq
        if op in (2, 4):
            self.reason = 12
            self.finish = self.now + .25
        if op == 5:
            self.flags |= 8
        if op == 6:
            self.flags = 91 if left or right else 31
            self.left, self.right = left, right
            if self.failure == 'seq':
                self.seq += 1
            if self.failure == 'epoch':
                self.epoch += 1
            if self.failure == 'fault':
                self.fault = 3
            if self.failure == 'lease':
                self.flags &= ~8
        if op in (1, 7):
            self.flags &= ~(8 | 64 | 4)
            self.finish = self.now + .04

    def write(self, data):
        m, = self.sender.parse_buffer(data)
        assert m.get_msgbuf()[0] == 0xfd
        assert (m.get_srcSystem(), m.get_srcComponent()) == (42, 191)
        if m.get_type() == 'HEARTBEAT':
            self.beats += 1
            if self.failure == 'first heartbeat' and self.beats == 1:
                return len(data)
            self.rx.extend(self.sender.heartbeat_encode(2, 12, 0, 0, 3).pack(self.sender))
            return len(data)
        assert m.get_type() == 'TUNNEL'
        assert (m.target_system, m.target_component, m.payload_type, m.payload_length) == (1,1,0xca81,37)
        magic, session, epoch, stamp, seq, left, right, op = struct.unpack_from('<4sQQQIhhB', bytes(m.payload))
        assert magic == b'LGD4'
        now = int(self.now*100)*10000
        if op:
            assert session and seq and stamp
            if op != 1:
                assert epoch == self.epoch and 0 <= now-stamp < 150000
            assert op == 6 or not (left or right)
            self.commands.append((op, session, seq, left, right))
            self.pending = (self.now + .009, self.commands[-1])
        else:
            assert not any((session, epoch, stamp, seq, left, right))
        if self.failure == 'lost' and self.commands and self.commands[-1][0] == 6:
            return len(data)
        payload = struct.pack('<4sQQQIBBBBhhhh', self.magic, now, self.epoch, self.session,
                              self.seq, self.mode, self.reason, self.flags, self.fault,
                              1141, 2959, self.left, self.right)
        reply = self.sender.tunnel_encode(42, 191, self.kind, len(payload), payload.ljust(128, b'\0'))
        self.rx.extend(reply.pack(self.sender))
        return len(data)


class GroundTest(unittest.TestCase):
    def setUp(self):
        self.board = Board()
        self.link = g.GroundLink(self.board, clock=lambda: self.board.now)
        self.cfg = SimpleNamespace(calibrated=True, max_track_mps=.12, left_counts_per_mps=4000.,
                                   right_counts_per_mps=5000.)
        for p in (patch.object(bench, 'sleep', self.board.sleep),
                  patch.object(sys.stdin, 'isatty', return_value=True),
                  patch('builtins.input', return_value='GROUND')):
            p.start()
            self.addCleanup(p.stop)
        self.addCleanup(self.link.close)

    def driver(self):
        self.board.mode, self.board.flags = 2, 23
        return g.GroundOutput(self.link, self.cfg)

    def test_manual_auto_fold_and_stop(self):
        self.board.reason = 10
        self.board.failure = 'first heartbeat'
        self.assertEqual(self.link.action('board').mode, 0)
        self.assertEqual(self.board.beats, 2)
        self.assertFalse(self.board.commands)
        with patch('builtins.input', side_effect=['MANUAL', 'AUTO', 'FOLD']):
            self.assertTrue(self.link.action('manual').flags & 128)
            self.assertTrue(self.link.action('halt').stopped())
            self.board.flags &= ~1
            self.assertEqual(self.link.action('auto').mode, 2)
            self.assertTrue(self.link.action('fold').flags & 1)
        self.assertEqual([x[0] for x in self.board.commands], [2,1,3,4])
        self.assertEqual(len({x[1] for x in self.board.commands}), 4)
        self.assertTrue(all(x[2] == 1 for x in self.board.commands))

    def test_arm_rejected_on_wrong_magic_or_port(self):
        self.board.magic = b'LAF2'
        with self.assertRaises(RuntimeError):
            self.link.status()
        self.board.magic, self.board.kind = b'LGD4', 0xca76
        with self.assertRaises(RuntimeError):
            self.link.status()
        self.assertFalse(self.board.commands)

    def test_no_tty_and_cancel(self):
        with patch.object(sys.stdin, 'isatty', return_value=False):
            with self.assertRaises(RuntimeError):
                self.link.action('auto')
            with self.assertRaises(RuntimeError):
                self.driver()
        with patch('builtins.input', return_value='YES'):
            with self.assertRaises(RuntimeError):
                self.driver()
        self.assertFalse(self.board.commands)

    def test_refuse_wrong_mode_posture_or_active_lease(self):
        for mode, flags in ((0,23), (2,22), (2,31), (2,7), (2,55), (2,19)):
            self.board.mode, self.board.flags = mode, flags
            with self.assertRaises(RuntimeError):
                g.GroundOutput(self.link, self.cfg)
        self.assertFalse(self.board.commands)

    def test_calibration_bounds(self):
        for gain in (-1., float('nan'), 10000.):
            self.cfg.left_counts_per_mps = gain
            with self.assertRaises(ValueError):
                self.driver()
        self.assertFalse(self.board.commands)

    def test_goal_wait_and_two_routes(self):
        driver = self.driver()
        driver.release()
        for _ in range(200):
            self.board.sleep(.05)
            driver.poll()
        self.assertFalse(self.board.commands)
        for _ in range(2):
            driver.acquire()
            for speeds in ((.1, .08), (-.12, -.1), (0., 0.)):
                self.board.sleep(.05)
                driver.send(*speeds)
            driver.release()
            driver.release()
            self.assertTrue(self.link.report.stopped() and not self.link.report.flags & 8)
        driver.close()
        writes = self.board.commands
        self.assertEqual(len(writes), 10)
        self.assertNotEqual(writes[0][1], writes[5][1])
        for i in (0, 5):
            session = writes[i][1]
            self.assertEqual(writes[i:i+5], [(5,session,1,0,0), (6,session,2,400,-400),
                                             (6,session,3,-480,500), (6,session,4,0,0),
                                             (7,session,5,0,0)])

    def test_failures_halt_and_do_not_resume(self):
        for fault in ('seq', 'epoch', 'fault', 'lease', 'timeout', 'speed', 'nan', 'lost'):
            with self.subTest(fault=fault):
                self.board.failure, self.board.fault = fault, 0
                driver = self.driver()
                driver.acquire()
                self.board.sleep(.16 if fault == 'timeout' else .05)
                with self.assertRaises((RuntimeError, ValueError)):
                    driver.send({'speed': .13, 'nan': float('nan')}.get(fault, .10), .10)
                self.assertTrue(driver.failed and not driver.owned)
                self.assertEqual(self.board.commands[-1][0], 1)
                self.assertEqual(self.board.mode, 0)
                with self.assertRaises(RuntimeError):
                    driver.acquire()
                driver.release()


if __name__ == '__main__':
    unittest.main()
