"""Offline only. All requests go to a fake clock and an in-memory link."""
import contextlib
import io
import sys
import unittest
from unittest.mock import patch

from land_air_ground import bench, ground_usb as g, jog4 as j


class Fake(j.JogLink):
    def __init__(self, bad=''):
        self.now = self.received_at = self.heartbeat_at = 1.
        self.closed = self.armed = False
        self.error = ''
        self.version2 = True
        self.bad, self.calls, self.samples = bad, [], 0
        self.report = j.JogStatus(1000000, 11, 0, 0, g.JETSON, 0, 21, 0, 1141, 2959, 0, 0)

    def clock(self):
        return self.now

    def step(self, dt):
        self.now += dt

    def poll(self):
        pass

    def status(self):
        return self.sample(self.now + .04)

    def sample(self, deadline):
        self.step(.01)
        self.received_at = self.now
        self.samples += 1
        self.report = self.report._replace(stamp=round(self.now * 1e6))
        if self.samples == 2 and self.bad == 'epoch':
            self.report = self.report._replace(epoch=30)
        if self.report.flags & g.MOVING and self.bad == 'lost':
            raise RuntimeError('no reply')
        if self.report.flags & g.MOVING and self.bad == 'lag':
            self.step(.18)
        return self.report

    def exchange(self, s, op, session, seq, left=0, right=0):
        self.calls.append((op, self.now, left, right))
        self.step(.008)
        self.received_at = self.now
        updates = dict(session=session, seq=seq, stamp=round(self.now * 1e6), speed1=left, speed2=right)
        if op == g.DRIVE:
            if self.bad == 'interrupt':
                raise KeyboardInterrupt()
            updates['flags'] = 89
            if self.bad in ('reversed', 'missing', 'overspeed', 'no_sample', 'other_track'):
                updates['speed2'] = {'reversed': -right, 'missing': 0, 'overspeed': -800,
                                     'no_sample': -32768, 'other_track': 20}[self.bad]
            if self.bad == 'seq':
                updates['seq'] += 1
            if self.bad == 'fault':
                updates['fault_id'] = 1
        elif op == g.CLAIM:
            updates['flags'] = 29
        elif op == g.RELEASE:
            updates['flags'] = 21
            if self.bad == 'jam':
                updates['speed1'] = 10
        elif op == g.HALT:
            updates.update(flags=21, mode=g.STOP, epoch=35)
        else:
            raise AssertionError('unexpected op')
        self.report = self.report._replace(**updates)
        return self.report


class TestJog(unittest.TestCase):
    def call(self, link, cmd='forward', response='JOG', tty=True):
        with patch.object(sys.stdin, 'isatty', return_value=tty), patch('builtins.input', return_value=response), \
                patch.object(bench, 'sleep', link.step), contextlib.redirect_stdout(io.StringIO()):
            return j.jog(link, cmd)

    def test_wire_is_not_ground4(self):
        self.assertEqual((j.JogLink.wire_command,j.JogLink.wire_report,j.JogLink.wire_magic),
                         (0xca83,0xca84,b'LGJ4'))
        self.assertEqual(g.GroundLink.wire_magic, b'LGD4')

    def test_each_pulse(self):
        for cmd, pair in {'left-track': (200, 0), 'right-track': (0, -200),
                          'forward': (200, -200), 'back': (-200, 200),
                          'left': (-200, -200), 'right': (200, 200)}.items():
            with self.subTest(cmd=cmd):
                link = Fake()
                result = self.call(link, cmd)
                self.assertEqual(link.calls[0][0], g.CLAIM)
                self.assertTrue(all(c[0] == g.DRIVE and c[2:] == pair for c in link.calls[1:-1]))
                self.assertEqual(link.calls[-1][0], g.RELEASE)
                self.assertTrue(.28 <= link.calls[-1][1] - link.calls[1][1] <= .34)
                self.assertTrue(result.stopped() and result.mode == g.JETSON and not result.flags & g.LEASE)

    def test_refusals_before_claim(self):
        for changes in (dict(reason=7),dict(mode=g.MANUAL),dict(flags=20),dict(speed2=-1),
                        dict(pos3=2050),dict(pos4=2050),dict(flags=29),dict(flags=5),dict(flags=53)):
            link = Fake()
            link.report = link.report._replace(**changes)
            with self.assertRaises(RuntimeError):
                self.call(link)
            self.assertFalse(link.calls)
        for link, args in [(Fake('epoch'),{}),(Fake(),dict(response='yes')),(Fake(),dict(tty=False))]:
            with self.assertRaises(RuntimeError):
                self.call(link, **args)
            self.assertFalse(link.calls)

    def test_stop_and_no_retry(self):
        for bad in ('interrupt','lost','lag','jam','seq','fault','overspeed','missing',
                    'reversed','other_track','no_sample'):
            with self.subTest(bad=bad):
                link = Fake(bad)
                with self.assertRaises(KeyboardInterrupt if bad == 'interrupt' else RuntimeError):
                    self.call(link, 'left-track' if bad == 'other_track' else 'forward')
                ops = [c[0] for c in link.calls]
                self.assertEqual(ops[-1], g.HALT)
                self.assertEqual(ops.count(g.CLAIM), 1)
                self.assertEqual(link.report.mode, g.STOP)
                if bad not in ('missing','jam'):
                    self.assertEqual(ops.count(g.DRIVE), 1)


if __name__ == '__main__':
    print('JOG4 本机模拟检查，不连接飞控或舵机。', flush=True)
    unittest.main()
