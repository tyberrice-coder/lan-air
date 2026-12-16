"""Offline fixtures for the fixed, tape and timed calibration methods. No serial device."""
import contextlib
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from zipfile import ZipFile

from land_air_ground import fixed_speed as fixed, speed_cal as c


def series(values):
    return [(1_000_000 + 50_000*i, (65530+i*3) % 65536, value, -value)
            for i, value in enumerate([0, *values, 0])]


def tape(values, cm=20, target=1000):
    return c.metrics(cm=cm, **c.summarize_trace(series(values), target))


class TestSpeed(unittest.TestCase):
    def test_wrap_time_and_units(self):
        r = tape([1000]*40)
        self.assertAlmostEqual(r['duration_s'], 2.0)
        self.assertAlmostEqual(r['effective_s'], 2.0)
        self.assertAlmostEqual(r['speed_mps'], .1)
        self.assertAlmostEqual(r['counts_per_mps'], 10000)
        r = tape([-1000]*40, target=-1000)
        self.assertAlmostEqual(r['speed_mps'], -.1)
        self.assertAlmostEqual(r['counts_per_mps'], 10000)

    def test_transition_weighted_by_command(self):
        r = tape([500]*2+[950]*40+[500]*2)
        self.assertAlmostEqual(r['duration_s'], 2.2)
        self.assertAlmostEqual(r['effective_s'], 2.)
        self.assertEqual(r['median_raw'], 950)
        self.assertAlmostEqual(r['speed_mps'], .1)

    def test_split_turn_reverse_and_ramp_rejected(self):
        for values in ([0]*40, [1000]*10, [700]*40, [-1000]*40,
                       [1000]*40+[0]+[1000]*40, [1000]*30+[800]+[1000]*30,
                       [1500]+[1000]*40, [500]*15+[1000]*40):
            with self.assertRaises(ValueError):
                tape(values)
        rows = series([1000]*40)
        t, frame, left, right = rows[5]
        for wrong in [(t,frame,left,right+1), (t,frame,left,left), (t,frame,-32768,-32768),
                      (t,rows[4][1],left,right), (t+500000,frame,left,right),
                      (rows[4][0],frame,left,right)]:
            with self.assertRaises(ValueError):
                c.summarize_trace(rows[:5]+[wrong]+rows[6:], 1000)
        with self.assertRaises(ValueError):
            c.summarize_trace(rows[:-1], 1000)

    def test_bad_units(self):
        for value in (0,-1,float('nan'),float('inf'),999999):
            with self.assertRaises(ValueError):
                c.timed(1000,value,2)
            with self.assertRaises(ValueError):
                c.timed(1000,20,value)
        for value in (0, -1001, 1001):
            with self.assertRaises(ValueError):
                c.target_value(value)

    def test_report_groups_do_not_mix_methods_or_directions(self):
        samples = [tape([1000]*40,x) for x in (19,20,21)]
        samples.extend([c.timed(-1000,20,2),c.timed(1000,20,2),c.timed(800,20,2)])
        rows = list(c.groups(samples))
        self.assertEqual(len(rows),4)
        group = next(r for r in rows if r[0] == 'tape')
        self.assertEqual(group[2],3)
        self.assertAlmostEqual(group[4],.1)
        self.assertAlmostEqual(group[7],10.)
        self.assertEqual(group[-1],'整段估算')
        self.assertIn('离散', next(c.groups(samples[:3] + [tape([1000]*40,40)]))[-1])

    def test_variable_duration_fit_and_rejections(self):
        data = [tape([1000]*n, n/2+3) for n in (40, 60, 80)]
        speed, offset, residual, _ = c.fit_tape(data)
        self.assertAlmostEqual(speed, .10)
        self.assertAlmostEqual(offset, 3)
        self.assertAlmostEqual(residual, 0)
        for bad in (data[:2], [data[0]]*3,
                    [data[0],tape([1000]*60,55),data[2]],
                    [data[0],tape([1000]*60,13),tape([1000]*80,3)]):
            self.assertEqual(c.fit_tape(bad)[0], '')
        reverse = [tape([-1000]*n, n/2+3, -1000) for n in (40,60,80)]
        self.assertAlmostEqual(c.fit_tape(reverse)[0], -.10)

    def test_never_claims(self):
        ob = object.__new__(c.Observer)
        for op in range(1,12):
            with self.assertRaisesRegex(RuntimeError,'禁止'):
                ob._exchange(op)

    def test_rc_gate(self):
        s = c.ch11.State(1, 1, 0, 0, 0, 1, 0, 0, 1, 1, 1, 0, (), 0, 0, 0)
        c.check_state(s, True)
        for keys in (dict(manual=0), dict(amount=-1), dict(route=2), dict(phase=2),
                     dict(rc=2), dict(rc_left=-32768), dict(reason=4), dict(owner=2)):
            with self.assertRaises(RuntimeError):
                c.check_state(s._replace(**keys))
        c.check_state(s._replace(reason=5, rc_left=1000,rc_right=-1000))
        with self.assertRaises(RuntimeError):
            c.check_state(s._replace(reason=5), True)

    def test_offline_cli_and_archive(self):
        with TemporaryDirectory() as tmp, patch.object(c.Path, 'home', return_value=Path(tmp)), \
                patch('builtins.input', side_effect=['n','y']), contextlib.redirect_stdout(io.StringIO()):
            c.main(['timed', '1000', '50', '5'])
            folder = Path(tmp)/'land-air-speed'/'floor1'
            self.assertEqual(list(folder.glob('trial-*.json')), [])
            c.main(['timed', '1000', '50', '5'])
            (folder/'trace-rejected.csv').write_text('not accepted',encoding='utf-8')
            c.main(['pack'])
            with ZipFile(folder.parent/'floor1-review.zip') as z:
                self.assertEqual(len(z.namelist()), 3)
                self.assertIn('summary.csv', z.namelist())
                self.assertNotIn('trace-rejected.csv',z.namelist())
            self.assertEqual(len(c.report(folder)),1)


class TestFixed(unittest.TestCase):
    @staticmethod
    def result():
        wheel = c.ch11.Wheel
        return c.ch11.State(23, 12345, 23, c.ch11.DONE, 0, 1, c.ch11.FIXED, 15,
                            manual=1, wheels=(wheel(1, 1, 1000, 990, 1010),
                                              wheel(1, 1, -1000, -980, -1050)),
                            amount=1000, run_ms=3000)

    def test_requires_duration_and_feedback(self):
        state = self.result()
        fixed.verify(state)
        left, right = state.wheels
        for diff in (dict(phase=c.ch11.ABORTED), dict(kind=6), dict(acks=7),
                     dict(manual=0), dict(rc=2), dict(amount=999), dict(run_ms=2999),
                     dict(run_ms=3121), dict(run_ms=65535), dict(wheels=()),
                     dict(wheels=(left, right._replace(peak=-32768))),
                     dict(wheels=(left._replace(peak=0), right)),
                     dict(wheels=(left, right._replace(peak=123))),
                     dict(wheels=(left, right._replace(goal=1000)))):
            with self.subTest(diff=diff), self.assertRaises(RuntimeError):
                fixed.verify(state._replace(**diff))

    def test_skip_and_save(self):
        with TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            folder = Path(tmp)/'floor1'
            folder.mkdir()
            for answer in ([''], ['25', 'n']):
                with patch('builtins.input', side_effect=answer):
                    fixed.record(folder, 'skip', self.result())
            self.assertFalse(list(folder.iterdir()))
            with patch('builtins.input', side_effect=['nan', '0', '60', 'y']):
                fixed.record(folder, 'one', self.result())
            trials = c.report(folder)
            self.assertEqual(len(trials), 1)
            row = trials[0]
            self.assertAlmostEqual(row['speed_mps'], .2)
            self.assertEqual(row['method'], 'fixed3')
            self.assertEqual(row['run_ms'], 3000)
            self.assertEqual(len(list(c.groups([row, c.timed(1000, 60, 3), tape([1000]*40)]))), 3)
            c.pack(folder, trials)
            with ZipFile(folder.parent/'floor1-review.zip') as z:
                self.assertIn('trial-one.json', z.namelist())

    def test_explicit_value_before_open(self):
        with patch.object(c.ch11.Client, 'open') as opened, contextlib.redirect_stderr(io.StringIO()):
            for args in ([], ['1001'], ['1000', '1000'], ['1000', '--session', '../bad']):
                with self.assertRaises(SystemExit):
                    fixed.main(args)
            opened.assert_not_called()


if __name__ == '__main__':
    unittest.main()
