"""USB5 measurement tests use temporary files, no serial port or physical hardware."""
import contextlib
import io
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from zipfile import ZipFile

from land_air_ground import calibrate_cli as cli
from land_air_ground import calibration as c
from land_air_ground import ch11, fixed_speed


def trial(i=1, kind='forward', speed=1000, **fields):
    r = dict(schema=c.SCHEMA, id=f'20261216-235959-{i:06d}', kind=kind, speed=speed,
             run_ms=3000, peak_raw=[1000, -1000], cue_window_ms=42.)
    if kind == 'forward':
        r.update(x_cm=12.4, y_cm=0., yaw_deg=0., stop_cm=None)
    else:
        r.update(angle_deg=90.)
    return dict(r, **fields)


class TestCalibration(unittest.TestCase):
    def test_kinematics(self):
        d = c.rates(trial())
        self.assertAlmostEqual(d['v_mps'], .124/3)
        self.assertAlmostEqual(c.rates(trial(run_ms=3008))['v_mps'], .124/3.008)
        self.assertAlmostEqual(c.rates(trial(kind='left'))['omega_rad_s'], math.pi/6)
        self.assertAlmostEqual(c.rates(trial(kind='right'))['omega_rad_s'], -math.pi/6)

    def test_bias_and_model_are_separate(self):
        r = trial(x_cm=20., y_cm=1., yaw_deg=4.)
        d = c.rates(r, 30)
        self.assertEqual(d['lateral_cm_per_m'], 5.)
        self.assertEqual(d['yaw_deg_per_m'], 20.)
        self.assertAlmostEqual(d['correction_rad_s'], -math.radians(4)/3)
        self.assertGreater(d['model_k_left'], d['model_k_right'])
        self.assertNotIn('model_k_left', c.rates(r))
        self.assertNotIn('model_k_left', c.rates(dict(r, y_cm=12.), 30))
        self.assertAlmostEqual(c.rates(trial(), 30)['model_k_right'], 3000/.124)

    def test_markers_do_not_measure_center_drift(self):
        self.assertAlmostEqual(c.heading('10,10', 'forward'), 45)
        self.assertAlmostEqual(c.heading('10，-10', 'forward'), -45)
        self.assertEqual(c.heading('0,-25', 'right'), 90)
        self.assertEqual(c.heading('0,25', 'left'), 90)
        self.assertEqual(c.heading('410', 'right'), 410)
        for raw, kind in [('0,0', 'left'), ('0,1', 'right'), ('-1,0', 'right'),
                          ('-1', 'left'), ('nan', 'forward'), ('90', 'forward')]:
            with self.assertRaises(ValueError):
                c.heading(raw, kind)

    def test_reject_bad_data(self):
        for kw in [dict(stop_cm=99.), dict(stop_cm=-1.), dict(x_cm=float('nan')),
                   dict(y_cm=float('inf')), dict(speed=1750), dict(run_ms=2999),
                   dict(run_ms=65535), dict(kind='right', angle_deg=0), dict(id='../other')]:
            with self.assertRaises(ValueError):
                c.validate(trial(**kw))

    def test_groups_and_spread(self):
        trials = [trial(i, x_cm=x, stop_cm=v) for i, (x, v) in
                  enumerate([(12, .5), (12.4, 1.), (13.5, None)])]
        r = c.summarize(trials)[0]
        self.assertTrue(r['repeat_ok'])
        self.assertEqual(r['stop_n'], 2)
        self.assertEqual(r['stop_max_cm'], 1.)
        self.assertAlmostEqual(r['v_mps'], .124/3)
        rows = c.summarize(trials + [trial(6, x_cm=28), trial(7, speed=1500, x_cm=8)])
        self.assertFalse(rows[0]['repeat_ok'])
        self.assertFalse(rows[1]['increasing'])
        self.assertEqual(len(rows), 12)
        self.assertIsNone(c.summarize([trial()])[0]['stop_max_cm'])

    def test_blank_stop_and_later_fill(self):
        with TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            folder = Path(tmp)
            row = trial()
            with patch('builtins.input', side_effect=['12.4','0','0','','y']):
                cli.collect(row)
            self.assertIsNone(row['stop_cm'])
            c.save(folder, row)
            with self.assertRaises(ValueError):
                c.add_stop(folder, row['id'], 13)
            c.add_stop(folder, row['id'], .8)
            with self.assertRaises(ValueError):
                c.add_stop(folder, row['id'], .9)
            self.assertEqual(c.load(folder)[0]['stop_cm'], .8)
            c.report(folder, pack=True)
            dest = folder.parent / (folder.name+'-review.zip')
            try:
                with ZipFile(dest) as z:
                    self.assertTrue(any(n.startswith('brake-') for n in z.namelist()))
                    self.assertFalse(json.loads(z.read('calibration.json'))['sample_sets_complete'])
            finally:
                dest.unlink()

    def test_all_36_samples(self):
        with TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            folder = Path(tmp)/'floor1'
            folder.mkdir()
            for i, kind in enumerate(c.CAL):
                for j, speed in enumerate(c.AMOUNTS):
                    for k in range(3):
                        n = i*12+j*3+k
                        data = dict(x_cm=speed/80, stop_cm=1+k/10) if i==0 else dict(angle_deg=speed/20)
                        c.save(folder, trial(n, kind, speed, **data))
            c.report(folder, width_cm=25, pack=True)
            with ZipFile(folder.parent/'floor1-review.zip') as z:
                self.assertEqual(len(z.namelist()), 39)
                summary = json.loads(z.read('calibration.json'))
                self.assertFalse(summary['calibrated'])
                self.assertTrue(summary['sample_sets_complete'])
                self.assertTrue(all(row['repeat_ok'] for row in summary['observations']))
                self.assertEqual(len(z.read('trials.csv').splitlines()), 37)

    def test_no_implicit_motion(self):
        with TemporaryDirectory() as tmp, patch.object(Path, 'home', return_value=Path(tmp)), \
                patch.object(ch11.Client, 'open') as opened, contextlib.redirect_stderr(io.StringIO()), \
                contextlib.redirect_stdout(io.StringIO()):
            for args in ([], ['forward'], ['left', '750'], ['right', '3000'], ['left','1000','--session','../p'],
                         ['forward','1000','--repeat','2'], ['right','1500','--seconds','5']):
                with self.assertRaises(SystemExit):
                    cli.main(args)
            cli.main(['plan'])
            cli.main(['report'])
            opened.assert_not_called()

    def test_wrong_direction(self):
        w = ch11.Wheel(1, 1, -1000, -900, -1010)
        s = ch11.State(3, 40000, 3, ch11.DONE, 0, 1, 15, 15, manual=1, wheels=(w,w),
                       amount=1000, run_ms=3000, api=ch11.API5)
        fixed_speed.verify(s, 15, 1000)
        with self.assertRaises(RuntimeError):
            fixed_speed.verify(s._replace(kind=16), 16, 1000)
        with self.assertRaises(RuntimeError):
            fixed_speed.verify(s._replace(api=0), 15, 1000)

    def test_intervention(self):
        s = ch11.State(3, 40000, 0, ch11.DONE, 0, 1, 14, 15, manual=1, route=1,
                       rc_left=100, rc_right=-100, amount=1000, run_ms=3000, api=ch11.API5)
        with self.assertRaises(RuntimeError):
            fixed_speed.idle(type('Client', (), {'clock': lambda self: 0})(), s, completed=s)


if __name__ == '__main__':
    unittest.main()
