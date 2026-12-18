"""Offline checks for camera gates, motion interlocks and trial storage."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from zipfile import ZipFile

import numpy as np

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from land_air_ground import calibration, camera_cal as cli, ch11
from land_air_ground.camera_measure import Mount
from land_air_ground.camera_stream import AGES, Feed, central_depth


class CameraCheckTest(unittest.TestCase):
    def test_depth(self):
        z = np.full((100, 100), 1500, dtype='<u2')
        msg = SimpleNamespace(encoding='16UC1', height=100, width=100, step=200,
                              data=memoryview(z).cast("B"), is_bigendian=False)
        self.assertAlmostEqual(central_depth(msg), 1.5)
        for value in (0, 100):
            z[25:67, 25:75] = value
            with self.assertRaises(ValueError):
                central_depth(msg)

    def test_received_depth_can_fail_without_a_dropout(self):
        clock = 123.
        f = Feed(None)
        f.off = 0.
        f.last.update(pose=clock, imu=clock, stereo=clock)
        stamp = SimpleNamespace(sec=123, nanosec=0)
        header = SimpleNamespace(stamp=stamp, frame_id='camera_depth_optical_frame')
        z = np.full((100, 100), 300, dtype='<u2')
        msg = SimpleNamespace(encoding='16UC1', height=100, width=100, step=200, header=header,
                              data=memoryview(z).cast('B'), is_bigendian=False)
        node = SimpleNamespace(count_publishers=lambda topic: 1)
        with patch('time.monotonic', return_value=clock), patch('time.time', return_value=clock):
            with self.assertRaisesRegex(ValueError, 'depth 未收到消息'):
                f.check()
            f.sample('depth', msg)
            self.assertIn('收到=1 通过=0', f.diagnostics(node))
            with self.assertRaisesRegex(ValueError, '不足 45 cm'):
                f.check()
            self.assertNotIn('depth', f.last)
            z.fill(0)
            f.sample('depth', msg)
            with self.assertRaisesRegex(ValueError, '有效深度 0.0%'):
                f.check()
            z.fill(1500)
            stamp.sec = 122
            f.sample('depth', msg)
            with self.assertRaisesRegex(ValueError, '时间戳过期'):
                f.check()
            stamp.sec = 123
            header.frame_id = 'unexpected_frame'
            f.sample('depth', msg)
            with self.assertRaisesRegex(ValueError, 'unexpected_frame'):
                f.check()
            header.frame_id = 'camera_depth_optical_frame'
            f.sample('depth', msg)
            self.assertNotIn('depth', f.bad)
            self.assertIn('收到=5 通过=1', f.diagnostics(node))
            self.assertEqual(f.last['depth'], clock)
            self.assertIn('已断流', f.missing('depth', clock+1.))

    def test_failure_latches_during_trial(self):
        for missing in AGES:
            f = Feed(Mount([5, 0, 10]))
            f.last = {k: time.monotonic() for k in AGES}
            f.good_since -= 2.
            f.check()
            f.active = True
            f.last[missing] -= 2.
            with self.assertRaisesRegex(ValueError, missing):
                f.check()
            f.good_since -= 2.
            f.last[missing] = time.monotonic()
            with self.assertRaisesRegex(ValueError, missing):
                f.check()

    def test_sensor_failure_cannot_block_stop(self):
        c = object.__new__(cli.CameraClient)
        c.feed = Feed(None)
        c.feed.active = True
        c.feed.reject('定位故障')
        with patch.object(ch11.Client, '_check'):
            with self.assertRaisesRegex(ValueError, '定位故障'):
                c._check(True)
            c._check(False)
        with patch.object(ch11.Client, '_exchange', return_value='STOP-OK') as tx:
            self.assertEqual(c._exchange(ch11.STOP), 'STOP-OK')
            tx.assert_called_once_with(ch11.STOP, False)
            with self.assertRaises(ValueError):
                c._exchange(ch11.ENABLE, True)
            with self.assertRaises(ValueError):
                c._exchange(ch11.ENABLE, True, planned=ch11.CAL['left'])
            self.assertEqual(tx.call_count, 1)

    def test_no_usb_for_offline_ops(self):
        with tempfile.TemporaryDirectory() as d, patch.object(Path, 'home', return_value=Path(d)), \
                patch.object(cli.CameraClient, 'open', side_effect=AssertionError), \
                contextlib.redirect_stdout(io.StringIO()):
            cli.main(['mount', '--xyz-cm', '10', '0', '25'])
            cli.main(['plan'])
            self.assertEqual(cli.read_mount(Path(d)/'land-air-camera').xyz_cm, [10, 0, 25])
            with self.assertRaises(ValueError):
                cli.main(['mount', '--xyz-cm', 'nan', '0', '25'])
            with self.assertRaises(ValueError):
                cli.main(['mount', '--xyz-cm', '10', '0', '-8'])
            with self.assertRaises(ValueError):
                cli.check_group([{'source': cli.SOURCE, 'trace': {}, 'mount': {}}], Mount([0, 0, 12]))

    def test_four_levels_and_directions(self):
        with tempfile.TemporaryDirectory() as d, patch.object(Path, 'home', return_value=Path(d)), \
                contextlib.redirect_stdout(io.StringIO()):
            folder = Path(d)/'land-air-camera'/'qa'
            folder.mkdir(parents=True)
            n = 0
            for speed in ch11.AMOUNTS:
                for kind in ch11.CAL:
                    for rep in range(3):
                        n += 1
                        data = (dict(x_cm=.0124*speed, y_cm=.1, yaw_deg=.3, stop_cm=.6)
                                if kind == 'forward' else dict(angle_deg=speed*.04))
                        calibration.save(folder, dict(schema=calibration.SCHEMA, kind=kind,
                            source=cli.SOURCE, speed=speed, id=f'20261201-000000-{n:06}',
                            mount=Mount([0, 0, 20]).settings(), trace={}, cue_window_ms=45.,
                            run_ms=3000, **data))
            cli.main(['pack', '--session', 'qa', '--track-cm', '30'])
            with ZipFile(folder.parent/'qa-review.zip') as z:
                self.assertIsNone(z.testzip())
                report = json.loads(z.read('calibration.json'))
                self.assertTrue(report['sample_sets_complete'])
                self.assertFalse(report['calibrated'])
                self.assertEqual(len(report['observations']), 12)
                self.assertTrue(all(r['repeat_ok'] for r in report['observations']))
                self.assertGreater(report['observations'][4]['omega_rad_s'], 0.)
                self.assertLess(report['observations'][8]['omega_rad_s'], 0.)


if __name__ == '__main__':
    unittest.main()
