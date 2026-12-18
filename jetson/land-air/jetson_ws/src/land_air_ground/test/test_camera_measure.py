"""Synthetic D435i traces in OpenVINS optical coordinates. No ROS or hardware."""
import contextlib
import csv
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from land_air_ground.camera_measure import CameraOrigin, Mount, estimate, position_sensitivity, stationary
from land_air_ground import calibration, camera_cal as cli, camera_slide


XYZ = [20., -6., 24.]
RPY = [6., -9., 7.]
MOUNT = Mount(XYZ, yaw_deg=RPY[2])
BIAS = np.array([-.0035, -.00025, .006])


def trace(degrees=0., *, x=0., y=0., coast=0., heading=176., rpy=RPY):
    """Drive from t=2 to 5 s, then coast for 0.3 s. Distances in cm."""
    t = np.arange(211) / 30.
    u = np.arange(1401) / 200.
    progress = np.clip((t-2.)/3., 0., 1.)
    residual = np.clip((t-5.)/.3, 0., 1.)
    local = np.column_stack((x*progress + coast*residual, y*progress, t*0.))
    center = Rotation.from_euler('z', heading, degrees=True).apply(local/100.) + [3., -2., .1]
    base = Rotation.from_euler('z', heading + degrees*progress, degrees=True)
    link = base * Rotation.from_euler('xyz', rpy, degrees=True)
    # Optical axes (right, down, forward) expressed in camera_link (FLU).
    optical = link * Rotation.from_matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    pos = center + base.apply(np.array(XYZ)/100.) + link.apply([-.01174, -.00552, .00510])
    quat = optical.as_quat()
    quat[::2] *= -1  # q and -q represent the same attitude.
    poses = np.column_stack((t, pos, quat, np.full(len(t), .055)))

    up = optical[0].inv().apply([0., 0., 1.])
    active = ((u > 2.) & (u < 5.)).astype(float)
    active[(u == 2.) | (u == 5.)] = .5
    rates = BIAS + np.outer(active * math.radians(degrees)/3., up)
    imu = np.column_stack((u, rates, np.tile(up*9.81, (len(u), 1))))
    return poses, imu


def measure(poses, imu, kind='forward', mount=MOUNT, window=.04):
    return estimate(poses, imu, mount, 2., 5.02, window, kind)


class CameraMeasureTest(unittest.TestCase):
    def test_camera_only_slide_keeps_independent_measurements(self):
        p, i = trace(x=24., y=4., rpy=[0., 0., 0.])
        tr = dict(poses=p[::2].tolist(), imu=i.tolist(), start=2., cue=5., window=0.)
        extra = dict(left=p[:, :1].tolist(), right=p[:, :1].tolist(),
                     depth=[[float(t)]+[150.-30.*np.clip((t-2.)/3., 0., 1.)]*9 for t in p[:, 0]])
        result = camera_slide.analyze(tr, extra, 29.)
        self.assertAlmostEqual(result['tape_forward_cm'], 29.)
        self.assertAlmostEqual(result['depth']['axial_cm'], 30.)
        self.assertAlmostEqual(result['vio']['camera_dx_cm'], 24.)
        self.assertAlmostEqual(result['vio']['camera_dy_cm'], 4.)
        for key, hz in [('left', 30.), ('pose', 15.), ('imu', 200.)]:
            self.assertAlmostEqual(result['timing'][key]['hz'], hz)
        for bad in [0., -1., float('nan')]:
            with self.assertRaises(ValueError):
                camera_slide.analyze(tr, extra, bad)
        for frame in extra['depth']:
            frame[2] = None
        self.assertIn('issue', camera_slide.analyze(tr, extra, 29.)['depth'])
        self.assertIn('issue', camera_slide.depth_check(extra['depth'][:20], 2., 7.))

    def test_slide_units_and_surface_mismatch(self):
        for dtype, encoding, val in [('<u2', '16UC1', 1500), ('<f4', '32FC1', 1.5)]:
            arr = np.full((120, 180), val, dtype=dtype)
            msg = SimpleNamespace(encoding=encoding, height=120, width=180, step=arr.strides[0],
                                  is_bigendian=False, data=memoryview(arr).cast('B'))
            self.assertEqual(camera_slide.tiles(msg), [150.]*9)
        d = [[t]+[150.]*9 if t < 2. else [t]+[120.]*8+[124.] for t in np.arange(0., 7., .05)]
        self.assertIn('issue', camera_slide.depth_check(d, 2., 7.))

    def test_offline_pack_camera_comparison_and_frame_isolation(self):
        with tempfile.TemporaryDirectory() as root, patch.object(Path, 'home', return_value=Path(root)), \
                patch.object(cli.CameraClient, 'open', side_effect=AssertionError), \
                patch.object(cli, 'live', side_effect=AssertionError), contextlib.redirect_stdout(io.StringIO()):
            folder = Path(root)/'land-air-camera'/'legacy'
            folder.mkdir(parents=True)
            p, i = trace(.04, x=9.51, y=2.78)
            ident = '20261218-180743-214418'
            row = dict(schema=calibration.SCHEMA, source=cli.SOURCE, id=ident, speed=1000,
                       kind='forward', run_ms=3008, cue_window_ms=40., mount=MOUNT.settings(),
                       trace=dict(poses=p.tolist(), imu=i.tolist(), start=2., cue=5.02, window=.04))
            calibration.save(folder, dict(row, **measure(p, i)))
            raw = (folder/f'trial-{ident}.json').read_bytes()
            args = ['pack', '--camera', '--session', 'legacy']
            for n, d in [('unknown', '12.5'), (ident, 'nan'), (ident, '-1')]:
                with self.assertRaises(ValueError):
                    cli.main(args+['--tape', n, d])
            cli.main(args+['--tape', ident, '12.5'])
            with ZipFile(folder.parent/'legacy-review.zip') as z:
                self.assertEqual(z.read(f'trial-{ident}.json'), raw)
                lines = z.read('camera-review.csv').decode('utf-8-sig').splitlines()
                item, = csv.DictReader(lines)
                self.assertAlmostEqual(float(item['tape_v_mps']), .125/3.008)
                self.assertAlmostEqual(float(item['body_x_cm']), 9.51)
                self.assertAlmostEqual(float(item['camera_x_cm']), measure(p, i, mount=CameraOrigin())['x_cm'])
                self.assertLess(float(item['xyz_bound_cm_per_cm']), .002)
            cli.main(args)
            with ZipFile(folder.parent/'legacy-review.zip') as z:
                item, = csv.DictReader(z.read('camera-review.csv').decode('utf-8-sig').splitlines())
                self.assertEqual(item['tape_forward_cm'], '')
            self.assertEqual((folder/f'trial-{ident}.json').read_bytes(), raw)
            with self.assertRaises(ValueError):
                cli.check_group(calibration.load(folder), CameraOrigin())
            cli.main(['replay', ident, '--camera', '--session', 'legacy'])
            alt = folder.parent/'camera1'
            alt.mkdir()
            cam = dict(row, mount=CameraOrigin().settings(), **measure(p, i, mount=CameraOrigin()))
            calibration.save(alt, cam)
            with self.assertRaises(ValueError):
                cli.main(['report', '--session', 'camera1', '--track-cm', '30'])
            cli.main(['pack', '--camera'])
            cli.main(['replay', ident, '--session', 'camera1'])
            report = json.loads((alt/'calibration.json').read_text(encoding='utf8'))
            self.assertEqual(report['origin'], 'camera_link')
            self.assertFalse(report['calibrated'])
            self.assertNotIn('correction_rad_s', report['observations'][0])
            self.assertNotIn('model_k_left', calibration.rates(cam, 30))
            with self.assertRaises(ValueError):
                calibration.summarize([cam, *calibration.load(folder)])

    def test_camera_forward_is_independent_of_mount_translation(self):
        p, i = trace(x=12.5)
        r = measure(p, i, mount=CameraOrigin())
        a = math.radians(RPY[2])
        self.assertAlmostEqual(r['camera_dx_cm'], 12.5*math.cos(a))
        self.assertAlmostEqual(r['camera_dy_cm'], -12.5*math.sin(a))
        self.assertNotIn('center_dx_cm', r)
        self.assertAlmostEqual(position_sensitivity(p, i, 2., RPY), 0.)
        with self.assertRaisesRegex(ValueError, '位置跳变'):
            p[110, 1] += .2
            measure(p, i, mount=CameraOrigin())

    def test_offset_camera_rotates_on_an_arc(self):
        p, i = trace(90.)
        r = measure(p, i, 'left', CameraOrigin())
        self.assertAlmostEqual(r['angle_deg'], 90.)
        self.assertAlmostEqual(r['camera_excursion_cm'], math.hypot(*XYZ[:2])*math.sqrt(2))
        self.assertNotIn('center_dy_cm', r)
        self.assertAlmostEqual(measure(p, i, 'left')['center_dy_cm'], 0.)

    def test_xyz_error_bound_includes_pitch_and_roll(self):
        p, i = trace(.04, x=9.51, y=2.78)
        u = np.clip((p[:, 0]-2.)/3., 0., 1.)
        roll = Rotation.from_euler('xy', np.column_stack((1.2*u, -.8*u)), degrees=True)
        p[:, 4:8] = (roll*Rotation.from_quat(p[:, 4:8])).as_quat()
        effect = position_sensitivity(p, i, 2., RPY)
        self.assertGreater(effect, .01)
        r = measure(p, i)
        for offset in ([0, 0, 5], [3, -4, 0], [-3, 0, 4]):
            shifted = Mount(np.add(XYZ, offset).tolist(), yaw_deg=RPY[2])
            q = measure(p, i, mount=shifted)
            self.assertLessEqual(math.hypot(q['x_cm']-r['x_cm'], q['y_cm']-r['y_cm']), effect*5+1e-8)

    def test_auto_level_and_unwrapped_turns(self):
        for deg, initial in [(92., 176.), (-75., -173.), (729., 172.), (-731., -175.)]:
            with self.subTest(deg=deg):
                p, i = trace(deg, heading=initial)
                result = measure(p, i, 'left' if deg > 0 else 'right')
                np.testing.assert_allclose(result['resolved_rpy_deg'], RPY, atol=1e-8)
                np.testing.assert_allclose(result['gyro_bias_rps'], BIAS, atol=1e-9)
                self.assertAlmostEqual(result['angle_deg'], abs(deg))
                self.assertAlmostEqual(result['vio_deg'], deg)
                self.assertAlmostEqual(result['gyro_deg'], deg)
                self.assertAlmostEqual(result['center_dx_cm'], 0.)
                self.assertAlmostEqual(result['center_dy_cm'], 0.)

    def test_lever_arm_and_explicit_mount(self):
        p, i = trace(110.)
        self.assertGreater(np.linalg.norm(p[-1, 1:4] - p[0, 1:4]), .25)
        result = measure(p, i, 'left', Mount(XYZ, RPY))
        self.assertAlmostEqual(result['center_dy_cm'], 0.)
        with self.assertRaises(ValueError):
            measure(p, i, 'left', Mount([0., 0., 24.], RPY))

    def test_optical_up_and_hand_check(self):
        p, i = trace(30., rpy=[0., 0., 0.])
        mount = Mount(XYZ)
        _, up, _, _ = stationary(p[:30], i[:200], mount)
        np.testing.assert_allclose(up, [0., -1., 0.], atol=1e-8)
        result = measure(p, i, 'hand', mount)
        self.assertAlmostEqual(result['gyro_deg'], 30.)
        self.assertNotIn('angle_deg', result)

    def test_body_frame_forward_and_coast(self):
        p, i = trace(2., x=12., y=-.7, coast=1.5)
        result = measure(p, i)
        self.assertAlmostEqual(result['x_cm'], 13.5)
        self.assertAlmostEqual(result['y_cm'], -.7)
        self.assertAlmostEqual(result['yaw_deg'], 2.)
        self.assertAlmostEqual(result['stop_cm'], 1.5)
        self.assertIsNone(measure(p, i, window=.2)['stop_cm'])
        self.assertIsNone(measure(*trace(x=12., coast=.1))['stop_cm'])

    def test_missing_data_and_invalid_timestamps(self):
        p, i = trace(x=12.)
        for label, a, b in [
                ('pose gap', np.delete(p, slice(80, 90), axis=0), i),
                ('imu gap', p, np.delete(i, slice(600, 625), axis=0)),
                ('reversed', p, i[::-1]),
                ('no pre-roll', p[60:], i),
                ('no post-roll', p, i[:1160])]:
            with self.subTest(label=label), self.assertRaises(ValueError):
                measure(a, b)

    def test_pose_and_imu_faults(self):
        for fault in ('nan', 'sigma', 'quaternion', 'jump', 'height', 'drift',
                      'inverted gravity', 'gyro error', 'still rotating'):
            p, i = trace(25.)
            if fault == 'nan':
                i[700, 2] = np.nan
            elif fault == 'sigma':
                p[100, 8] = .3
            elif fault == 'quaternion':
                p[100, 4:8] = 0.
            elif fault == 'jump':
                p[100, 1] += .35
            elif fault == 'height':
                p[:, 3] += .08*np.clip((p[:, 0]-2.)/3., 0., 1.)
            elif fault == 'drift':
                p[-25:, 1] += np.linspace(0., .04, 25)
            elif fault == 'inverted gravity':
                i[:, 4:] *= -1.
            elif fault == 'gyro error':
                i[:, 1:4] = BIAS
            elif fault == 'still rotating':
                i[-180:, 2] += .1
            with self.subTest(fault=fault), self.assertRaises(ValueError):
                measure(p, i, 'left')

    def test_reject_wrong_direction_and_too_small_motions(self):
        for kind, deg, x, y in [('left', -30., 0., 0.), ('right', 45., 0., 0.),
                                ('left', 1., 0., 0.), ('forward', 0., -12., 0.),
                                ('forward', 0., .2, 0.), ('forward', 0., 12., 8.),
                                ('forward', 22., 12., 0.)]:
            with self.subTest(kind=kind, deg=deg, x=x, y=y), self.assertRaises(ValueError):
                measure(*trace(deg, x=x, y=y), kind=kind)


if __name__ == '__main__':
    unittest.main()
