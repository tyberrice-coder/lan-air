"""Synthetic D435i traces in OpenVINS optical coordinates. No ROS or hardware."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from land_air_ground.camera_measure import Mount, estimate, stationary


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
