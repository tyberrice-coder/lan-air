"""Independent stereo texture check and depth stop zone for the flat test course."""
import math

import numpy as np
from scipy.spatial.transform import Rotation


def image_array(msg, depth=False):
    encodings = ('16UC1', '32FC1') if depth else ('mono8', '8UC1')
    if msg.encoding not in encodings or min(msg.width, msg.height) < 32:
        raise ValueError('unexpected camera image or encoding')
    dtype = np.dtype({'16UC1': 'u2', '32FC1': 'f4'}.get(msg.encoding, 'u1'))
    if msg.step < msg.width * dtype.itemsize or len(msg.data) != msg.height * msg.step:
        raise ValueError('invalid image stride')
    return np.ndarray((msg.height, msg.width), dtype.newbyteorder('>' if msg.is_bigendian else '<'),
                      buffer=msg.data, strides=(msg.step, dtype.itemsize))


def stereo_geometry(left, right):
    """Check spatially distributed matches on rectified IR. Separate from filter innovations."""
    if left.shape != right.shape:
        return False
    h, w = left.shape
    # Search a sparse grid of 9x9 patches along rectified epipolar lines.
    # Require texture, positive disparity and a unique correlation peak.
    max_d = min(w // 4, 80)
    if max_d < 6:
        return False
    rows = np.linspace(0, h - 9, 8, dtype=int)
    cols = np.linspace(max_d, w - 9, 12, dtype=int)
    y, x = np.meshgrid(rows, cols)
    y, x = y.ravel(), x.ravel()
    windows = np.lib.stride_tricks.sliding_window_view
    a = windows(left, (9, 9))[y, x].reshape(len(x), 81).astype(np.float32)
    d = np.arange(max_d + 1)
    b = windows(right, (9, 9))[y[:, None], x[:, None] - d].reshape(len(x), len(d), 81).astype(np.float32)
    a -= a.mean(axis=-1, keepdims=True)
    b -= b.mean(axis=-1, keepdims=True)
    texture = np.linalg.norm(a, axis=-1)
    denom = texture[:, None] * np.linalg.norm(b, axis=-1)
    score = np.einsum('ik,ijk->ij', a, b) / np.maximum(denom, 1.)
    peak = score.argmax(axis=1)
    best = score.max(axis=1)
    score[np.abs(d - peak[:, None]) <= 2] = -1
    good = (texture > 36) & (peak > 0) & (best > .75) & (best - score.max(axis=1) > .08)
    return good.sum() >= 10 and np.ptp(x[good]) >= w * .30 and np.ptp(y[good]) >= h * .20


def optical_to_base(transform, cfg):
    """TF query returns T_camera_link_depth_optical. Mount calibration is T_base_camera_link."""
    q, p = transform.rotation, transform.translation
    mount = Rotation.from_euler('xyz', cfg.camera_rpy_deg, degrees=True)
    link = Rotation.from_quat([q.x, q.y, q.z, q.w])
    return (mount * link).as_matrix(), mount.apply([p.x, p.y, p.z]) + cfg.camera_xyz_m


def depth_clear(msg, info, extrinsic, cfg):
    """Check finite depth coverage and near obstacles, including during turns."""
    if (msg.header.frame_id != info.header.frame_id or (msg.width, msg.height) != (info.width, info.height)
            or not msg.header.frame_id):
        raise ValueError('depth and camera_info mismatch')
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if not all(map(math.isfinite, (fx, fy, cx, cy))) or min(fx, fy) <= 0:
        raise ValueError('invalid depth intrinsics')
    z = image_array(msg, True)[::4, ::4].astype(np.float32)
    if msg.encoding == '16UC1':
        z *= .001
    h, w = z.shape
    valid = np.isfinite(z) & (z > .05) & (z < 10.)
    center = valid[h//4:3*h//4, w//4:3*w//4]
    if center.mean() < .50 or any(tile.mean() < .20 for tile in np.array_split(center, 3, axis=1)):
        return False
    row, col = np.nonzero(valid)
    d = z[row, col]
    xyz = np.stack(((4*col-cx)*d/fx, (4*row-cy)*d/fy, d))
    rot, pos = extrinsic
    x, y, up = rot @ xyz + pos[:, None]
    if not np.isfinite([x, y, up]).all():
        return False
    blocked = ((x > 0.) & (x < cfg.radius_m + cfg.stop_clearance_m)
               & (np.abs(y) < cfg.radius_m + cfg.margin_m)
               & (up > .025) & (up < cfg.height_m + cfg.margin_m))
    return not np.any(blocked)
