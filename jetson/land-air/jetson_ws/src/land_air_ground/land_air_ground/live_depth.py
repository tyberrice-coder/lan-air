"""Current-frame observations for a forward D435i. No obstacle history or map."""
import math

import numpy as np

from .sensors import image_array


def observations(msg, info, extrinsic, cfg):
    """Return body-frame XY points in the swept height band and usable half FOV."""
    if (msg.header.frame_id != 'camera_depth_optical_frame' or
            msg.header.frame_id != info.header.frame_id or
            (msg.width, msg.height) != (info.width, info.height)):
        raise ValueError('depth/CameraInfo frames or sizes disagree')
    fx, fy, cx, cy = [float(info.k[i]) for i in (0, 4, 2, 5)]
    if (not np.isfinite([fx, fy, cx, cy]).all() or min(fx, fy) <= 0 or
            not 0 < cx < msg.width or not 0 < cy < msg.height):
        raise ValueError('invalid camera calibration')
    rot, pos = extrinsic
    if not np.isfinite(rot).all() or not np.isfinite(pos).all():
        raise ValueError('invalid depth transform')
    # Limit steering choices to the cone visible on both sides of straight ahead.
    half = min(math.atan(min(cx, msg.width - cx) / fx), math.radians(44))
    half -= abs(math.atan2(rot[1, 2], rot[0, 2])) + math.radians(2.)
    if half < math.radians(15):
        raise ValueError('insufficient forward field of view')
    step = 4
    z = image_array(msg, True)[::step, ::step].astype(np.float32)
    if msg.encoding == '16UC1':
        z *= .001
    h, w = z.shape
    valid = np.isfinite(z) & (z > .05) & (z < 10.)
    roi = valid[h//4:7*h//8, w//8:7*w//8]
    if roi.mean() < .52 or any(x.mean() < .22 for row in np.array_split(roi, 2)
                               for x in np.array_split(row, 5, axis=1)):
        raise ValueError('depth blind zone or insufficient coverage')
    row, col = np.nonzero(valid & (z <= 4.5))
    d = z[row, col]
    xyz = np.stack(((step*col-cx)*d/fx, (step*row-cy)*d/fy, d))
    x, y, up = rot @ xyz + pos[:, None]
    mask = (x > 0.) & (up > .025) & (up < cfg.height_m + cfg.margin_m)
    # Preserve the closest sample in each bearing bin. Never average away a
    # near obstacle. Coordinates expire with this frame, including in RViz.
    x, y = x[mask], y[mask]
    if not x.size:
        return np.empty((0, 2)), half
    bins = np.floor(np.arctan2(y, x)*360./math.pi).astype(int)
    order = np.lexsort((x*x + y*y, bins))
    chosen = order[np.r_[True, np.diff(bins[order]) != 0]]
    return np.column_stack((x[chosen], y[chosen])), half


def world_xy(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.asarray(points) @ np.array([[c, s], [-s, c]]) + pose[:2]


def demo_frame(pose):
    """Synthetic range returns from one block and two offset blocks, for demo only."""
    samples = []
    for x, y, a in ((1.55, 0., .20), (3.7, 1.3, .23), (3.8, -1.35, .24)):
        u = np.linspace(-a, a, 61)
        for sign in (-1, 1):
            samples.extend((np.column_stack((x + u, np.full_like(u, y + sign*a))),
                            np.column_stack((np.full_like(u, x + sign*a), y + u))))
    c, s = math.cos(pose[2]), math.sin(pose[2])
    p = (np.vstack(samples) - pose[:2]) @ np.array([[c, -s], [s, c]])
    fov = math.radians(40)
    return p[(np.abs(np.arctan2(p[:, 1], p[:, 0])) < fov) &
             (np.linalg.norm(p, axis=1) < 4.5)], fov


def advance(pose, left, right, cfg, dt):
    omega = (right-left) / cfg.track_width_m
    v = (left + right) * .5
    a = pose[2] + .5*dt*omega
    return pose[0]+v*dt*math.cos(a), pose[1]+v*dt*math.sin(a), pose[2]+dt*omega
