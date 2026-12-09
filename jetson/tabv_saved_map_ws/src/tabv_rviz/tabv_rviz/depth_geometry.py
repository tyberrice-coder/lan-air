"""Optical-axis depth to the nearest visible surface of the demonstration scene."""

import numpy as np


OPTICAL_TO_BODY = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


def mount_quaternion(pitch_down_deg):
    """Body-to-optical static TF quaternion, XYZW; positive pitch tips the view down."""
    half = np.radians(pitch_down_deg)/2.
    a = .5*(np.cos(half) + np.sin(half))
    b = .5*(np.cos(half) - np.sin(half))
    return -a, a, -b, b


def camera_pose(base_xyz, yaw, mount_xyz=(.10, 0., .08), pitch_down_deg=0.):
    """Map-frame optical origin and rotation for the yaw-only RViz robot."""
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    pitch = np.radians(pitch_down_deg)
    cp, sp = np.cos(pitch), np.sin(pitch)
    tip = np.array([[cp, 0., sp], [0., 1., 0.], [-sp, 0., cp]])
    return np.asarray(base_xyz) + rotation @ mount_xyz, rotation @ tip @ OPTICAL_TO_BODY


def range_image(distances, near, far, distinguish_misses):
    """A near-clipped occluder is invalid; an ideal ray clear to far can report +Inf."""
    empty = np.inf if distinguish_misses else np.nan
    result = np.where(distances > far, empty, distances)
    return np.where(distances >= near, result, np.nan).astype('<f4')


def camera_rays(width, height, fx, fy):
    v, u = np.mgrid[:height, :width]
    return np.stack(((u - (width - 1) / 2) / fx,
                     (v - (height - 1) / 2) / fy,
                     np.ones_like(u)), axis=-1)


def render_depth(rays, origin, optical_to_world, obstacles, near, far, *, distinguish_misses=False):
    """Return optical Z in metres. Near surfaces occlude more distant geometry."""
    direction = rays @ optical_to_world.T
    result = np.full(rays.shape[:2], np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        floor = -origin[2] / direction[..., 2]
        result = np.where((direction[..., 2] < -1e-12) & (floor > 0), floor, result)
        for box in obstacles:
            low = np.array([box.xmin, box.ymin, box.zmin])
            high = np.array([box.xmax, box.ymax, box.zmax])
            parallel = np.abs(direction) < 1e-12
            outside = parallel & ((origin < low) | (origin > high))
            div = np.where(parallel, 1.0, direction)
            a, b = (low - origin) / div, (high - origin) / div
            entry = np.max(np.where(parallel, -np.inf, np.minimum(a, b)), axis=-1)
            leave = np.min(np.where(parallel, np.inf, np.maximum(a, b)), axis=-1)
            hit = np.where(entry > 0, entry, leave)
            valid = (~outside.any(axis=-1)) & (leave >= entry) & (hit > 0)
            result = np.minimum(result, np.where(valid, hit, np.inf))
    return range_image(result, near, far, distinguish_misses)
