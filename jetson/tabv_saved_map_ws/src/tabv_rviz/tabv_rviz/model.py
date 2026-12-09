"""Offline scene geometry in metres. +x forward, +y left, +z up.

The source CAD mesh bounds are expressed in each URDF link frame. For this
kinematic demo joint1 and joint2 are both -alpha, joint3 stays at 5 degrees.
A trajectory's z is vertical displacement from the folded, grounded base.
"""
from dataclasses import dataclass
from functools import lru_cache
from math import atan2, ceil, cos, hypot, pi, radians, sin

from .model_geometry import ARM1, ARM2, CENTRAL, JOINT3_DEG, PROFILE1, PROFILE2, ROTORS


@dataclass(frozen=True)
class Sample:
    x: float
    y: float
    z: float
    yaw: float
    alpha: float
    mode: str
    t: float


def has_reverse_ground_motion(path):
    for a, b in zip(path, path[1:]):
        if b.mode in ('GROUND', 'MORPH_GROUND'):
            turn = b.yaw - a.yaw
            heading = a.yaw + .5 * atan2(sin(turn), cos(turn))
            advance = (b.x-a.x)*cos(heading) + (b.y-a.y)*sin(heading)
            if advance < -1e-9:
                return True
    return False


@dataclass(frozen=True)
class Config:
    # Demonstration parameters; these are not a physical robot calibration.
    track_width: float = 0.26
    track_speed: float = 0.55
    track_accel: float = 0.9
    air_speed: float = 0.85
    climb_speed: float = 0.45
    morph_rate: float = 1.0
    trigger_height: float = 0.30
    # TABV kino_algorithm.xml: shared time weight, lattice duration and flight potential.
    time_weight: float = 10.0
    sample_dt: float = 0.05
    tabv_max_tau: float = 0.6
    tabv_air_accel: float = 0.9
    tabv_heuristic_weight: float = 3.0
    tabv_flying_cost: float = 20.
    tabv_flying_cost_base: float = 10.
    tabv_barrier_max: float = 2.
    tabv_ground_judge: float = 0.10  # Original search penalty threshold, in relative metres.
    forward_only: bool = False  # Enabled by the front-camera navigation mode.
    face_motion: bool = False   # Keep the fixed camera facing horizontal flight.
    air_yaw_rate: float = 1.0   # Nominal RViz actuator limit, rad/s.


@dataclass(frozen=True)
class Box:
    xmin: float
    xmax: float
    ymin: float
    ymax: float
    zmin: float
    zmax: float


@dataclass(frozen=True)
class World:
    bounds: tuple
    obstacles: tuple
    voxels: object = None


def load_world(scene, map_file=''):
    """Return finite planar world plus start/goal (x, y, yaw) in map coordinates."""
    if scene == 'tabv':
        from .tabv_map import load_tabv_voxels
        forest = load_tabv_voxels(map_file)
        return World((-10., 10., -10., 10.), (), forest), (-8., 0., 0.), (8., 4., 0.)
    bounds = (-0.6, 3.6, -1.0, 1.0)
    if scene == 'gate_wall':
        # A 34-cm gate passes the folded footprint, then a 40-cm wall spans the map.
        # Gate sides extend above the cruise plane to make the ground passage explicit.
        obstacles = (Box(0.60, 0.90, -1.0, -0.17, 0.0, 1.3),
                     Box(0.60, 0.90, 0.17, 1.0, 0.0, 1.3),
                     Box(1.80, 2.02, -1.0, 1.0, 0.0, 0.40))
    elif scene == 'detour':
        obstacles = (Box(1.35, 1.65, -0.22, 0.22, 0.0, 1.3),)
    elif scene == 'open':
        obstacles = ()
    else:
        raise ValueError(f'Unknown scene {scene!r}; choose tabv, gate_wall, detour or open')
    return World(bounds, obstacles), (0., 0., 0.), (3., 0., 0.)


def _arm_envelope(hinge, profile, alpha):
    xmin, xmax, hinge_y, hinge_z, axis_x = hinge
    angle = -alpha * axis_x  # URDF joint command is -alpha on both sides.
    c, s = cos(angle), sin(angle)
    ys = [hinge_y + c*y - s*z for y, z in profile]
    zs = [hinge_z + s*y + c*z for y, z in profile]
    eps = 0.000001  # outward allowance for rounding the generated profile
    return Box(xmin, xmax, min(ys)-eps, max(ys)+eps, min(zs)-eps, max(zs)+eps)


@lru_cache(maxsize=1024)
def _rigid_boxes(alpha):
    return (Box(*CENTRAL), _arm_envelope(ARM1, PROFILE1, alpha),
            _arm_envelope(ARM2, PROFILE2, alpha))


def base_height(alpha):
    """Height of the base origin with the lowest body/arm/prop bound on a flat floor."""
    lowest_body = min(box.zmin for box in _rigid_boxes(alpha))
    lowest_prop = min(prop[2] for prop in ROTORS)
    return -min(lowest_body, lowest_prop)


FOLDED = -pi / 2
OPEN = 0.0
JOINT3_ANGLE = radians(JOINT3_DEG)
GROUND_BASE_Z = base_height(FOLDED)
ARM_RADIUS = max(hypot(y,z) for profile in (PROFILE1, PROFILE2) for y,z in profile)


def base_world_z(sample):
    if sample.mode in ('GROUND', 'MORPH_GROUND'):
        return sample.z + base_height(sample.alpha)
    return sample.z + GROUND_BASE_Z


@lru_cache(maxsize=16384)
def _footprint(alpha, yaw):
    """Axis-aligned enclosing boxes relative to map translation, plus their union."""
    c, s = cos(yaw), sin(yaw)
    parts = []
    for box in _rigid_boxes(alpha):
        cx, cy = (box.xmin+box.xmax)*.5, (box.ymin+box.ymax)*.5
        dx, dy = (box.xmax-box.xmin)*.5, (box.ymax-box.ymin)*.5
        x, y = c*cx-s*cy, s*cx+c*cy
        hx, hy = abs(c)*dx+abs(s)*dy, abs(s)*dx+abs(c)*dy
        parts.append(Box(x-hx, x+hx, y-hy, y+hy, box.zmin, box.zmax))
    for rx, ry, zmin, zmax, radius in ROTORS:
        x, y = c*rx-s*ry, s*rx+c*ry
        parts.append(Box(x-radius, x+radius,
                         y-radius, y+radius, zmin, zmax))
    union = Box(min(p.xmin for p in parts), max(p.xmax for p in parts),
                min(p.ymin for p in parts), max(p.ymax for p in parts),
                min(p.zmin for p in parts), max(p.zmax for p in parts))
    return union, parts


def _overlap(a, b, x, y, z):
    return (x+a.xmax >= b.xmin and x+a.xmin <= b.xmax and
            y+a.ymax >= b.ymin and y+a.ymin <= b.ymax and
            z+a.zmax >= b.zmin and z+a.zmin <= b.zmax)


def collision_free(world, sample, config):
    """Conservative body vs scene collision check at one time sample."""
    return body_pose_clear(world, sample.x, sample.y, base_world_z(sample), sample.yaw, sample.alpha)


def body_pose_clear(world, x, y, root_world_z, yaw, alpha):
    """Check the complete CAD envelope at the observed map-to-base pose."""
    return _pose_clear(world, x, y, root_world_z, yaw, alpha, 0., 0.)


def _pose_clear(world, x, y, z, yaw, alpha, xy_pad, z_pad):
    envelope, parts = _footprint(alpha, yaw)
    xmin, xmax, ymin, ymax = world.bounds
    # A nominal body may touch the flat ground. The padding below is for
    # obstacle envelopes and must not invalidate tracked ground contact.
    if z + envelope.zmin < -1e-8:
        return False
    if (x+envelope.xmin-xy_pad < xmin or x+envelope.xmax+xy_pad > xmax or
            y+envelope.ymin-xy_pad < ymin or y+envelope.ymax+xy_pad > ymax):
        return False
    if world.voxels is not None:
        voxels = world.voxels
        if z + envelope.zmax + z_pad > voxels.ceiling:
            return False
        # Measured maps supply a support mask for the selected level. At
        # touchdown and throughout tracked motion the whole projected body
        # must fit over observed floor; a clear volume alone can be a drop.
        supported = getattr(voxels, 'ground_supported', None)
        if (supported is not None and z + envelope.zmin <= 1e-8
                and not supported(x + envelope.xmin - xy_pad, x + envelope.xmax + xy_pad,
                                  y + envelope.ymin - xy_pad, y + envelope.ymax + xy_pad)):
            return False
        def occupied(box):
            return voxels.box_occupied(x + box.xmin - xy_pad, x + box.xmax + xy_pad,
                                       y + box.ymin - xy_pad, y + box.ymax + xy_pad,
                                       z + box.zmin - z_pad, z + box.zmax + z_pad)
        if occupied(envelope) and any(occupied(part) for part in parts):
            return False
    for obstacle in world.obstacles:
        if xy_pad or z_pad:
            obstacle = Box(obstacle.xmin-xy_pad, obstacle.xmax+xy_pad,
                           obstacle.ymin-xy_pad, obstacle.ymax+xy_pad,
                           obstacle.zmin-z_pad, obstacle.zmax+z_pad)
        if _overlap(envelope, obstacle, x, y, z):
            if any(_overlap(part, obstacle, x, y, z) for part in parts):
                return False
    return True


def ground_morph_clear(world, x, y, yaw, start_alpha, end_alpha, cfg):
    """Certify the entire in-place angular interval using conservative motion bounds."""
    delta = end_alpha-start_alpha
    n = max(1, ceil(abs(delta)/radians(4)))
    step = delta/n
    # From each interval midpoint an arm point moves no more than R |step|/2.
    # The ground-referenced base height (negative minimum of all link heights)
    # has the same Lipschitz bound, so allow twice the displacement vertically.
    margin = ARM_RADIUS * abs(step)/2
    for i in range(n):
        a = start_alpha+(i+.5)*step
        if not _pose_clear(world, x, y, base_height(a), yaw, a, margin, 2*margin):
            return False
    return True

