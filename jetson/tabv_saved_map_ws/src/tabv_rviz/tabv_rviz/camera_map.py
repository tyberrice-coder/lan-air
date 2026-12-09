"""Static occupancy accumulated from stamped depth observations in the RViz map frame."""
from copy import copy
from functools import lru_cache
from math import ceil, floor

import numpy as np

from .depth_geometry import camera_pose
from .model import FOLDED, GROUND_BASE_Z, World, _footprint


@lru_cache(maxsize=8)
def _rays(shape, fx, fy, cx, cy):
    v, u = np.indices(shape, dtype=float)
    return np.stack(((u-cx)/fx, (v-cy)/fy, np.ones(shape)), axis=-1)


class CameraMap:
    """Unknown=-1, observed free=0, occupied=1. Coordinates and optical Z use metres."""

    def __init__(self, bounds, resolution=.10, ceiling=2.4):
        self.bounds = tuple(bounds)
        xmin, xmax, ymin, ymax = self.bounds
        if resolution <= 0 or min(xmax-xmin, ymax-ymin, ceiling) <= 0:
            raise ValueError('Invalid camera-map extent or resolution')
        self.resolution = resolution
        self._scale = 1./resolution
        self.ceiling = ceiling
        self.origin = np.array([xmin, ymin, 0.])
        self.shape = tuple(ceil(v/resolution) for v in (xmax-xmin, ymax-ymin, ceiling))
        self.grid = np.full(self.shape, -1, dtype=np.int8)
        self.version = 0
        self._prefix = None
        self._esdf = None

    @property
    def free(self):
        return self.grid == 0

    @property
    def occupied(self):
        return self.grid == 1

    @property
    def known(self):
        return self.grid != -1

    def snapshot(self):
        """Detach planning from later observations; the grid in a snapshot is immutable."""
        result = copy(self)
        result.grid = self.grid.copy()
        result.grid.flags.writeable = False
        return result

    def world(self):
        return World(self.bounds, (), self)

    def prediction_world(self):
        """TABV predictions test observed occupancy and may extend through unseen space."""
        result = copy(self)
        result.grid = np.maximum(self.grid, 0)
        result.grid.flags.writeable = False
        result._esdf = result._prefix = None
        return result.world()

    def counts(self):
        free, hit = int(np.count_nonzero(self.free)), int(np.count_nonzero(self.occupied))
        return dict(free=free, occupied=hit, unknown=self.grid.size-free-hit)

    def occupied_xyz(self):
        return (np.argwhere(self.occupied) + .5)*self.resolution + self.origin

    def distance_gradient(self, x, y, z):
        from scipy.ndimage import distance_transform_edt
        from .tabv_map import sample_distance_field
        if self._esdf is None:
            # The optimizer must also keep clearance from unobserved space.
            # The extra rim represents the unknown outside our bounded grid.
            free = np.pad(self.free, ((1, 1),)*3)
            distances = distance_transform_edt(free) - distance_transform_edt(~free)
            self._esdf = (distances[1:-1,1:-1,1:-1]*self.resolution).astype(np.float32)
        return sample_distance_field(self._esdf, self.origin, self.resolution, (x,y,z))

    def ground_mask(self):
        envelope, _ = _footprint(FOLDED, 0.)
        layers = floor((GROUND_BASE_Z + envelope.zmax) / self.resolution) + 1
        return (self.grid[:, :, :layers] == 0).all(axis=2)

    def _box_indices(self, xmin, xmax, ymin, ymax, zmin, zmax):
        lo = np.floor((np.array([xmin, ymin, zmin])-self.origin)/self.resolution).astype(int)
        hi = np.floor((np.array([xmax, ymax, zmax])-self.origin)/self.resolution).astype(int) + 1
        return np.clip(lo, 0, self.shape), np.clip(hi, 0, self.shape)

    def box_occupied(self, xmin, xmax, ymin, ymax, zmin, zmax):
        """Check unknown and occupied cells. Flat floor contact permits roundoff at zero."""
        bx0, bx1, by0, by1 = self.bounds
        if xmin < bx0 or xmax > bx1 or ymin < by0 or ymax > by1 or zmin < -1e-8 or zmax > self.ceiling:
            return True
        if self._prefix is None:
            sums = np.pad(self.grid != 0, ((1, 0),)*3)
            for axis in range(3):
                sums = sums.cumsum(axis=axis, dtype=np.int32)
            self._prefix = sums
        scale = self._scale
        x = max(0, floor((xmin-bx0)*scale))
        y = max(0, floor((ymin-by0)*scale))
        z = max(0, floor(zmin*scale))
        i = min(self.shape[0], floor((xmax-bx0)*scale)+1)
        j = min(self.shape[1], floor((ymax-by0)*scale)+1)
        k = min(self.shape[2], floor(zmax*scale)+1)
        p = self._prefix
        return bool(p[i,j,k] - p[x,j,k] - p[i,y,k] - p[i,j,z]
                    + p[x,y,k] + p[x,j,z] + p[i,y,z] - p[x,y,z])

    def seed_body(self, x, y, root_world_z, yaw, alpha):
        """The robot occupies its current pose. Record only its component envelope cells."""
        changed = False
        _, parts = _footprint(alpha, yaw)
        for box in parts:
            lo, hi = self._box_indices(x+box.xmin, x+box.xmax, y+box.ymin, y+box.ymax,
                                       root_world_z+box.zmin, root_world_z+box.zmax)
            region = self.grid[tuple(slice(a, b) for a, b in zip(lo, hi))]
            if (region < 0).any():
                region[region < 0] = 0
                changed = True
        if changed:
            self.version += 1
            self._prefix = None
            self._esdf = None

    def update(self, depth, K, optical_origin_world, optical_to_world, near=.10, far=6.):
        """Fuse optical-Z, treating NaN/invalid as unknown and ideal +Inf as clear to far.

        Rays stop at the first echo. Only the flat z=0 floor is excluded from
        occupied endpoints. In this static simulation an occupied voxel stays occupied.
        """
        depth = np.asarray(depth)
        K = np.asarray(K, dtype=float).reshape(3, 3)
        origin = np.asarray(optical_origin_world, dtype=float)
        if depth.ndim != 2 or min(K[0,0], K[1,1], near) <= 0 or far <= near:
            raise ValueError('Invalid depth image, intrinsics or clipping distances')
        valid = ((depth >= near) & (depth <= far)) | np.isposinf(depth)
        if not valid.any():
            return False
        rays = _rays(depth.shape, K[0,0], K[1,1], K[0,2], K[1,2])[valid] @ np.asarray(optical_to_world).T
        measured = depth[valid]
        limits = np.minimum(measured, far)
        # Sample along each individual ray. Hit endpoints are integrated separately;
        # grazing cells missed by the free-space sampling remain unknown.
        stride = self.resolution / (2*np.max(np.linalg.norm(rays, axis=1)))
        stride = max(stride, .0001)
        clear_indices = []
        for depth_z in np.arange(near, far, stride):
            visible = limits > depth_z
            if not visible.any():
                break
            coordinates = origin + depth_z*rays[visible]
            clear_indices.append(self._flat_indices(coordinates))
        hit_rays = np.isfinite(measured)
        contacts = origin + measured[hit_rays, None]*rays[hit_rays]
        above_floor = contacts[:, 2] > 1e-5
        # A voxel renderer reports its entry face. Move a fraction of a millimetre
        # inside along the ray to choose the correct cell despite float32 rounding.
        contacts = contacts[above_floor] + 1e-5*rays[hit_rays][above_floor]
        hit = self._flat_indices(contacts)
        cells = self.grid.ravel()
        change = False
        if clear_indices:
            free = np.concatenate(clear_indices)
            new_free = free[cells[free] == -1]
            if new_free.size:
                cells[new_free] = 0
                change = True
        if hit.size and (cells[hit] != 1).any():
            cells[hit] = 1
            change = True
        if change:
            self._prefix = None
            self._esdf = None
            self.version += 1
        return change

    def _flat_indices(self, xyz):
        cell = np.floor((xyz-self.origin)/self.resolution).astype(np.int32)
        valid = np.all((cell >= 0) & (cell < self.shape), axis=1)
        i, j, k = cell[valid].T
        return (i*self.shape[1]+j)*self.shape[2]+k
