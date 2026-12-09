"""TABV's captured PCL cloud, its occupancy grid and query functions (metres)."""
from functools import cached_property, lru_cache
from math import floor
from pathlib import Path

import numpy as np


def sample_distance_field(grid, origin, resolution, xyz):
    """Trilinear signed distance and spatial gradient on a voxel-centred field."""
    idx = np.clip((np.asarray(xyz)-origin)/resolution-.5, 0., np.maximum(0.,np.array(grid.shape)-1.000001))
    i,j,k = np.floor(idx).astype(int)
    u,v,w = idx-(i,j,k)
    val = dx = dy = dz = 0.
    for a, wa in enumerate((1-u, u)):
        for b, wb in enumerate((1-v, v)):
            for c, wc in enumerate((1-w, w)):
                q = grid[min(i+a,grid.shape[0]-1), min(j+b,grid.shape[1]-1), min(k+c,grid.shape[2]-1)]
                val += q*wa*wb*wc
                dx += q*(2*a-1)*wb*wc
                dy += q*(2*b-1)*wa*wc
                dz += q*(2*c-1)*wa*wb
    return float(val), (dx/resolution, dy/resolution, dz/resolution)


class TabvVoxels:
    origin = (-10., -10., -.1)  # sdf_map/ground_height in kino_algorithm.xml
    resolution = .1
    ceiling = 2.4  # kino_algorithm.xml: sdf_map/virtual_ceil_height
    shape = (200, 200, 50)

    def __init__(self, source):
        with np.load(source, allow_pickle=False) as asset:
            self.raw = asset['raw'].tobytes()
            self.point_step = int(asset['point_step'])
            self.frame = str(asset['frame'])
        if self.point_step < 12 or len(self.raw) % self.point_step or self.frame != 'world':
            raise ValueError('Invalid TABV PointXYZ snapshot')
        self.xyz = np.ndarray((len(self.raw)//self.point_step, 3), dtype='<f4',
                              buffer=self.raw, strides=(self.point_step, 4))
        cells = np.floor((self.xyz.astype(float) - self.origin) / self.resolution).astype(int)
        cells = cells[((cells >= 0) & (cells < self.shape)).all(axis=1)]
        self.occupied = np.zeros(self.shape, dtype=bool)
        self.occupied[tuple(cells.T)] = True
        self.height = np.maximum(0., self.origin[2] + ((np.arange(self.shape[2]) + 1)
                                 * self.occupied).max(axis=2) * self.resolution)
        # A summed-volume table makes a body box query independent of cloud size.
        self._prefix = np.pad(self.occupied, ((1, 0),)*3)
        for axis in range(3):
            self._prefix = self._prefix.cumsum(axis=axis, dtype=np.int32)

    def box_occupied(self, x0, x1, y0, y1, z0, z1):
        i = max(0, floor((x0+10.)*10))
        j = max(0, floor((y0+10.)*10))
        k = max(0, floor((z0-self.origin[2])*10))
        a = min(200, floor((x1+10.)*10)+1)
        b = min(200, floor((y1+10.)*10)+1)
        c = min(50, floor((z1-self.origin[2])*10)+1)
        if i >= a or j >= b or k >= c:
            return False
        p = self._prefix
        return (p[a,b,c] - p[i,b,c] - p[a,j,c] - p[a,b,k] +
                p[i,j,c] + p[i,b,k] + p[a,j,k] - p[i,j,k]) > 0

    @cached_property
    def _signed_distance(self):
        from scipy.ndimage import distance_transform_edt
        outside = distance_transform_edt(~self.occupied)
        inside = distance_transform_edt(self.occupied)
        return ((outside - inside) * self.resolution).astype(np.float32)

    def distance_gradient(self, x, y, z):
        """Trilinear ESDF and its analytical spatial gradient at map coordinates."""
        return sample_distance_field(self._signed_distance, self.origin, self.resolution, (x,y,z))

    def render_depth(self, rays, origin, rotation, near, far, *, distinguish_misses=False):
        """Voxel DDA with optical-Z parametrisation; stop at the first occupied cell."""
        dirs = (rays @ rotation.T).reshape(-1,3)
        cell = np.tile(np.floor((origin-self.origin)/self.resolution).astype(int), (len(dirs),1))
        step = np.sign(dirs).astype(int)
        boundary = self.origin + (cell + (step > 0)) * self.resolution
        moved = np.abs(dirs) > 1e-12
        delta = np.divide(self.resolution, np.abs(dirs), out=np.full_like(dirs,np.inf), where=moved)
        crossing = np.divide(boundary-origin, dirs, out=np.full_like(dirs,np.inf), where=moved)
        floor_depth = np.divide(-origin[2], dirs[:,2], out=np.full(len(dirs),np.inf), where=dirs[:,2] < -1e-12)
        depth = floor_depth.copy()
        t = np.zeros(len(dirs))
        active = np.arange(len(dirs))
        while active.size:
            inside = ((cell[active] >= 0) & (cell[active] < self.shape)).all(axis=1)
            active = active[inside & (t[active] <= np.minimum(depth[active],far))]
            if not active.size:
                break
            hits = self.occupied[tuple(cell[active].T)]
            depth[active[hits]] = t[active[hits]]
            active = active[~hits]
            if not active.size:
                break
            axis = crossing[active].argmin(axis=1)
            t[active] = crossing[active,axis]
            cell[active,axis] += step[active,axis]
            crossing[active,axis] += delta[active,axis]
        from .depth_geometry import range_image
        return range_image(depth, near, far, distinguish_misses).reshape(rays.shape[:2])


@lru_cache(maxsize=2)
def load_tabv_voxels(map_file=''):
    if map_file:
        path = Path(map_file)
    else:
        path = Path(__file__).resolve().parents[1] / 'maps' / 'tabv_forest.npz'
        if not path.is_file():
            from ament_index_python.packages import get_package_share_directory
            path = Path(get_package_share_directory('tabv_rviz'))/'maps'/'tabv_forest.npz'
    return TabvVoxels(path)
