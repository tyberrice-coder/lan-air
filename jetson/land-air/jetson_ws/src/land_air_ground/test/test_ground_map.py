"""Ground planning checks, including an OcTree::writeBinary flat-room fixture."""
from pathlib import Path

import numpy as np
import pytest

from land_air_ground.ground_map import GroundMap, _safe_centers


ROOM = Path(__file__).parent / 'data' / 'liboctomap_flat_room.bt'


def test_real_pruned_room_and_metric_coordinates():
    room = GroundMap.load(ROOM, 0., .25, .4, 4096)
    assert room.origin == pytest.approx((-3.2, -3.2))
    assert room.safe.shape == (64, 64)
    assert room.route((-.87, .12), (.9, -.3)) == [(-.87, .12), (.9, -.3)]
    assert not room.clear_segment((0., .1), (3.12, .1))
    with pytest.raises(ValueError, match='Goal'):
        room.route((0., 0.), (float('nan'), 0.))


def test_invalid_tree_and_limits(tmp_path):
    damaged = tmp_path / 'truncated.bt'
    damaged.write_bytes(ROOM.read_bytes()[:-1])
    with pytest.raises(ValueError, match='Truncated'):
        GroundMap.load(damaged, 0., .1, .3)
    with pytest.raises(ValueError, match='4096 XY cells'):
        GroundMap.load(ROOM, 0., .1, .3, 4095)
    for floor_z, radius, height in ((.5, .1, .2), (0., -.1, .2), (0., .1, 3.3)):
        with pytest.raises(ValueError):
            GroundMap.load(ROOM, floor_z, radius, height)


def _wall_map(path, missing):
    # 12x12 surveyed cells. The defect at x=6 spans the entire room.
    root = {}
    for x in range(12):
        for y in range(12):
            for z in range(3):
                if x == 6 and z == missing:
                    continue
                node = root
                keys = (32768 + x, 32768 + y, 32768 + z)
                for bit in reversed(range(16)):
                    child = sum(((key >> bit) & 1) << axis for axis, key in enumerate(keys))
                    if bit:
                        node = node.setdefault(child, {})
                    else:
                        node[child] = 2 if z == 0 or (x == 6 and z == 2 and missing is None) else 1

    def encode(node):
        word, count, subtrees = 0, 1, []
        for index, value in sorted(node.items()):
            if isinstance(value, dict):
                subtree, size = encode(value)
                subtrees.append(subtree)
                count += size
                value = 3
            else:
                count += 1
            word |= value << (index * 2)
        return word.to_bytes(2, 'little') + b''.join(subtrees), count

    data, size = encode(root)
    header = f'# Octomap OcTree binary file\nid OcTree\nsize {size}\nres 0.1\ndata\n'
    path.write_bytes(header.encode() + data)


@pytest.mark.parametrize('missing', [0, 2, None])
def test_missing_support_unknown_headroom_and_low_wall_block_route(tmp_path, missing):
    path = tmp_path / 'wall.bt'
    _wall_map(path, missing)
    room = GroundMap.load(path, .1, .04, .18)
    start, end = (.25, .45), (.95, .45)
    assert not room.clear_segment(start, end)
    with pytest.raises(ValueError, match='No continuous'):
        room.route(start, end)
    lower = GroundMap.load(path, .1, .04, .08)
    assert lower.clear_segment(start, end) == (missing != 0)


def test_diagonal_detour_and_subcell_shortcuts():
    observed = np.ones((50, 40), bool)
    observed[20:30, 18:26] = False
    room = GroundMap(_safe_centers(observed, 2.1), (-2.5, -2.), .1, 0.)
    start, goal = (-1.81, .13), (1.93, .12)
    route = room.route(start, goal)
    assert route[0] == start and route[-1] == goal
    assert 2 < len(route) < 10
    assert all(room.clear_segment(a, b) for a, b in zip(route, route[1:]))
    assert not room.clear_segment(start, goal)


def test_corner_and_boundary_touches_and_reverse_traversal():
    safe = np.ones((4, 4), bool)
    safe[1, 2] = safe[2, 1] = False
    room = GroundMap(safe, (0., 0.), 1., 0.)
    for a, b in [((1.5, 1.5), (2.5, 2.5)), ((2., .4), (2., 1.8)),
                 ((.5, 2.), (3.5, 2.)), ((1.5, 1.5), (2., 2.))]:
        assert not room.clear_segment(a, b)
        assert not room.clear_segment(b, a)
    assert room.clear_segment((.5, .5), (1.5, 1.5))
    assert len(room.route((1.5, 1.5), (2.5, 2.5))) > 2
