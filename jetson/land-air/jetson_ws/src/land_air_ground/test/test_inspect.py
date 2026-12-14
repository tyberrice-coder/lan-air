from pathlib import Path

import pytest

from land_air_ground.inspect_map import candidates, region
from land_air_ground.ground_map import GroundMap


def test_inspect_can_find_flat_fixture():
    path = Path(__file__).parent / 'data/liboctomap_flat_room.bt'
    assert 0. in candidates(path)
    grid = GroundMap.load(path, 0., .38, .43)
    area, x, y = region(grid)
    assert area == pytest.approx(grid.safe.sum() * .01)
    assert grid.clear_segment((x, y), (x, y))
