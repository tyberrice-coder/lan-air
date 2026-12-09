"""Cross-checks against the original compiled Noetic search library."""
from math import isclose

import pytest

from tabv_rviz.model import Config, FOLDED, Sample, load_world
from tabv_rviz.tabv_search import (
    AirPiece, ZERO, _piece_cost, estimate_heuristic, flight_potential, search_pieces, state_transit,
)


def test_noetic_constant_input_oracle():
    p, v = state_transit((.3, -.4, .15), (.7, -.2, .1), (-.4, .9, 1.2), .6)
    assert p + v == pytest.approx((.648, -.358, .426, .46, .34, .82), abs=2e-12)


@pytest.mark.parametrize('goal,velocity,expected_cost,expected_t', [
    ((1.7, .3, .65), (-.1, .25, 0.), 41.611832348082245, 1.6065687411314455),
    ((10.3, -.4, .15), ZERO, 162.61063012499997, 8.),
])
def test_noetic_optimal_control_quartic_oracle(goal, velocity, expected_cost, expected_t):
    result = estimate_heuristic((.3, -.4, .15), (.7, -.2, .1), goal, velocity, 10., 2.5)
    assert result == pytest.approx((expected_cost, expected_t), rel=1e-9)


def test_original_height_penalty_does_not_accumulate_with_voxel_count():
    cfg = Config()
    assert cfg.time_weight == 10.
    assert (cfg.tabv_flying_cost_base, cfg.tabv_flying_cost, cfg.tabv_barrier_max) == (10., 20., 2.)
    assert not hasattr(cfg, 'flight_penalty') and not hasattr(cfg, 'cruise_height')
    potential = 0.
    g = 0.
    for z, duration in [(.3, .4), (.6, 1.), (.6, 1.), (0., .4)]:
        new_potential = flight_potential(z, cfg.tabv_flying_cost_base, cfg.tabv_flying_cost,
                                        cfg.tabv_barrier_max, z > 0.)
        g = g + cfg.time_weight * duration - potential + new_potential
        potential = new_potential
    assert isclose(g, 28.)


def test_search_charges_only_upstream_effort_and_clock_per_flight_edge():
    # p(t) = origin + (.2, -.1, .3) * t^2, hence a = (.4, -.2, .6).
    tau = .6
    expected = (.4**2 + .2**2 + .6**2 + 10.) * tau
    for z in (.30, 1.15):
        piece = AirPiece((0., 0., z), ZERO, (.2, -.1, .3), ZERO, tau, 0., 0., 'lattice', 12)
        assert _piece_cost(piece, Config()) == pytest.approx(expected)


def test_hybrid_graph_retains_velocity_between_air_edges():
    world, start, goal = load_world('gate_wall')

    def pose(xy_yaw):
        return Sample(*xy_yaw[:2], 0., xy_yaw[2], FOLDED, 'GROUND', 0.)
    stats = {}
    pieces = search_pieces(world, pose(start), pose(goal), Config(), stats)
    air = [p for p in pieces if isinstance(p, AirPiece)]
    assert stats['air_lattice_edges'] >= 1 and stats['shot_edges'] >= 1
    assert air[0].origin[2] == pytest.approx(Config().trigger_height)
    assert air[0].velocity == pytest.approx(ZERO)
    assert any(max(map(abs, p.velocity)) > .01 for p in air[1:])
    for before, after in zip(air, air[1:]):
        p_end, v_end = before.state(before.duration)
        assert p_end == pytest.approx(after.origin)
        assert v_end == pytest.approx(after.velocity)
    landing, velocity = air[-1].state(air[-1].duration)
    assert landing[2] == pytest.approx(Config().trigger_height)
    assert velocity == pytest.approx(ZERO, abs=1e-8)
