import math

import pytest

from truck_sim.click_geometry import goal_problem, world_to_map


def grid(width=20, height=10, fill=0, res=0.1, origin=(-1.0, -0.5)):
    return dict(origin_x=origin[0], origin_y=origin[1], resolution=res, width=width,
                height=height, data=[fill] * (width * height))


def test_world_to_map_identity_and_rotated_start():
    assert world_to_map(2.0, 0.5) == pytest.approx((2.0, 0.5))
    # Truck started at (1, 1) facing +Y: a point 2 m further along +Y is 2 m ahead in map.
    assert world_to_map(1.0, 3.0, 1.0, 1.0, math.pi / 2) == pytest.approx((2.0, 0.0))
    with pytest.raises(ValueError):
        world_to_map(float('nan'), 0.0)


def test_goal_checks():
    g = grid()
    assert goal_problem(g, 0.0, 0.0) == ''
    assert 'outside' in goal_problem(g, 5.0, 0.0)
    assert 'outside' in goal_problem(g, 0.0, -0.6)
    cell = lambda x, y: (math.floor((y + 0.5) / 0.1)) * 20 + math.floor((x + 1.0) / 0.1)  # noqa: E731
    g['data'][cell(0.55, 0.05)] = 100
    assert 'on an obstacle' in goal_problem(g, 0.55, 0.05)
    assert 'too close' in goal_problem(g, 0.45, 0.05, clearance=0.12)
    assert goal_problem(g, 0.15, 0.05, clearance=0.12) == ''
    g['data'][cell(-0.55, 0.05)] = -1
    assert 'unknown' in goal_problem(g, -0.55, 0.05)
