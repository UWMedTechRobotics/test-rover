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


def test_dubins_lengths():
    from truck_sim.click_geometry import dubins_length
    assert dubins_length((0, 0, 0), (2, 0, 0), 0.4) == pytest.approx(2.0)
    # Half circle to the left: pi * R.
    assert dubins_length((0, 0, 0), (0, 0.8, math.pi), 0.4) == pytest.approx(math.pi * 0.4)
    # Quarter circle to the right.
    assert dubins_length((0, 0, 0), (0.4, -0.4, -math.pi / 2), 0.4) == pytest.approx(math.pi * 0.2)
    # Never shorter than the straight line.
    for goal in [(1, 1, 0.3), (-1, 0.2, 2.0), (0.3, -0.1, -3.0)]:
        assert dubins_length((0, 0, 0), goal, 0.4) >= math.hypot(goal[0], goal[1]) - 1e-9


def test_best_arrival_heading_avoids_loops_and_obstacles():
    from truck_sim.click_geometry import best_arrival_heading, dubins_length
    start = (0.0, 0.0, 0.0)
    # Straight ahead: arrive facing straight ahead.
    assert best_arrival_heading(start, (2.0, 0.0), 0.4) == pytest.approx(0.0, abs=0.1)
    # Goal 1 m to the left and ahead: the chosen heading is no longer than "face the goal".
    yaw = best_arrival_heading(start, (1.0, 1.0), 0.4)
    assert dubins_length(start, (1.0, 1.0, yaw), 0.4) <= dubins_length(
        start, (1.0, 1.0, math.pi / 4), 0.4) + 1e-9
    # Goal behind: facing back toward the start (the old choice) is much longer than the best.
    behind = best_arrival_heading(start, (-1.0, 0.0), 0.4)
    assert dubins_length(start, (-1.0, 0.0, behind), 0.4) < dubins_length(
        start, (-1.0, 0.0, math.pi), 0.4)
    # An obstacle right in front of the goal at the best heading forces another heading.
    g = grid(width=60, height=60, res=0.05, origin=(0.0, -1.5))
    g['data'][int((0.0 + 1.5) / 0.05) * 60 + int(2.2 / 0.05)] = 100   # (2.2, 0.0)
    fp = (-0.03, 0.22, 0.08)
    yaw = best_arrival_heading(start, (2.0, 0.0), 0.4, g, fp)
    assert abs(yaw) > 0.3


def test_path_cost_weights_reverse():
    from types import SimpleNamespace as NS
    from truck_sim.click_geometry import path_cost

    def pose(x, yaw):
        return NS(pose=NS(position=NS(x=x, y=0.0),
                          orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))
    forward = [pose(0.0, 0.0), pose(1.0, 0.0)]
    backward = [pose(1.0, 0.0), pose(0.0, 0.0)]  # facing +x, moving -x
    assert path_cost(forward) == pytest.approx(1.0)
    assert path_cost(backward) == pytest.approx(2.0)
