"""Approaching-obstacle detection (cmd_gate): moving obstacles stop, static ones do not."""
import math

import numpy as np

from truck_sim.core import approaching_obstacle, footprint_distance, sector_minima

FOOT = (-0.04, 0.23, 0.09)
LIDAR = (0.16, 0.0, 0.0)
FOV = math.radians(70)


def box(cx, cy, half=0.15, n=12):
    """Points on the outline of a square box (base_link or world, as given)."""
    t = np.linspace(-half, half, n)
    return np.vstack([np.column_stack([cx + t, np.full(n, cy - half)]), np.column_stack([cx + t, np.full(n, cy + half)]),
                      np.column_stack([np.full(n, cx - half), cy + t]), np.column_stack([np.full(n, cx + half), cy + t])])


def to_base(world_xy, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    d = world_xy - [x, y]
    return np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]])


def test_footprint_distance_and_sectors():
    assert np.allclose(footprint_distance([[0.1, 0.0], [0.33, 0.0], [0.1, 0.29]], FOOT), [0.0, 0.1, 0.2])
    m = sector_minima([[0.73, 0.0]], FOOT, 1.0)
    assert np.isfinite(m).sum() == 1 and abs(min(m) - 0.5) < 1e-9


def test_static_box_while_driving_forward_and_turning_is_not_an_approach():
    world = box(1.2, 0.5)
    for v, w in ((0.3, 0.0), (0.3, 0.6), (0.15, -0.4)):
        p0 = (0.0, 0.0, 0.0)
        p1 = (v * 0.1 * math.cos(w * 0.05), v * 0.1 * math.sin(w * 0.05), w * 0.1)
        hit, closing, *_ = approaching_obstacle(to_base(world, p0), p0, to_base(world, p1), p1, 0.1,
                                                FOOT, LIDAR, FOV)
        assert not hit and closing < 0.05, (v, w, closing)


def test_walker_from_the_side_is_detected():
    p0 = p1 = (0.0, 0.0, 0.0)
    before, after = box(0.6, 0.9), box(0.6, 0.78)  # 1.2 m/s towards the truck's path
    hit, closing, ttc, dist = approaching_obstacle(before, p0, after, p1, 0.1, FOOT, LIDAR, FOV)
    assert hit and 0.8 < closing < 1.4 and ttc < 1.0  # sector quantisation under-reads a little


def test_walker_seen_while_truck_drives_is_detected():
    p0, p1 = (0.0, 0.0, 0.0), (0.03, 0.0, 0.0)
    w0, w1 = box(0.9, 0.85), box(0.9, 0.73)
    hit, closing, *_ = approaching_obstacle(to_base(w0, p0), p0, to_base(w1, p1), p1, 0.1, FOOT, LIDAR, FOV)
    assert hit and closing > 0.9


def test_slow_or_far_motion_is_ignored():
    p = (0.0, 0.0, 0.0)
    assert not approaching_obstacle(box(0.6, 0.9), p, box(0.6, 0.88), p, 0.1, FOOT, LIDAR, FOV)[0]   # 0.2 m/s
    assert not approaching_obstacle(box(2.5, 0.0), p, box(2.38, 0.0), p, 0.1, FOOT, LIDAR, FOV)[0]   # 2 m away


def test_obstacle_entering_the_field_of_view_is_not_an_approach():
    # Truck turns left 0.1 rad: a box at the left edge of the view becomes visible.
    p0, p1 = (0.0, 0.0, 0.0), (0.0, 0.0, 0.1)
    world = box(0.2, 0.75)
    b0, b1 = to_base(world, p0), to_base(world, p1)
    from truck_sim.core import in_fov
    b0 = b0[in_fov(b0, LIDAR, FOV, 30)]
    b1 = b1[in_fov(b1, LIDAR, FOV, 30)]
    assert not approaching_obstacle(b0, p0, b1, p1, 0.1, FOOT, LIDAR, FOV)[0]


def test_odometry_jump_or_implausible_speed_is_ignored():
    p0 = (0.0, 0.0, 0.0)
    world = box(1.0, 0.5)
    jumped = (0.3, 0.0, 0.0)  # 3 m/s in one scan: localization jump, not real motion
    # the box did not move and the points did not change, but the pose jumped 0.3 m
    assert not approaching_obstacle(to_base(world, p0), p0, to_base(world, p0), jumped, 0.1, FOOT, LIDAR, FOV)[0]
    # 6 m/s closing (0.6 m in one scan) is treated as a glitch
    assert not approaching_obstacle(box(1.2, 0.0), p0, box(0.6, 0.0), p0, 0.1, FOOT, LIDAR, FOV)[0]
