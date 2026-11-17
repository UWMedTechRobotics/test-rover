import math

import numpy as np
import pytest

from truck_sim.config_tools import rotation_from_rpy
from truck_sim.sensor_models import (Bno055Errors, GaussMarkov, homogeneous, lidar_to_base_pose,
                                     quat_from_matrix, quat_from_rpy, relative_errors,
                                     yaw_of_matrix)

BNO = dict(gyro_bias_initial_stddev=0.005, gyro_bias_drift_stddev=0.002,
           gyro_bias_correlation_time=100.0, heading_offset_deg=1.0, heading_drift_stddev_deg=1.5,
           heading_correlation_time=20.0, orientation_noise_deg=0.2)


def test_gauss_markov_reaches_its_stddev():
    gm = GaussMarkov(0.5, 1.0, np.random.default_rng(1))
    samples = [float(gm.step(0.1)[0]) for _ in range(40000)]
    assert np.std(samples[1000:]) == pytest.approx(0.5, rel=0.1)


def test_bno055_heading_error_is_bounded_and_biased():
    errors = Bno055Errors(BNO, np.random.default_rng(3))
    yaws = [errors.step(0.01)[1][2] for _ in range(60000)]  # 10 simulated minutes at 100 Hz
    assert np.mean(np.degrees(yaws)) == pytest.approx(1.0, abs=1.5)  # offset +/- slow wander
    assert np.max(np.abs(np.degrees(yaws))) < 1.0 + 6 * 1.5        # bounded, no runaway drift


def test_bno055_gyro_bias_has_offset_and_drift():
    errors = Bno055Errors(BNO, np.random.default_rng(4))
    first = errors.step(0.01)[0].copy()
    for _ in range(20000):
        last = errors.step(0.01)[0]
    assert np.all(np.abs(first) < 0.03) and not np.allclose(first, last)


def test_quaternion_round_trip():
    q = quat_from_rpy(0.1, -0.2, 1.3)
    assert np.allclose(np.abs(quat_from_matrix(rotation_from_rpy(0.1, -0.2, 1.3))), np.abs(q))


def test_lidar_pose_is_moved_to_base_link():
    # LiDAR 0.16 m ahead of base_link; the truck turns 90 deg left on the spot about base_link:
    # the LiDAR itself moves to (-0.16, 0.16) in its own start frame.
    base_T_lidar = homogeneous(np.eye(3), [0.16, 0.0, 0.1235])
    lidar_motion = homogeneous(rotation_from_rpy(0, 0, math.pi / 2), [-0.16, 0.16, 0.0])
    pose = lidar_to_base_pose(lidar_motion, base_T_lidar)
    assert np.allclose(pose[:3, 3], 0.0, atol=1e-9) and yaw_of_matrix(pose) == pytest.approx(math.pi / 2)


def test_relative_errors_ignore_start_offset():
    truth = [(5.0, 5.0, 1.0), (5.0 + math.cos(1.0), 5.0 + math.sin(1.0), 1.0)]
    estimate = [(0.0, 0.0, 0.0), (1.1, 0.0, 0.05)]
    errors = relative_errors(truth, estimate)
    assert errors[0] == (0.0, 0.0)
    assert errors[1][0] == pytest.approx(0.1) and errors[1][1] == pytest.approx(0.05)


def test_above_floor_drops_ground_returns():
    import numpy as np
    from truck_sim.config_tools import rotation_from_rpy
    from truck_sim.sensor_models import above_floor, homogeneous
    base_T_lidar = homogeneous(rotation_from_rpy(0, 0, 0), np.array([0.16, 0, 0.1235]))
    # lidar_link z = -0.1235 is the floor; -0.0835 is 4 cm up; 0.1 is a wall return.
    xyz = np.array([[1, 0, -0.1235], [2, 1, -0.10], [1, 0, -0.0735], [3, 0, 0.1]])
    kept = above_floor(xyz, base_T_lidar, 0.04)
    assert kept.tolist() == [[1, 0, -0.0735], [3, 0, 0.1]]
    # Tilted 10 deg down: a floor point 1 m ahead is still recognised as floor.
    tilted = homogeneous(rotation_from_rpy(0, np.radians(10), 0), np.array([0.16, 0, 0.1235]))
    floor_base = np.array([1.16, 0.0, 0.0])
    floor_lidar = np.linalg.inv(tilted) @ np.append(floor_base, 1.0)
    assert len(above_floor(floor_lidar[None, :3], tilted, 0.04)) == 0
