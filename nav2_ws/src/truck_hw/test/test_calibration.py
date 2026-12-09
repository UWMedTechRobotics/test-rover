"""Calibration math (truck_hw.calibration): plain numpy, so these run in CI."""
import math

import numpy as np
import pytest

from truck_hw.calibration import (OPTICAL_FROM_BODY, CameraModel, Mount, fit_plane, rigid_fit,
                                  rotation_from_rpy, rpy_from_rotation)


def test_rpy_round_trip():
    for rpy in [(0.1, -0.2, 0.3), (-1.0, 0.5, 2.5), (0.0, 0.0, 0.0)]:
        assert rpy_from_rotation(rotation_from_rpy(*rpy)) == pytest.approx(rpy)


def test_rpy_matches_rep103_signs():
    # yaw +90 deg: forward (X) turns to the left (Y)
    assert rotation_from_rpy(0, 0, math.pi / 2) @ [1, 0, 0] == pytest.approx([0, 1, 0])
    # pitch positive tilts the nose DOWN: forward gets a negative Z
    assert (rotation_from_rpy(0, 0.1, 0) @ [1, 0, 0])[2] < 0


def test_optical_axes():
    # body forward is optical Z, body left is optical -X, body up is optical -Y
    assert OPTICAL_FROM_BODY @ [1, 0, 0] == pytest.approx([0, 0, 1])
    assert OPTICAL_FROM_BODY @ [0, 1, 0] == pytest.approx([-1, 0, 0])
    assert OPTICAL_FROM_BODY @ [0, 0, 1] == pytest.approx([0, -1, 0])


def test_straight_mount_looks_forward():
    r, t = Mount(x=0.05, z=0.1).optical_to_parent()
    assert r @ [0, 0, 2.0] + t == pytest.approx([2.05, 0, 0.1])   # 2 m along the optical axis


def test_static_tf_args():
    args = Mount(x=0.1, yaw_deg=90).static_tf_args('lidar_link', 'camera_link')
    assert args[:2] == ['--x', '0.100000']
    assert args[args.index('--yaw') + 1] == f'{math.pi / 2:.6f}'
    assert args[-4:] == ['--frame-id', 'lidar_link', '--child-frame-id', 'camera_link']


def _camera(d=(0, 0, 0, 0, 0)):
    return CameraModel.from_ros_yaml({
        'image_width': 1280, 'image_height': 720,
        'camera_matrix': {'rows': 3, 'cols': 3, 'data': [500, 0, 640, 0, 500, 360, 0, 0, 1]},
        'distortion_model': 'plumb_bob', 'distortion_coefficients': {'rows': 1, 'cols': 5, 'data': list(d)}})


def test_projection_centre_edges_and_behind():
    uv, ok = _camera().project(np.array([[0, 0, 2], [1, 0, 2], [0, 0, -1], [10, 0, 1]]))
    assert uv[0] == pytest.approx([640, 360])
    assert uv[1] == pytest.approx([890, 360])        # 500 px * 1/2
    assert ok.tolist() == [True, True, False, False]


def test_barrel_distortion_pulls_points_in():
    uv, _ = _camera(d=(-0.3, 0.1, 0, 0, 0)).project(np.array([[1, 0, 2]]))
    assert 640 < uv[0, 0] < 890


def test_scaled_intrinsics():
    small = _camera().scaled(640, 360)
    assert small.k[0, 0] == pytest.approx(250) and small.k[1, 2] == pytest.approx(180)


def test_rigid_fit_recovers_a_transform():
    rng = np.random.default_rng(1)
    r = rotation_from_rpy(0.05, -0.1, 0.2)
    t = np.array([0.1, -0.02, 0.07])
    src = rng.uniform([-1, -0.5, 1], [1, 0.5, 4], (10, 3))
    dst = src @ r.T + t + rng.normal(0, 0.005, (10, 3))
    r2, t2, rms = rigid_fit(src, dst)
    assert np.abs(r2 - r).max() < 0.01 and np.abs(t2 - t).max() < 0.02 and rms < 0.01


def test_rigid_fit_needs_three_points():
    with pytest.raises(ValueError):
        rigid_fit(np.zeros((2, 3)), np.zeros((2, 3)))


def test_plane_fit_ignores_clutter():
    rng = np.random.default_rng(2)
    board = np.c_[np.full(300, 2.0), rng.uniform(-0.3, 0.3, 300), rng.uniform(0, 0.4, 300)]
    clutter = rng.uniform([1.5, -0.6, -0.2], [2.6, 0.6, 0.6], (60, 3))
    n, c, inliers = fit_plane(np.r_[board, clutter], tolerance=0.02)
    assert abs(abs(n[0]) - 1) < 1e-3 and abs(abs(c) - 2.0) < 1e-3
    assert inliers[:300].all() and inliers[300:].mean() < 0.2


def test_launch_optical_tf_matches_the_math():
    # real.launch.py publishes camera_link -> camera_optical_frame as roll -90, yaw -90
    assert Mount(roll_deg=-90, yaw_deg=-90).rotation == pytest.approx(OPTICAL_FROM_BODY.T)


def test_shipped_intrinsics_load():
    import os
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'camera_intrinsics.yaml')
    cam = CameraModel.from_ros_yaml(yaml.safe_load(open(path)))
    assert (cam.width, cam.height) == (1280, 720) and cam.k[0, 2] == 640


def test_mount_round_trips_through_the_optical_transform():
    m = Mount(0.05, -0.02, 0.11, 1.0, 6.0, -3.0)
    back = Mount.from_optical(*m.optical_to_parent())
    assert list(vars(back).values()) == pytest.approx(list(vars(m).values()))
