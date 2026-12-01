import math
import os

import numpy as np
import pytest

from truck_sim.config_tools import (bridge_entries, keep_mask, lidar_mount, load_config, obstacle_sdf,
                                    rotation_from_rpy, scaled_min_points, self_filter_box)

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'truck.yaml')


@pytest.fixture
def cfg():
    return load_config(CONFIG)


def test_defaults_match_the_spec(cfg):
    assert cfg['lidar']['samples'] == [128, 96]
    assert cfg['lidar']['mount']['z'] == pytest.approx(0.105 + 0.037 / 2)
    assert cfg['payload']['total_mass'] == pytest.approx(0.45)


def test_overrides(cfg):
    full = load_config(CONFIG, full_res=True, payload_mass=0.8, lidar_pitch_deg=10)
    assert full['lidar']['samples'] == [256, 192]
    assert full['payload']['total_mass'] == 0.8
    assert full['lidar']['mount']['pitch_deg'] == 10
    assert cfg['lidar']['samples'] == [128, 96]  # the file itself is untouched


def test_full_res_matches_the_d1r_spec(cfg):
    lidar = cfg['lidar']
    for samples, fov, spacing in zip(lidar['samples_full_res'],
                                     (lidar['horizontal_fov_deg'], lidar['vertical_fov_deg']),
                                     (0.55, 0.52)):
        assert (fov[1] - fov[0]) / (samples - 1) == pytest.approx(spacing, abs=0.005)
    assert lidar['update_rate'] == 10.0


def test_min_points_scale_with_the_rays(cfg):
    assert scaled_min_points(80, cfg) == 20  # 128x96 has a quarter of the rays
    assert scaled_min_points(80, load_config(CONFIG, full_res=True)) == 80


def test_imu_bridge_topics_follow_the_config(cfg):
    static = [{'ros_topic_name': '/clock'}]
    topics = {e['ros_topic_name']: e for e in bridge_entries(cfg, static)}
    assert topics['/bno055/imu_sim']['ros_type_name'] == 'sensor_msgs/msg/Imu'
    assert topics['/bno055/mag_sim']['gz_type_name'] == 'gz.msgs.Magnetometer'
    assert '/lidar/imu' in topics and '/clock' in topics


def test_lidar_imu_can_be_disabled():
    off = load_config(CONFIG, lidar_imu=False)
    assert off['lidar_imu']['enabled'] is False
    assert '/lidar/imu' not in {e['ros_topic_name'] for e in bridge_entries(off, [])}


def test_positive_pitch_tilts_the_forward_axis_down():
    forward = rotation_from_rpy(0, math.radians(30), 0) @ np.array([1.0, 0, 0])
    assert forward[2] == pytest.approx(-0.5)


def test_auto_box_covers_body_wheels_and_lidar(cfg):
    lo, hi = self_filter_box(cfg)
    assert lo[0] < -cfg['wheels']['radius'] and hi[0] > 0.19 + 0.027  # rear wheel .. front wheel
    assert hi[1] > 0.0675 + 0.027 * 0.5 + 0.0085 * math.cos(math.radians(30))  # wheel at full lock
    assert hi[1] > 0.0675 + 0.0085 + 3 * cfg['lidar']['noise_stddev']        # noise allowance
    assert hi[2] > 0.1235 + 0.037 / 2                                 # top of the LiDAR


def test_explicit_box_wins(cfg):
    cfg['self_filter']['box_min'] = [-1, -1, -1]
    cfg['self_filter']['box_max'] = [1, 1, 1]
    lo, hi = self_filter_box(cfg)
    assert lo.tolist() == [-1, -1, -1] and hi.tolist() == [1, 1, 1]


def test_mask_removes_self_hits_keeps_world_and_drops_no_returns(cfg):
    t, rot = lidar_mount(cfg)
    lo, hi = self_filter_box(cfg)
    roof_ahead = [0.03, 0.0, -0.019]            # cab roof just in front of the sensor
    front_wheel = [0.03, 0.07, -0.07]
    ground_ahead = [0.5, 0.0, -0.1235]          # ground 0.66 m ahead of base_link
    obstacle = [1.0, 0.2, 0.0]
    no_return = [np.inf, np.inf, np.inf]
    keep = keep_mask(np.array([roof_ahead, front_wheel, ground_ahead, obstacle, no_return]),
                     t, rot, lo, hi)
    assert keep.tolist() == [False, False, True, True, False]


def test_mask_uses_the_pitched_mount(cfg):
    cfg['lidar']['mount']['pitch_deg'] = 45.0
    t, rot = lidar_mount(cfg)
    lo, hi = self_filter_box(cfg)
    # 0.06 m along the pitched optical axis lands 0.04 m forward, 0.04 m lower: on the hood.
    keep = keep_mask(np.array([[0.06, 0.0, 0.0], [1.0, 0.0, 0.0]]), t, rot, lo, hi)
    assert keep.tolist() == [False, True]


def test_obstacles_stand_on_the_ground():
    assert '<pose>1 0 0.1 0 0 0.0</pose>' in obstacle_sdf(
        {'name': 'b', 'type': 'box', 'x': 1, 'y': 0, 'size': [0.2, 0.2, 0.2]})
    assert '<cone>' in obstacle_sdf(
        {'name': 'c', 'type': 'cone', 'x': 1, 'y': 0, 'radius': 0.1, 'height': 0.3})
