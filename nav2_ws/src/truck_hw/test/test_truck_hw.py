import copy
import math
import os

import numpy as np
import pytest
import yaml

from truck_hw.actuator import SpeedControl, Steering, Throttle, steering_angle
from truck_hw.config import without_sim_time
from truck_hw.dac import (MockDac, code12, mcp4725_save, mcp4725_write, mcp4728_multi_write,
                          mcp4728_save, open_dac)
from truck_hw.dac_tool import parse
from truck_hw.lidar_adapter import axis_matrix, convert
from truck_hw.remote_sim import RemoteModel

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'truck_hw.yaml')


@pytest.fixture
def cfg():
    with open(CONFIG) as stream:
        return yaml.safe_load(stream)


# --- DAC frames (datasheet layouts) and safety of the config
def test_mcp4728_frame_selects_vdd_reference_and_gain_1():
    # [0 1 0 0 0 DAC1 DAC0 UDAC] [Vref PD1 PD0 Gx D11..D8] [D7..D0]
    assert mcp4728_multi_write({0: 1.0, 1: 0.0}) == [0x40, 0x0F, 0xFF, 0x42, 0x00, 0x00]
    assert mcp4728_multi_write({3: 0.5})[0] == 0x46
    assert mcp4728_save(1, 1.0) == [0x5A, 0x0F, 0xFF]


def test_mcp4725_frames():
    assert mcp4725_write(1.0) == [0x0F, 0xFF]
    assert mcp4725_save(1.0) == [0x60, 0xFF, 0xF0]


@pytest.mark.parametrize('bad', [-0.01, 1.01, float('nan')])
def test_positions_outside_the_supply_are_refused(bad):
    with pytest.raises(ValueError):
        code12(bad)


def test_real_dac_needs_calibration(cfg):
    assert cfg['calibrated'] is False
    with pytest.raises(RuntimeError, match='calibrated'):
        open_dac(cfg['dac'], False)
    assert isinstance(open_dac({'backend': 'mock'}, False), MockDac)


# --- steering
def test_steering_angle_signs():
    assert steering_angle(0.3, 0.3 / 0.4, 0.19, 0.52) == pytest.approx(math.atan(0.19 / 0.4))
    # Same curvature backwards: yaw rate flips with speed, wheel angle does not.
    assert steering_angle(-0.3, -0.3 / 0.4, 0.19, 0.52) == pytest.approx(math.atan(0.19 / 0.4))
    assert steering_angle(0.0, 1.0, 0.19, 0.52) is None
    assert steering_angle(0.1, 9.0, 0.19, 0.52) == 0.52


def test_steering_table_rate_and_limits(cfg):
    s = Steering(cfg['steering'])
    assert s.position == pytest.approx(0.5)
    assert s.target(15) == pytest.approx(0.65)
    assert s.target(90) == pytest.approx(0.80)
    assert s.step(math.radians(30), 0.02) == pytest.approx(0.56)  # 3.0 per s
    assert s.step(None, 0.02) == pytest.approx(0.56)              # hold


@pytest.mark.parametrize('table', [[[0, .5], [30, .8]], [[-30, .2], [0, .6], [30, .5]],
                                   [[-30, 0.0], [0, .5], [30, .8]]])
def test_bad_steering_tables(cfg, table):
    with pytest.raises(ValueError):
        Steering({**cfg['steering'], 'table': table})


def test_reversed_wiring_is_allowed(cfg):
    s = Steering({**cfg['steering'], 'table': [[-30, .8], [0, .5], [30, .2]]})
    assert s.target(30) == pytest.approx(0.2)
    t = Throttle({**cfg['throttle'], 'forward_start': .45, 'forward_full': .2, 'reverse_start': .55,
                  'reverse_full': .8})
    assert t.position(1.0) == pytest.approx(0.2)


# --- throttle
def test_throttle_mapping_never_leaves_limits(cfg):
    t = Throttle(cfg['throttle'])
    assert t.position(0.0) == 0.5
    assert t.position(1e-6) == pytest.approx(0.55, abs=1e-4)
    assert t.position(float('nan')) == 0.5
    for e in np.linspace(-3, 3, 61):
        assert 0.20 <= t.position(float(e)) <= 0.80


def test_throttle_order_is_checked(cfg):
    with pytest.raises(ValueError):
        Throttle({**cfg['throttle'], 'reverse_start': 0.52})
    with pytest.raises(ValueError):
        Throttle({**cfg['throttle'], 'forward_full': 0.9})


def run(t, effort, seconds, dt=0.02):
    return [t.step(effort, dt) for _ in range(round(seconds / dt))]


def test_direct_reverse_waits_at_neutral(cfg):
    t = Throttle(cfg['throttle'])
    run(t, 0.2, 0.2)
    out = run(t, -0.2, 0.6)
    assert all(p == 0.5 and not driving for p, driving in out[:14])
    assert out[-1][0] < 0.45 and out[-1][1]


def test_brake_first_taps_then_reverses(cfg):
    t = Throttle({**cfg['throttle'], 'reverse_mode': 'brake_first'})
    run(t, 0.2, 0.2)
    out = [p for p, _ in run(t, -0.2, 1.4)]
    phases = [out[0]] + [b for a, b in zip(out, out[1:]) if a != b]
    assert len(phases) == 4 and phases[0] == phases[2] == 0.5 and phases[1] < 0.45 and phases[3] < 0.45


def test_stop_during_a_direction_change_is_neutral_at_once(cfg):
    t = Throttle({**cfg['throttle'], 'reverse_mode': 'brake_first'})
    run(t, 0.2, 0.2)
    run(t, -0.2, 0.4)  # in the tap
    assert t.step(0.0, 0.02) == (0.5, False)
    assert t.step(-0.2, 0.02) == (0.5, False)  # starts over from neutral


# --- speed control against a delayed, lagging, mis-modelled truck
def drive(cfg, target, seconds=8.0, odom_delay=0.15, **plant):
    speed, throttle = SpeedControl(cfg['speed_control']), Throttle(cfg['throttle'])
    remote, dt, history, driving = RemoteModel(cfg, **plant), 0.02, [0.0], False
    for i in range(round(seconds / dt)):
        seen = history[max(0, 5 * ((i - round(odom_delay / dt)) // 5))] if i > odom_delay / dt else 0.0
        effort = speed.step(target, seen, dt, driving)
        position, driving = throttle.step(effort, dt)
        history.append(remote.step(0.5, position, dt)[0])
    return np.array(history), speed


@pytest.mark.parametrize('gain,start_error,lag', [(5.5, 0.02, 0.3), (3.0, 0.03, 0.5), (7.0, 0.0, 0.5),
                                                  (5.5, 0.02, 0.15), (7.0, 0.0, 0.15)])
def test_speed_reaches_the_target_without_running_away(cfg, gain, start_error, lag):
    v, speed = drive(cfg, 0.3, gain=gain, start_error=start_error, lag=lag)
    assert speed.fault == ''
    assert v.max() < 0.50
    assert v[-100:].mean() == pytest.approx(0.3, abs=0.06)


def test_reverse_speed(cfg):
    v, speed = drive(cfg, -0.15)
    assert speed.fault == '' and v[-100:].mean() == pytest.approx(-0.15, abs=0.06)


def test_zero_command_is_neutral_immediately(cfg):
    s = SpeedControl(cfg['speed_control'])
    for _ in range(50):
        s.step(0.3, 0.1, 0.02)
    assert s.step(0.0, 0.3, 0.02) == 0.0 and s.integral == 0.0
    assert s.step(float('nan'), 0.3, 0.02) == 0.0


def test_overspeed_latches_until_cleared(cfg):
    s = SpeedControl(cfg['speed_control'])
    assert s.step(0.3, 0.55, 0.02) == 0.0 and s.fault == 'overspeed'
    assert s.step(0.3, 0.0, 0.02) == 0.0
    s.clear_fault()
    assert s.step(0.3, 0.0, 0.02) > 0.0


@pytest.mark.parametrize('target', [0.3, 0.1, -0.15])
def test_stall_latches(cfg, target):
    s = SpeedControl(cfg['speed_control'])
    for _ in range(1500):
        s.step(target, 0.0, 0.02)
    assert s.fault == 'stalled' and s.step(target, 0.0, 0.02) == 0.0


def test_effort_never_exceeds_the_caps(cfg):
    s = SpeedControl(cfg['speed_control'])
    efforts = [s.step(9.0, 0.0, 0.02) for _ in range(100)] + [s.step(-9.0, 0.0, 0.02) for _ in range(90)]
    assert max(efforts) <= cfg['speed_control']['max_forward']
    assert min(efforts) >= -cfg['speed_control']['max_reverse']


# --- LiDAR adapter, tool, sim time
def test_axes():
    assert np.allclose(axis_matrix(['z', '-y', 'x']) @ [1, 2, 3], [3, -2, 1])
    with pytest.raises(ValueError, match='mirror'):
        axis_matrix(['x', '-y', 'z'])
    with pytest.raises(ValueError):
        axis_matrix(['x', 'x', 'z'])


def test_convert_drops_no_returns():
    out = convert([[1, 2, 3], [0, 0, 0], [np.nan, 1, 1]], axis_matrix(['x', 'y', 'z']))
    assert out.tolist() == [[1, 2, 3]] and out.dtype == np.float32


def test_dac_tool_refuses_out_of_limits(cfg):
    limits = {k: cfg[k]['limits'] for k in ('steering', 'throttle')}
    start = {'steering': 0.5, 'throttle': 0.5}
    assert parse('t 0.56', start, limits, 0.5)['throttle'] == 0.56
    assert parse('s-', start, limits, 0.5)['steering'] == pytest.approx(0.495)
    assert parse('n', {'steering': .5, 'throttle': .6}, limits, 0.5)['throttle'] == 0.5
    for bad in ('t 0.9', 's 0', 'x', 't', 't nan', ''):
        with pytest.raises(ValueError):
            parse(bad, start, limits, 0.5)


def test_without_sim_time_reaches_nested_costmaps():
    data = {'a': {'ros__parameters': {'use_sim_time': True, 'x': 1}},
            'local_costmap': {'local_costmap': {'ros__parameters': {'use_sim_time': True}}}}
    before = copy.deepcopy(data)
    out = without_sim_time(data)
    assert 'True' not in str(out) and out['a']['ros__parameters']['x'] == 1 and data == before


# --- ROS 2 Humble adaptation (Orange Pi) -------------------------------------------------------

def test_for_humble_renames_plugins_and_adds_wait():
    import os
    import yaml
    from truck_hw.config import for_humble
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        jazzy = yaml.safe_load(f)
    humble = for_humble(jazzy)
    planner = humble['planner_server']['ros__parameters']
    assert planner['GridBased']['plugin'] == 'nav2_smac_planner/SmacPlannerHybrid'
    assert planner['GridBasedReverse']['plugin'] == 'nav2_smac_planner/SmacPlannerHybrid'
    beh = humble['behavior_server']['ros__parameters']
    assert beh['behavior_plugins'] == ['backup', 'wait']
    assert beh['backup']['plugin'] == 'nav2_behaviors/BackUp'
    assert beh['wait']['plugin'] == 'nav2_behaviors/Wait'
    assert beh['global_frame'] == 'odom'
    ctrl = humble['controller_server']['ros__parameters']
    assert ctrl['progress_checker_plugin'] == 'progress_checker'
    # unchanged names and the input tree
    assert ctrl['FollowPath']['plugin'] == \
        'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
    assert jazzy['planner_server']['ros__parameters']['GridBased']['plugin'] == \
        'nav2_smac_planner::SmacPlannerHybrid'


def test_humble_trees_use_wait_not_sleep():
    import os
    trees = os.path.join(os.path.dirname(__file__), '..', '..', 'truck_sim', 'behavior_trees')
    for name in ('to_pose_humble.xml', 'through_poses_humble.xml'):
        text = open(os.path.join(trees, name)).read()
        assert 'BTCPP_format' not in text and '<Sleep' not in text


def test_bno055_heading_to_yaw():
    import math
    from truck_hw.bno055_i2c import heading_to_yaw, yaw_quaternion
    assert heading_to_yaw(0.0) == 0.0
    assert math.isclose(heading_to_yaw(90.0), -math.pi / 2)        # turned right = negative yaw
    assert math.isclose(heading_to_yaw(270.0), math.pi / 2)        # turned left
    assert math.isclose(heading_to_yaw(359.0), math.radians(1.0))
    x, y, z, w = yaw_quaternion(math.pi / 2)
    assert (x, y) == (0.0, 0.0) and math.isclose(z, w)


def test_ekf_for_humble_expands_diagonal_covariance():
    import os
    import yaml
    from truck_hw.config import ekf_for_humble
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'ekf.yaml')) as f:
        jazzy = yaml.safe_load(f)
    diag = jazzy['ekf_filter_node']['ros__parameters']['process_noise_covariance']
    full = ekf_for_humble(jazzy)['ekf_filter_node']['ros__parameters']['process_noise_covariance']
    assert len(diag) == 15 and len(full) == 225
    assert [full[i * 15 + i] for i in range(15)] == [float(v) for v in diag]
    assert sum(full) == sum(diag)   # zeros off the diagonal


def test_real_footprint_reaches_both_costmaps():
    import os
    import yaml
    from truck_hw.config import with_footprint
    from truck_sim.config_tools import load_config
    from truck_sim.geometry import footprint_polygon, truck_outline
    here = os.path.dirname(__file__)
    cfg = load_config(os.path.join(here, '..', 'config', 'truck_real.yaml'), full_res=True)
    x_min, x_max, hw = truck_outline(cfg)
    # measured 2026-12-01: 0.075 behind / 0.25 ahead of the rear axle, 0.145 wide
    assert (round(x_min, 3), round(x_max, 3), round(hw, 4)) == (-0.075, 0.25, 0.0725)
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        nav2 = with_footprint(yaml.safe_load(f), footprint_polygon(cfg))
    for name in ('local_costmap', 'global_costmap'):
        fp = yaml.safe_load(nav2[name][name]['ros__parameters']['footprint'])
        expected = [[-0.075, -0.0725], [0.25, -0.0725], [0.25, 0.0725], [-0.075, 0.0725]]
        assert all(abs(a - b) < 0.001 for p, q in zip(fp, expected) for a, b in zip(p, q))


def test_min_obstacle_height_only_changes_marking_sources():
    import os
    import yaml
    from truck_hw.config import with_min_obstacle_height
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        nav2 = with_min_obstacle_height(yaml.safe_load(f), 0.07)
    for name in ('local_costmap', 'global_costmap'):
        layer = nav2[name][name]['ros__parameters']['obstacle_layer']
        assert layer['lidar_mark']['min_obstacle_height'] == 0.07
        assert layer['lidar_clear']['min_obstacle_height'] == -0.1   # clearing rays still reach the floor


def test_mcp4728_internal_reference_bits():
    from truck_hw.dac import mcp4728_multi_write, mcp4728_save
    # default (VDD, gain 1): config bits clear, as before
    assert mcp4728_multi_write({1: 1580 / 4095}) == [0x42, 0x06, 0x2C]
    # internal 4.096 V: VREF (0x80) and GAIN (0x10) set, same bytes car_control.py sends
    assert mcp4728_multi_write({1: 1580 / 4095}, internal=True) == [0x42, 0x96, 0x2C]
    assert mcp4728_save(0, 1660 / 4095, internal=True) == [0x58, 0x96, 0x7C]


def test_pi_config_starts_at_the_saved_neutral():
    """dac_tool / pot_driver start at steering centre + throttle neutral: with the Pi config these
    must be exactly the codes car_control.py writes (and saved in the EEPROM): 1660 and 1580."""
    import os
    import yaml
    from truck_hw.dac import code12
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', 'config', 'truck_hw_pi.yaml')) as f:
        cfg = yaml.safe_load(f)
    assert cfg['dac']['reference'] == 'internal'
    centre = next(p for a, p in cfg['steering']['table'] if a == 0.0)
    assert code12(centre) == round(1.66 / 4.096 * 4095) == 1660
    assert code12(cfg['throttle']['neutral']) == round(1.58 / 4.096 * 4095) == 1580
    lo, hi = cfg['throttle']['limits']
    assert code12(lo) == round(0.58 / 4.096 * 4095) and code12(hi) == round(2.93 / 4.096 * 4095)


def test_turning_radius_reaches_planners_and_gate():
    import os
    import yaml
    from truck_hw.config import turning_radius, with_turning_radius
    from truck_sim.config_tools import load_config
    here = os.path.dirname(__file__)
    cfg = load_config(os.path.join(here, '..', 'config', 'truck_real.yaml'), full_res=True)
    r = turning_radius(cfg['wheels']['wheelbase'], cfg['steering']['max_angle_deg'])
    assert r == pytest.approx(1.05 * 0.20 / 0.3640, abs=0.002)        # 20 deg lock -> ~0.58 m
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        nav2 = with_turning_radius(yaml.safe_load(f), r)
    planner = nav2['planner_server']['ros__parameters']
    assert {planner[n]['minimum_turning_radius'] for n in planner['planner_plugins']} == {round(r, 3)}
    assert nav2['truck_cmd_gate']['ros__parameters']['min_turning_radius'] == round(r, 3)


def test_real_gate_overrides():
    import os
    import yaml
    from truck_hw.config import with_gate, with_min_obstacle_height
    from truck_sim.config_tools import load_config
    here = os.path.dirname(__file__)
    cfg = load_config(os.path.join(here, '..', 'config', 'truck_real.yaml'), full_res=True)
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        nav2 = yaml.safe_load(f)
    with_min_obstacle_height(nav2, cfg['costmap']['min_obstacle_height'])
    with_gate(nav2, cfg['gate'])
    gate = nav2['truck_cmd_gate']['ros__parameters']
    assert gate['obstacle_min_height'] == 0.07 and gate['stop_reserve'] == 0.40
    with pytest.raises(KeyError):
        with_gate(nav2, {'no_such_param': 1})


def test_real_inflation_and_approach_overrides():
    import os
    import yaml
    from truck_hw.config import with_gate, with_inflation_radius
    from truck_sim.config_tools import load_config
    from truck_sim.geometry import truck_outline
    here = os.path.dirname(__file__)
    cfg = load_config(os.path.join(here, '..', 'config', 'truck_real.yaml'), full_res=True)
    x_min, x_max, hw = truck_outline(cfg)
    circumscribed = max((x_max ** 2 + hw ** 2) ** 0.5, (x_min ** 2 + hw ** 2) ** 0.5)
    assert cfg['costmap']['inflation_radius'] >= circumscribed + 0.03   # keep a margin
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        nav2 = yaml.safe_load(f)
    with_inflation_radius(nav2, cfg['costmap']['inflation_radius'])
    with_gate(nav2, cfg['gate'])
    for name in ('local_costmap', 'global_costmap'):
        assert nav2[name][name]['ros__parameters']['inflation_layer']['inflation_radius'] == 0.32
    assert nav2['truck_cmd_gate']['ros__parameters']['approach_min_closing_speed'] == 0.9


def _real_mount():
    import os
    from truck_sim.config_tools import load_config, lidar_mount
    cfg = load_config(os.path.join(os.path.dirname(__file__), '..', 'config', 'truck_real.yaml'),
                      full_res=True)
    m = cfg['lidar']['mount']
    rpy = [math.radians(m[k]) for k in ('roll_deg', 'pitch_deg', 'yaw_deg')]
    return cfg, [float(m[k]) for k in 'xyz'], rpy, lidar_mount(cfg)


def test_ground_filter_calibrated_plane_matches_mount_transform():
    import numpy as np
    from truck_hw.ground_filter import calibrated_plane, height_above
    cfg, xyz, rpy, (t, R) = _real_mount()
    plane = calibrated_plane(xyz, rpy)
    # floor points (base z = 0) and points 0.2 m up, expressed in the LiDAR frame
    base = np.array([[x, y, z] for x in (0.5, 1.5, 3.0) for y in (-1.0, 0.0, 1.0) for z in (0.0, 0.2)])
    lidar = (base - t) @ R            # inverse of p_base = R p_lidar + t
    h = height_above(lidar, plane)
    assert np.allclose(h, base[:, 2], atol=1e-6)


def test_ground_filter_follows_a_pitched_floor():
    """Chassis pitched 2 deg nose-down while braking: floor must not become obstacles."""
    import numpy as np
    from truck_hw.ground_filter import calibrated_plane, fit_floor, obstacles, plausible
    cfg, xyz, rpy, _ = _real_mount()
    guess = calibrated_plane(xyz, rpy)
    pitched = calibrated_plane(xyz, [rpy[0], rpy[1] + math.radians(2.0), rpy[2]])
    rng = np.random.default_rng(0)
    x, y = rng.uniform(0.3, 4.0, 20000), rng.uniform(-1.5, 1.5, 20000)
    floor = np.c_[x, y, pitched[0] * x + pitched[1] * y + pitched[2] + rng.normal(0, 0.012, x.size)]
    box = np.c_[rng.uniform(2.0, 2.3, 500), rng.uniform(-0.2, 0.2, 500), rng.uniform(0.09, 0.3, 500)]
    box[:, 2] += pitched[0] * box[:, 0] + pitched[2]            # 9-30 cm above that floor
    cloud = np.vstack([floor, box])
    # with the fixed calibrated tilt, the far floor would be marked
    assert len(obstacles(floor, guess, 0.07, 0.6)) > 1000
    plane, n = fit_floor(cloud, guess)
    assert n > 10000 and plausible(plane, guess, 6.0, 0.06)
    assert len(obstacles(floor, plane, 0.07, 0.6)) < 20         # floor noise only
    assert len(obstacles(box, plane, 0.07, 0.6)) > 400          # the box is still seen


def test_with_obstacle_topic_moves_marking_and_gate():
    import os
    import yaml
    from truck_hw.config import with_obstacle_topic
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        nav2 = with_obstacle_topic(yaml.safe_load(f), '/lidar/obstacles')
    for name in ('local_costmap', 'global_costmap'):
        layer = nav2[name][name]['ros__parameters']['obstacle_layer']
        assert layer['lidar_mark']['topic'] == '/lidar/obstacles'
        assert layer['lidar_clear']['topic'] == '/lidar/points'     # clearing sees the floor
    assert nav2['truck_cmd_gate']['ros__parameters']['lidar_topic'] == '/lidar/obstacles'


def test_viz_cost_cells_pools_and_places_cells():
    from types import SimpleNamespace as NS
    import numpy as np
    from truck_hw.truck_viz import cost_cells
    info = NS(width=40, height=40, resolution=0.05, origin=NS(position=NS(x=-1.0, y=-1.0)))
    data = np.zeros((40, 40), dtype=np.int16)
    data[20, 30] = 100                                   # one lethal cell at x 0.525, y 0.025
    cells, res = cost_cells(NS(info=info), data.ravel(), 0.0, 0.0, 5.0)
    assert res == 0.1 and len(cells) == 1
    x, y, v = cells[0]
    assert v == 100 and abs(x - 0.55) < 0.051 and abs(y - 0.05) < 0.051


def test_breakaway_effort_only_while_standing():
    import os
    import yaml
    from truck_hw.actuator import SpeedControl
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', 'config', 'truck_hw_pi.yaml')) as f:
        sc = yaml.safe_load(f)['speed_control']
    ctl = SpeedControl(sc)
    # asked for a slow 0.1 m/s from standstill: at least the breakaway effort (after the rise ramp)
    for _ in range(20):
        e = ctl.step(0.1, 0.0, 0.05)
    assert e >= sc['breakaway_effort'] - 1e-9
    # once rolling, no floor: effort may drop below breakaway
    ctl2 = SpeedControl(sc)
    for _ in range(20):
        e2 = ctl2.step(0.1, 0.12, 0.05)
    assert e2 < sc['breakaway_effort']
    # never above the cap
    assert e <= sc['max_forward'] + 1e-9


def test_decaying_obstacle_layer_config():
    import os
    import yaml
    from truck_hw.config import with_decaying_obstacles
    from truck_sim.config_tools import load_config
    here = os.path.dirname(__file__)
    cfg = load_config(os.path.join(here, '..', 'config', 'truck_real.yaml'), full_res=True)
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        nav2 = with_decaying_obstacles(yaml.safe_load(f), cfg['costmap']['decay'], '/lidar/obstacles',
                                       '/lidar/points', 140.0, 100.0)
    for name, decay in (('local_costmap', 0.5), ('global_costmap', 3.0)):
        layer = nav2[name][name]['ros__parameters']['obstacle_layer']
        assert layer['plugin'] == 'spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer'
        assert layer['voxel_decay'] == decay
        assert layer['lidar_mark']['topic'] == '/lidar/obstacles' and layer['lidar_mark']['marking']
        clear = layer['lidar_clear']
        assert clear['topic'] == '/lidar/points' and clear['model_type'] == 1
        assert abs(clear['horizontal_fov_angle'] - math.radians(140)) < 1e-9


def test_goal_yaw_tolerance_override():
    import os
    import yaml
    from truck_hw.config import with_goal_yaw_tolerance
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        nav2 = with_goal_yaw_tolerance(yaml.safe_load(f), 3.14)
    gc = nav2['controller_server']['ros__parameters']['goal_checker']
    assert gc['yaw_goal_tolerance'] == 3.14 and gc['xy_goal_tolerance'] == 0.15


def test_remove_isolated_keeps_objects_drops_lone_points():
    import numpy as np
    from truck_hw.ground_filter import remove_isolated
    rng = np.random.default_rng(1)
    box = np.c_[rng.uniform(2.0, 2.3, 400), rng.uniform(-0.2, 0.2, 400), rng.uniform(0.1, 0.4, 400)]
    lone = np.array([[0.9, 0.05, 0.12], [1.7, -0.4, 0.3], [3.0, 1.0, 0.2]])   # far from anything
    out = remove_isolated(np.vstack([box, lone]))
    assert len(out) >= 390                                    # (nearly) the whole box survives
    for p in lone:
        assert not np.any(np.all(np.isclose(out, p), axis=1))  # every lone point is gone
    # a sparse but real thin post (points ~3 cm apart in a line) survives too
    post = np.c_[np.full(15, 1.2), np.full(15, 0.0), np.linspace(0.08, 0.5, 15)]
    assert len(remove_isolated(post)) >= 13                   # only its two end points may drop
    assert len(remove_isolated(np.zeros((0, 3)))) == 0


def test_classify_obstacles_match_the_published_cloud():
    """The LiDAR view's labels are the filter's own decision: OBSTACLE == the old pipeline."""
    import numpy as np
    from truck_hw.ground_filter import (FLOOR, HIGH, NOISE, OBSTACLE, classify, obstacles,
                                        remove_isolated)
    rng = np.random.default_rng(0)
    plane = np.array([0.0, 0.0, -0.2])
    floor = np.c_[rng.uniform(0.5, 4, 2000), rng.uniform(-1, 1, 2000), np.full(2000, -0.2)]
    box = np.c_[rng.uniform(1.0, 1.2, 400), rng.uniform(-0.1, 0.1, 400), rng.uniform(-0.1, 0.1, 400)]
    lone = np.array([[2.0, 0.5, 0.0], [3.0, -0.6, 0.05]])
    high = np.c_[rng.uniform(0.5, 4, 50), rng.uniform(-1, 1, 50), np.full(50, 1.0)]
    xyz = np.vstack([floor, box, lone, high])
    labels = classify(xyz, plane, 0.07, 0.6)
    old = remove_isolated(remove_isolated(obstacles(xyz, plane, 0.07, 0.6)))
    assert np.array_equal(xyz[labels == OBSTACLE], old)
    assert (labels[:2000] == FLOOR).all() and (labels[2000:2400] == OBSTACLE).all()
    assert (labels[2400:2402] == NOISE).all() and (labels[2402:] == HIGH).all()


def test_viz_health_ages_and_rates():
    from truck_hw.truck_viz import Health
    h = Health(window=2.0)
    for t in (0.0, 0.5, 1.0, 1.5):
        h.mark('imu', now=t)
    snap = h.snapshot(['imu', 'lidar'], now=2.0)
    assert snap['imu'] == {'age': 0.5, 'hz': 2.0}
    assert snap['lidar'] == {'age': None, 'hz': 0.0}


class FakeRos:
    """Records what mission.Mission asks of ROS; the test answers by calling the stored callbacks."""

    def __init__(self, path=((0.0, 0.0), (2.0, 0.0))):
        self.path, self.arms, self.cancels, self.cleared = [list(p) for p in path], [], [], 0
        self.goal_cbs = None

    def clear_costmaps(self):
        self.cleared += 1

    def compute_path(self, goal, cb):
        cb(self.path, 'GridBased')

    def arm(self, value, cb):
        self.arms.append(value)
        cb(True, 'armed' if value else 'disarmed')

    def send_goal(self, goal, on_feedback, on_result, on_accept):
        self.goal_cbs = (on_feedback, on_result)
        on_accept('handle')

    def cancel(self, handle):
        self.cancels.append(handle)


HOT, AWAY = '10.42.0.23', '10.36.1.5'
POSE = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}


def drive_to_preview(m, t=0.0):
    assert m.command('preview', {'x': 2.0, 'y': 0.0}, 'me', 'iPhone', HOT)[0]
    m.tick(t, POSE, {'armed': False}, True)
    m.tick(t + 2.0, POSE, {'armed': False}, True)     # after the look time: path asked
    assert m.phase == 'preview'


def test_mission_only_the_hotspot_may_set_goals_but_anyone_may_stop():
    from truck_hw.mission import Mission
    m = Mission(FakeRos())
    ok, msg = m.command('preview', {'x': 1, 'y': 0}, 'them', 'Mac', AWAY)
    assert not ok and 'hotspot' in msg
    assert m.command('stop', {}, 'them', 'Mac', AWAY)[0]


def test_mission_full_goal_ends_disarmed_with_a_result():
    from truck_hw.mission import Mission
    ros = FakeRos()
    m = Mission(ros)
    drive_to_preview(m)
    assert ros.cleared == 1 and m.preview == ros.path
    m.command('go', {}, 'me', 'iPhone', HOT)
    m.tick(3.0, POSE, {'armed': True}, True)
    assert m.phase == 'driving' and ros.arms == [True]
    m.command('beat', {}, 'me', 'iPhone', HOT)
    ros.goal_cbs[1]('arrived')
    assert m.phase == 'result' and m.result['outcome'] == 'arrived' and ros.arms[-1] is False
    assert m.past[-1]['outcome'] == 'arrived'
    m.command('dismiss', {}, 'me', 'iPhone', HOT)
    m.tick(4.0, POSE, {'armed': False}, True)
    assert m.phase == 'idle'


def test_mission_deadman_cancels_and_disarms():
    import time
    from truck_hw.mission import Mission
    ros = FakeRos()
    m = Mission(ros, deadman_s=0.6)
    drive_to_preview(m)
    m.command('go', {}, 'me', 'iPhone', HOT)
    now = time.monotonic()
    m.tick(now, POSE, {'armed': True}, True)
    assert m.phase == 'driving'
    m.tick(now + 1.0, POSE, {'armed': True}, True)      # no beat for 1 s
    assert m.phase == 'result' and 'Lost contact' in m.result['detail']
    assert ros.cancels == ['handle'] and ros.arms[-1] is False


def test_mission_gate_disarm_and_remote_stop_end_the_goal():
    import time
    from truck_hw.mission import Mission
    for how in ('gate', 'stop'):
        ros = FakeRos()
        m = Mission(ros)
        drive_to_preview(m)
        m.command('go', {}, 'me', 'iPhone', HOT)
        now = time.monotonic()
        m.tick(now, POSE, {'armed': True}, True)
        m.holder['beat'] = now + 10
        if how == 'gate':
            m.armed_at = now - 2
            m.tick(now + 0.1, POSE, {'armed': False, 'reason': 'lidar_stale'}, True)
            assert 'lidar_stale' in m.result['detail']
        else:
            m.command('stop', {}, 'them', 'Mac', AWAY)
            m.tick(now + 0.1, POSE, {'armed': True}, True)
            assert m.result['detail'] == 'Stopped from Mac'
        assert m.phase == 'result' and ros.arms[-1] is False


def test_mission_no_path_and_simulated_lidar_refusals():
    from truck_hw.mission import Mission
    m = Mission(FakeRos(path=()))
    m.command('preview', {'ahead': 2.0}, 'me', 'iPhone', HOT)
    m.tick(0.0, POSE, None, True)
    m.tick(2.0, POSE, None, True)
    assert m.phase == 'idle' and m.notice == 'No path to that point'
    ros = FakeRos()
    m = Mission(ros)
    drive_to_preview(m)
    m.command('go', {}, 'me', 'iPhone', HOT)
    m.tick(3.0, POSE, None, True, simulated=True, dry_run=False)
    assert m.phase == 'preview' and 'simulated' in m.notice and ros.arms == []


def test_device_name():
    from truck_hw.truck_viz import device_name
    assert device_name('Mozilla/5.0 (iPhone; CPU iPhone OS 17_0)', '10.42.0.23') == 'iPhone · .23'


def _pi_speed_control():
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', 'config', 'truck_hw_pi.yaml')) as f:
        return yaml.safe_load(f)['speed_control']


def test_breakaway_ramps_to_the_cap_while_standing_then_stall_still_latches():
    """2026-12-04: a 0.1 m/s request from standstill never moved the truck (fixed floor too low,
    integral too slow). Standing, the floor now ramps to the cap; the stall latch still protects."""
    sc = _pi_speed_control()
    ctl = SpeedControl(sc)
    dt, t, efforts = 0.02, 0.0, []
    while not ctl.fault and t < 10.0:
        efforts.append(ctl.step(0.1, 0.0, dt))
        t += dt
    assert max(efforts) == pytest.approx(sc['max_forward'])          # reached the cap...
    reach = (sc['max_forward'] - sc['breakaway_effort']) / sc['breakaway_ramp']
    assert ctl.fault == 'stalled' and t == pytest.approx(reach + sc['stall_time'], abs=0.3)
    assert t < 15.0 - 5.0                                               # ...well before Nav2 gives up
    # rolling: the ramp is gone, effort falls back to the PI value
    ctl = SpeedControl(sc)
    for _ in range(100):
        ctl.step(0.1, 0.0, dt)
    for _ in range(50):
        e = ctl.step(0.1, 0.12, dt)
    assert e < sc['breakaway_effort']


def test_pi_speed_limits_stay_below_overspeed():
    """0.4 m/s top speed: throttle cap below the 25 % (effort 0.134) that reached 0.47 m/s."""
    sc = _pi_speed_control()
    assert sc['max_forward'] < 0.134 and sc['overspeed'] <= 0.5


def test_real_controller_overrides():
    from truck_hw.config import with_controller
    from truck_sim.config_tools import load_config
    here = os.path.dirname(__file__)
    cfg = load_config(os.path.join(here, '..', 'config', 'truck_real.yaml'), full_res=True)
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        nav2 = yaml.safe_load(f)
    with_controller(nav2, cfg['controller'])
    ctl = nav2['controller_server']['ros__parameters']
    for name in ('FollowPath', 'FollowPathReverse'):
        assert ctl[name]['desired_linear_vel'] == 0.4
        assert ctl[name]['regulated_linear_scaling_min_speed'] == 0.15
    with pytest.raises(KeyError):
        with_controller(nav2, {'no_such_param': 1})


def test_mission_driver_fault_ends_the_goal_at_once():
    import time
    from truck_hw.mission import Mission
    ros = FakeRos()
    m = Mission(ros)
    drive_to_preview(m)
    m.command('go', {}, 'me', 'iPhone', HOT)
    now = time.monotonic()
    m.tick(now, POSE, {'armed': True}, True)
    m.holder['beat'] = now + 10
    m.tick(now + 0.1, POSE, {'armed': True}, True, driver={'reason': 'stalled'})
    assert m.phase == 'result' and 'stalled' in m.result['detail'] and ros.arms[-1] is False


def test_real_global_costmap_rolls_with_the_truck():
    from truck_hw.config import with_rolling_global
    from truck_sim.config_tools import load_config
    here = os.path.dirname(__file__)
    cfg = load_config(os.path.join(here, '..', 'config', 'truck_real.yaml'), full_res=True)
    with open(os.path.join(here, '..', '..', 'truck_sim', 'config', 'nav2.yaml')) as f:
        nav2 = yaml.safe_load(f)
    with_rolling_global(nav2, cfg['costmap']['global_rolling_size'])
    g = nav2['global_costmap']['global_costmap']['ros__parameters']
    assert g['rolling_window'] is True and g['width'] == g['height'] == 16
    assert 'static_layer' not in g['plugins'] and 'static_layer' not in g
    assert g['track_unknown_space'] is False      # unseen space plannable (planner allow_unknown false)


def test_mission_refuses_goals_beyond_the_planning_window_at_once():
    from truck_hw.mission import Mission
    ros = FakeRos()
    m = Mission(ros, plan_range=7.5)
    m.command('preview', {'x': 9.0, 'y': 0.5}, 'me', 'iPhone', HOT)
    m.tick(0.0, POSE, {'armed': False}, True)
    assert m.phase == 'idle' and ros.cleared == 0 and 'within 7.5 m' in m.notice
    drive_to_preview(m, 1.0)                       # 2 m ahead is fine


def test_mission_explains_why_there_is_no_path():
    from truck_hw.mission import Mission
    m = Mission(FakeRos(path=()), explain=lambda goal, pose: f"blocked at {goal['x']:.0f}")
    m.command('preview', {'x': 2.0, 'y': 0.0}, 'me', 'iPhone', HOT)
    m.tick(0.0, POSE, {'armed': False}, True)
    m.tick(2.0, POSE, {'armed': False}, True)
    assert m.phase == 'idle' and m.notice == 'blocked at 2'
    m2 = Mission(FakeRos(path=()), explain=lambda *_: 1 / 0)   # a broken explainer never breaks it
    m2.command('preview', {'x': 2.0, 'y': 0.0}, 'me', 'iPhone', HOT)
    m2.tick(0.0, POSE, {'armed': False}, True)
    m2.tick(2.0, POSE, {'armed': False}, True)
    assert m2.notice == 'No path to that point'


def test_explain_no_path_names_the_cause():
    from truck_hw.mission import explain_no_path
    obstacles = {}                                 # (round x*10, round y*10) -> cost

    def cost_at(x, y):
        if abs(x) > 8 or abs(y) > 8:
            return None
        return obstacles.get((round(x * 10), round(y * 10)), 0)

    why = lambda gx, gy: explain_no_path(cost_at, {'x': gx, 'y': gy}, POSE, 0.58)  # noqa: E731
    assert 'outside' in why(9.0, 0.0)
    obstacles[(20, 0)] = 100
    assert 'on an obstacle' in why(2.0, 0.0)
    obstacles[(20, 0)] = 99
    assert "wouldn't fit" in why(2.0, 0.0)
    obstacles[(0, 0)] = 99
    assert 'touching an obstacle' in why(3.0, 0.0)
    obstacles.clear()
    assert 'Too tight' in why(0.3, 0.5)            # beside the truck, inside the left circle
    assert 'Too tight' not in why(-1.0, 0.0)       # straight behind is outside both circles
    obstacles[(15, 0)] = 100
    assert 'in the way' in why(3.0, 0.0)
    obstacles.clear()
    assert 'No route' in why(3.0, 2.0)


def test_no_logger_call_site_switches_severity():
    """rclpy raises 'Logger severity cannot be changed between calls' when one line logs at two
    levels: `log = logger.warn if x else logger.info; log(...)` crashed the pot driver mid-goal
    (2026-12-04). Every severity needs its own call."""
    import re
    pkg = os.path.join(os.path.dirname(__file__), '..', 'truck_hw')
    pattern = re.compile(r'=\s*[\w.()]*get_logger\(\)\.\w+\s+if\b')
    for name in os.listdir(pkg):
        if name.endswith('.py'):
            with open(os.path.join(pkg, name)) as f:
                assert not pattern.search(f.read()), f'{name}: one logger call site with two severities'


def test_speed_integral_frozen_while_standing_and_drains_fast_above_target():
    """2026-12-04: integral built while standing + slow unwinding -> 0.51 m/s for a 0.40 target."""
    from truck_hw.actuator import SpeedControl
    sc = SpeedControl(_pi_speed_control())
    for _ in range(100):                       # 2 s asked for 0.4 m/s, wheels not turning yet
        sc.step(0.4, 0.0, 0.02)
    assert sc.integral == 0.0 and sc.fault == ''
    sc.integral = 0.05
    for _ in range(50):                        # 1 s at 0.1 m/s too fast
        sc.step(0.4, 0.5 - 0.001, 0.02)
    assert sc.integral < 0.05 - 0.02           # ki 0.05 x 5 x 0.1 x 1 s = 0.025 drained


def test_pi_cap_below_the_speed_that_tripped_overspeed():
    assert _pi_speed_control()['max_forward'] <= 0.09 < 0.10       # 0.10 reached 0.51 m/s on 2026-12-04


def test_mission_tapped_person_goal_stops_short_facing_them():
    from truck_hw.mission import Mission
    tracks = {3: {'x': 3.0, 'y': 4.0}}       # 5 m away
    m = Mission(FakeRos(), person=tracks.get, standoff=1.05)
    assert m.command('preview', {'person': 3}, 'me', 'iPhone', HOT)[0]
    m.tick(0.0, POSE, None, True)
    g = m.goal
    assert math.hypot(3.0 - g['x'], 4.0 - g['y']) == pytest.approx(1.05, abs=1e-3)
    assert g['yaw'] == pytest.approx(math.atan2(4.0, 3.0)) and g['person'] == 3
    for pid, where, why in ((9, None, 'no longer tracked'), (3, {'x': 0.9, 'y': 0.0}, 'Already')):
        m = Mission(FakeRos(), person={3: where}.get, standoff=1.05)
        m.command('preview', {'person': pid}, 'me', 'iPhone', HOT)
        m.tick(0.0, POSE, None, True)
        assert m.phase == 'idle' and why in m.notice


def test_viz_people_from_lidar_frame_go_through_the_pose():
    from truck_hw.truck_viz import people_in_map

    def to_map(xyz):          # truck at (1, 2) facing +y, no mount offset
        return xyz, np.c_[1 - xyz[:, 1], 2 + xyz[:, 0], xyz[:, 2]]
    msg = {'frame': 'lidar_link', 'people': [{'id': 1, 'x': 2.0, 'y': 0.0, 'vx': 0.5, 'vy': 0.0}, {'x': 1}]}
    [p] = people_in_map(msg, to_map)
    assert (p['x'], p['y'], p['vx'], p['vy'], p['r']) == (1.0, 4.0, 0.0, 0.5, 0.25)
    assert people_in_map(dict(msg, frame='map'), to_map)[0]['x'] == 2.0
