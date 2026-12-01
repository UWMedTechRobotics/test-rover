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
