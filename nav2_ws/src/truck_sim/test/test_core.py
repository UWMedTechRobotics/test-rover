import math

import numpy as np
import pytest

from truck_sim.core import Sample, band_points, imminent_obstacle, limit_command, stop_distance

FOOTPRINT = (-0.037, 0.227, 0.086)


def test_forward_command_is_capped():
    v, w, _ = limit_command(1.0, 0.0, 0.3, 0.4)
    assert (v, w) == (0.3, 0.0)


def test_curvature_is_limited_to_the_turning_radius():
    v, w, note = limit_command(0.3, 2.0, 0.3, 0.4)
    assert w == pytest.approx(0.3 / 0.4) and note == 'curvature limited'
    v, w, _ = limit_command(0.2, -5.0, 0.3, 0.4)
    assert w == pytest.approx(-0.5)


def test_reverse_spin_and_nan_are_refused():
    assert limit_command(-0.2, 0.0, 0.3, 0.4)[:2] == (0.0, 0.0)
    assert limit_command(0.0, 1.0, 0.3, 0.4)[:2] == (0.0, 0.0)
    assert limit_command(math.nan, 0.0, 0.3, 0.4)[:2] == (0.0, 0.0)


def test_stop_distance_grows_with_speed():
    assert stop_distance(0.0, 0.12, 0.3, 0.8) == pytest.approx(0.12)
    assert stop_distance(0.3, 0.12, 0.3, 0.8) == pytest.approx(0.12 + 0.09 + 0.05625)


def test_obstacle_ahead_stops_but_beside_does_not():
    ahead = np.array([[0.30, 0.0, 0.1]])           # 7 cm in front of the bumper
    beside = np.array([[0.30, 0.25, 0.1]])
    far = np.array([[1.5, 0.0, 0.1]])
    assert imminent_obstacle(ahead, 0.0, 0.0, FOOTPRINT)
    assert not imminent_obstacle(beside, 0.3, 0.0, FOOTPRINT)
    assert not imminent_obstacle(far, 0.3, 0.0, FOOTPRINT)
    assert not imminent_obstacle(np.empty((0, 3)), 0.3, 0.0, FOOTPRINT)


def test_sweep_follows_the_turn():
    # 0.3 m/s on a 0.4 m radius to the left: a point ahead-left is hit, straight-ahead-right is not.
    left = np.array([[0.40, 0.12, 0.1]])
    right = np.array([[0.40, -0.14, 0.1]])
    assert imminent_obstacle(left, 0.3, 0.75, FOOTPRINT)
    assert not imminent_obstacle(right, 0.3, 0.75, FOOTPRINT)


def test_height_band_drops_floor_and_nan():
    pts = band_points([[1, 0, 0.0], [1, 0, 0.1], [1, 0, 1.0], [np.nan, 0, 0.1]], 0.04, 0.6)
    assert pts.tolist() == [[1, 0, 0.1]]


def test_sample_freshness():
    s = Sample()
    assert s.update(10.0, 5.0, 5.0)
    assert not s.update(10.1, 5.0, 5.1)          # repeated stamp
    assert not s.update(10.2, 3.0, 5.1)          # older than the max sim age
    assert s.fresh(10.4, 5.2, 0.5)
    assert not s.fresh(10.6, 5.2, 0.5)           # wall timeout


def test_reverse_allowed_with_cap_and_curvature_limit():
    v, w, _ = limit_command(-0.5, 0.0, 0.3, 0.4, max_reverse_speed=0.15)
    assert (v, w) == (pytest.approx(-0.15), 0.0)
    v, w, note = limit_command(-0.1, 2.0, 0.3, 0.4, max_reverse_speed=0.15)
    assert v == pytest.approx(-0.1) and w == pytest.approx(0.25) and note == 'curvature limited'
    assert limit_command(-0.005, 1.0, 0.3, 0.4, max_reverse_speed=0.15)[:2] == (0.0, 0.0)
