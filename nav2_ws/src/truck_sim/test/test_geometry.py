import math
import os

import numpy as np
import pytest
import yaml

from truck_sim.geometry import (clearance, inside_arena, polygon_distance, truck_outline,
                                write_arena_map)

HERE = os.path.dirname(__file__)
CFG = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'truck.yaml')))
BOX_WORLD = {'arena': {'x': [-1, 4], 'y': [-1.5, 1.5], 'resolution': 0.05},
             'obstacles': [{'name': 'b', 'type': 'box', 'x': 1.2, 'y': 0.0, 'size': [0.3, 0.3, 0.2]},
                           {'name': 'c', 'type': 'cone', 'x': 0.0, 'y': 1.2, 'radius': 0.1,
                            'height': 0.3}]}


def test_outline_matches_body_and_wheels():
    x_min, x_max, hw = truck_outline(CFG)
    assert x_min == pytest.approx(-0.027) and x_max == pytest.approx(0.217)
    assert hw == pytest.approx(0.076)


def test_clearance_to_box_ahead():
    gap, name = clearance(CFG, BOX_WORLD, 0.0, 0.0, 0.0)
    assert name == 'b' and gap == pytest.approx(1.2 - 0.15 - 0.217)


def test_driving_into_the_box_is_a_collision():
    assert clearance(CFG, BOX_WORLD, 0.9, 0.0, 0.0)[0] == 0.0


def test_clearance_to_cone_after_turning():
    gap, name = clearance(CFG, BOX_WORLD, 0.0, 0.5, math.pi / 2)
    assert name == 'c' and gap == pytest.approx(1.2 - 0.1 - 0.5 - 0.217)


def test_polygon_distance_parallel_squares():
    a = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype=float)
    assert polygon_distance(a, a + [3, 0]) == pytest.approx(2.0)


def test_arena_map(tmp_path):
    path = write_arena_map(BOX_WORLD['arena'], str(tmp_path))
    meta = yaml.safe_load(open(path))
    assert meta['origin'] == [-1, -1.5, 0.0] and meta['resolution'] == 0.05
    data = open(meta['image'], 'rb').read()
    header, pixels = data[:data.index(b'255\n') + 4], data[data.index(b'255\n') + 4:]
    assert b'100 60' in header and len(pixels) == 100 * 60
    assert pixels[0] == 0 and pixels[61 * 1 + 100] == 254  # border occupied, interior free
    assert inside_arena(BOX_WORLD['arena'], 3.9, 1.4) and not inside_arena(BOX_WORLD['arena'], 4.1, 0)
