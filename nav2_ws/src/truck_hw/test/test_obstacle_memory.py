import numpy as np
import pytest

from truck_hw.obstacle_memory import ObstacleMemory, VOXEL, cleared_voxels, decode


ORIGIN = np.array([0.0, 0.025, 0.125])
ROTATION = np.eye(3)
OBSTACLE = np.array([[1.025, 0.0, 0.0]])
EMPTY = np.empty((0, 3))


def test_crossing_obstacle_clears_on_first_confirmed_scan():
    memory = ObstacleMemory(17.0)
    _, grid = memory.update(OBSTACLE, OBSTACLE, ORIGIN, ROTATION, 0.0)
    assert np.count_nonzero(grid) == 1

    moved = np.array([[1.025, 0.25, 0.0]])
    background = np.array([[2.0, 0.0, 0.0]])
    _, grid = memory.update(moved, np.vstack([moved, background]), ORIGIN, ROTATION, 0.1)
    assert np.count_nonzero(grid) == 1
    assert {tuple(cell[:2]) for cell in decode(memory.keys)} == {(20, 5)}


@pytest.mark.parametrize('returns', [
    EMPTY,                          # A dropped or occluded return gives no free space.
    np.array([[0.5, 0.0, 0.0]]),    # A nearer obstacle hides the old voxel.
    np.array([[2.0, 0.0, 0.2]]),    # A beam above a low obstacle does not clear it.
    np.array([[0.5, 0.0, 0.0], [2.0, 0.0, 0.0]]),  # Nearest return wins in the same bin.
])
def test_unobserved_old_voxel_stays_occupied(returns):
    memory = ObstacleMemory(17.0)
    memory.update(OBSTACLE, OBSTACLE, ORIGIN, ROTATION, 0.0)
    _, grid = memory.update(EMPTY, returns, ORIGIN, ROTATION, 0.1)
    assert np.count_nonzero(grid) == 1


def test_current_hit_wins_over_clearing():
    memory = ObstacleMemory(17.0)
    memory.update(OBSTACLE, OBSTACLE, ORIGIN, ROTATION, 0.0)
    _, grid = memory.update(OBSTACLE, np.array([[2.0, 0.0, 0.0]]), ORIGIN, ROTATION, 0.1)
    assert np.count_nonzero(grid) == 1


def test_world_aligned_rays_after_robot_turn():
    rotation = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    origin = np.array([1.025, 1.0, 0.125])
    keys = np.floor((ORIGIN + OBSTACLE) / VOXEL).astype(int)
    assert cleared_voxels(keys, np.array([[2.0, 0.0, 0.0]]), origin, rotation).tolist() == [True]


def test_stationary_obstacle_persists_beyond_sensing_horizon():
    memory = ObstacleMemory(17.0)
    for stamp in np.linspace(0, 1.1, 12):
        memory.update(OBSTACLE, OBSTACLE, ORIGIN, ROTATION, stamp)
    assert memory.stationary.tolist() == [True]

    farther = ORIGIN + np.array([-5.0, 0.0, 0.0])
    _, grid = memory.update(EMPTY, EMPTY, farther, ROTATION, 5.0)
    assert np.count_nonzero(grid) == 1


def test_unconfirmed_obstacle_expires_outside_sensing_horizon():
    memory = ObstacleMemory(17.0)
    memory.update(OBSTACLE, OBSTACLE, ORIGIN, ROTATION, 0.0)
    farther = ORIGIN + np.array([-5.0, 0.0, 0.0])
    _, grid = memory.update(EMPTY, EMPTY, farther, ROTATION, 1.0)
    assert not np.any(grid)


def test_walker_is_not_stationary_but_a_standing_box_is():
    memory = ObstacleMemory(17.0)
    for step, stamp in enumerate(np.arange(0, 1.6, 0.2)):
        walker = np.array([[1.025, -0.6 + 0.16 * step, 0.0]])   # 0.8 m/s across the view
        memory.update(np.vstack([OBSTACLE + [1.0, 0, 0], walker]), walker, ORIGIN, ROTATION, stamp)
    stationary = {tuple(key[:2]) for key in decode(memory.keys[memory.stationary])}
    assert stationary == {(40, 0)}


def test_cost_does_not_grow_with_python_objects():
    """A dense scan and a few thousand remembered voxels stay whole-array work (regression guard)."""
    import time

    rng = np.random.default_rng(0)
    returns = rng.uniform([1, -8, -1], [20, 8, 1], (49152, 3))
    obstacles = rng.uniform([0.5, -3, -0.1], [4, 3, 0.3], (5000, 3))
    memory = ObstacleMemory(17.0)
    memory.update(obstacles, returns, ORIGIN, ROTATION, 0.0)
    start = time.perf_counter()
    memory.update(obstacles, returns, ORIGIN, ROTATION, 0.2)
    assert len(memory.keys) > 1000
    assert time.perf_counter() - start < 0.25


def test_both_nav2_layers_consume_the_same_snapshot():
    from pathlib import Path

    import yaml
    from truck_hw.config import for_humble, with_obstacle_memory, with_rolling_global
    from truck_hw.obstacle_memory import TOPIC

    nav2_yaml = Path(__file__).resolve().parents[2] / 'truck_sim/config/nav2.yaml'
    nav2 = yaml.safe_load(nav2_yaml.read_text())
    with_rolling_global(nav2, 16)
    with_obstacle_memory(nav2, TOPIC)
    nav2 = for_humble(nav2)
    for name in ('local_costmap', 'global_costmap'):
        costmap = nav2[name][name]['ros__parameters']
        assert costmap['rolling_window']
        assert costmap['plugins'] == ['obstacle_layer', 'inflation_layer']
        layer = costmap['obstacle_layer']
        assert layer['plugin'] == 'nav2_costmap_2d::StaticLayer'
        assert layer['map_topic'] == TOPIC
        assert layer['map_subscribe_transient_local']


@pytest.mark.parametrize('suffix, wait_tag, wait_attr', [
    ('_humble', 'Wait', 'wait_duration'), ('', 'Sleep', 'msec'),
])
def test_single_goal_recovery_checks_for_a_clear_path_while_waiting(suffix, wait_tag, wait_attr):
    from pathlib import Path
    from xml.etree import ElementTree

    xml = Path(__file__).resolve().parents[2] / f'truck_sim/behavior_trees/to_pose{suffix}.xml'
    tree = ElementTree.parse(xml)
    wait = tree.find(".//Parallel[@name='WaitForPath']")
    retries = wait.find("RetryUntilSuccessful/Delay")
    assert retries.get('delay_msec') == '500'
    assert retries.find("Fallback/IsPathValid").get('path') == '{path}'
    assert retries.find("Fallback/Sequence/ComputePathToPose").get('planner_id') == 'GridBased'
    assert wait.find(f"Inverter/{wait_tag}").get(wait_attr) in {'2', '2000'}
    assert tree.find(".//Sequence[@name='BackUpReplan']//BackUp") is not None
