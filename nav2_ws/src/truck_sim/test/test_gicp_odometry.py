"""VGICP odometry on synthetic rooms: motion along a wall must not be lost."""
import numpy as np
import pytest

small_gicp = pytest.importorskip('small_gicp')
from truck_sim.gicp_odometry import GicpOdometry  # noqa: E402


def room_scan(x, y, rng):
    """Points on 4 walls (8 x 5 m room, 0.5 m high) and two boxes, seen from (x, y), frame-aligned."""
    pts = []
    for wx in (-2.0, 6.0):
        yy, zz = rng.uniform(-2.5, 2.5, 800), rng.uniform(0.05, 0.5, 800)
        pts.append(np.column_stack([np.full(800, wx), yy, zz]))
    for wy in (-2.5, 2.5):
        xx, zz = rng.uniform(-2.0, 6.0, 1200), rng.uniform(0.05, 0.5, 1200)
        pts.append(np.column_stack([xx, np.full(1200, wy), zz]))
    for cx, cy in ((1.9, 0.15), (3.5, -1.0)):
        a = rng.uniform(-0.2, 0.2, (300, 3)); a[:, 2] = rng.uniform(0.05, 0.3, 300)
        a[:150, 0] = np.sign(a[:150, 0]) * 0.2
        a[150:, 1] = np.sign(a[150:, 1]) * 0.2
        pts.append(a + [cx, cy, 0])
    return np.vstack(pts) - [x, y, 0]


def test_tracks_straight_drive_and_back():
    rng = np.random.default_rng(0)
    odom = GicpOdometry()
    path = [(0.03 * i, 0.0) for i in range(60)] + [(1.8 - 0.03 * i, 0.0) for i in range(30)]
    for x, y in path:
        pose = odom.register(room_scan(x, y, rng))
        assert abs(pose[0, 3] - x) < 0.03 and abs(pose[1, 3] - y) < 0.03, (x, pose[:2, 3])


def test_reset_restarts_at_origin():
    rng = np.random.default_rng(1)
    odom = GicpOdometry()
    for i in range(5):
        odom.register(room_scan(0.05 * i, 0.0, rng))
    odom.reset()
    assert np.allclose(odom.register(room_scan(1.0, 0.0, rng)), np.eye(4))


def single_wall_scan(rng):
    """Only a wall at x = 1.2 m (facing it): motion along y is unobservable."""
    yy, zz = rng.uniform(-1.5, 1.5, 1500), rng.uniform(0.05, 0.5, 1500)
    return np.column_stack([np.full(1500, 1.2), yy, zz])


def test_constrain_step_keeps_prediction_in_weak_direction():
    odom = GicpOdometry()
    hessian = np.diag([1.0, 1.0, 1.0, 5e4, 10.0, 5e4])  # y translation weak
    step = odom.constrain_step(np.array([0.01, 0.05, 0.0]), np.array([0.02, 0.01, 0.0]), hessian)
    assert odom.degenerate
    assert step[0] == pytest.approx(0.01) and step[1] == pytest.approx(0.8 * 0.01)


def test_constrain_step_caps_speed_and_leaves_good_scans_alone():
    odom = GicpOdometry(max_step=0.06)
    good = np.diag([1.0, 1.0, 1.0, 5e4, 4e4, 5e4])
    assert np.allclose(odom.constrain_step(np.array([0.02, 0.01, 0.0]), np.zeros(3), good), [0.02, 0.01, 0.0])
    assert not odom.degenerate
    assert np.linalg.norm(odom.constrain_step(np.array([0.3, 0.0, 0.0]), np.zeros(3), good)) == pytest.approx(0.06)


def test_single_wall_does_not_run_away():
    rng = np.random.default_rng(2)
    odom = GicpOdometry()
    for _ in range(30):  # standing still in front of one wall
        pose = odom.register(single_wall_scan(rng))
    assert odom.degenerate
    assert np.linalg.norm(pose[:2, 3]) < 0.05


def test_strong_vertical_does_not_flag_forward_as_degenerate():
    """Real D1R scans (2026-12-01): vertical ~20x forward, forward/sideways 0.34. Not degenerate."""
    import numpy as np
    from truck_sim.gicp_odometry import GicpOdometry
    try:
        odom = GicpOdometry()
    except RuntimeError:
        import pytest
        pytest.skip('small_gicp not installed')
    H = np.zeros((6, 6))
    H[3:6, 3:6] = np.diag([72885.0, 215835.0, 1475543.0])   # measured x, y, z
    step = odom.constrain_step([0.03, 0.0, 0.0], [0.0, 0.0, 0.0], H)
    assert not odom.degenerate and np.allclose(step, [0.03, 0.0, 0.0])
    # a real single-wall case is still caught: forward 0.01 of sideways -> prediction used
    H[3:6, 3:6] = np.diag([2000.0, 215835.0, 1475543.0])
    step = odom.constrain_step([0.03, 0.0, 0.0], [0.0, 0.0, 0.0], H)
    assert odom.degenerate and abs(step[0]) < 1e-9
