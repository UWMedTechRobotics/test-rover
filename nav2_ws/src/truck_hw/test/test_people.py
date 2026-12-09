import time

import numpy as np

from truck_hw.people import (Box, camera_info_yaml, Observation, Tracker, blobs, cluster_labels, observations,
                             project)

K = (600.0, 600.0, 640.0, 360.0)
# LiDAR (x forward, y left, z up) -> camera optical (x right, y down, z forward), same origin
CAM = (np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]]), np.zeros(3))
WORLD = (np.eye(3), np.zeros(3))
rng = np.random.default_rng(0)


def legs(x, y, n=40):
    """Two shins 0.2 m apart, 0.1-0.5 m high."""
    a = np.c_[rng.normal(x, 0.03, n), rng.normal(y + 0.1, 0.03, n), rng.uniform(-0.1, 0.3, n)]
    b = np.c_[rng.normal(x, 0.03, n), rng.normal(y - 0.1, 0.03, n), rng.uniform(-0.1, 0.3, n)]
    return np.r_[a, b]


def wall(x, y0, y1, n=400):
    return np.c_[np.full(n, x), np.linspace(y0, y1, n), rng.uniform(-0.1, 0.3, n)]


def box_around(points, score=0.9):
    uv, _ = project(points @ CAM[0].T + CAM[1], K)
    lo, hi = uv.min(axis=0) - 10, uv.max(axis=0) + 10
    lo[1] -= 300                                   # the body above the shins
    return Box(*(lo + hi) / 2, *(hi - lo), score)


def test_clusters_join_legs_and_split_objects():
    pts = np.r_[legs(2, 0), legs(2, 1.5)][:, :2]
    labels = cluster_labels(pts)
    assert len(set(labels[:80])) == 1 and len(set(labels[80:])) == 1
    assert labels[0] != labels[80]


def test_cluster_chain_gets_one_label():
    # an L-shaped chain: label propagation must reach the far end
    pts = np.r_[np.c_[np.arange(0, 3, 0.1), np.zeros(30)], np.c_[np.full(30, 3.0), np.arange(0, 3, 0.1)]]
    assert len(set(cluster_labels(pts))) == 1


def test_walls_are_not_person_sized():
    pts = np.r_[wall(4, -2, 2), legs(2, 0)][:, :2]
    found = blobs(pts, cluster_labels(pts))
    assert len(found) == 1 and np.allclose(found[0][1], [2, 0], atol=0.1)


def test_projection_centre_and_distortion():
    uv, front = project(np.array([[0, 0, 2.0], [0, 0, -1.0]]), K)
    assert np.allclose(uv[0], [640, 360]) and front.tolist() == [True, False]
    edge = np.array([[1.0, 0.0, 1.0]])
    assert project(edge, K, (-0.3, 0.1))[0][0, 0] < project(edge, K)[0][0, 0]   # barrel pulls in


def test_person_box_labels_the_blob_and_the_wall_stays_unknown():
    person = legs(2.0, 0.3)
    pts = np.r_[person, wall(4, -2, 2), legs(2.5, -1.2)]   # a second, un-boxed "chair"
    people, others = observations(pts, CAM, WORLD, K, (), [box_around(person)])
    assert len(people) == 1 and np.allclose(people[0].xy, [2.0, 0.3], atol=0.1)
    assert people[0].conf == 0.9 and len(others) == 1


def test_box_over_person_and_chair_behind_keeps_the_nearer():
    person, behind = legs(1.5, 0.0), legs(2.6, 0.0)
    people, _ = observations(np.r_[person, behind], CAM, WORLD, K, (), [box_around(behind)])
    assert len(people) == 1 and people[0].xy[0] < 2.0


def test_no_camera_model_means_no_people():
    people, others = observations(legs(2, 0), None, WORLD, None, (), [Box(640, 360, 100, 100, 0.9)])
    assert people == [] and len(others) == 1


def test_tracker_ids_velocity_and_lidar_only_coasting():
    tr = Tracker()
    for i in range(10):                            # walking +x at 0.8 m/s, seen by the camera
        tracks = tr.update(i * 0.1, [Observation(np.array([1.0 + 0.08 * i, 0.0]), 0.25, 0.9)], [])
    assert len(tracks) == 1 and tracks[0].id == 1
    assert abs(tracks[0].v[0] - 0.8) < 0.15 and abs(tracks[0].v[1]) < 0.05
    for i in range(10, 20):                        # camera lost; the LiDAR blob keeps the id
        tracks = tr.update(i * 0.1, [], [Observation(np.array([1.0 + 0.08 * i, 0.0]), 0.25)])
    assert [t.id for t in tracks] == [1] and 0.5 < tracks[0].conf < 0.9
    assert tr.update(3.5, [], []) == []            # gone after max_age


def test_lidar_blobs_never_start_tracks():
    assert Tracker().update(0.0, [], [Observation(np.zeros(2), 0.3)]) == []


def test_two_people_keep_their_ids_when_close():
    tr = Tracker()
    for i in range(15):
        a, b = np.array([2.0, 0.6 - 0.02 * i]), np.array([2.0, -0.6 + 0.02 * i])
        tracks = tr.update(i * 0.1, [Observation(a, 0.25, 0.9), Observation(b, 0.25, 0.8)], [])
    by_id = {t.id: t.xy[1] for t in tracks}
    assert by_id[1] > by_id[2]


def test_scan_cost_is_small():
    pts = np.r_[wall(4, -3, 3, 3000), legs(2, 0), legs(3, 1), rng.uniform(-4, 4, (1500, 3))]
    boxes = [box_around(legs(2, 0))]
    t0 = time.perf_counter()
    for _ in range(20):
        observations(pts, CAM, WORLD, K, (-0.3, 0.1, 0, 0, 0), boxes)
    assert (time.perf_counter() - t0) / 20 < 0.05   # per scan, ~4.7k points, generous for CI


def test_camera_info_yaml():
    text = """image_width: 1280
image_height: 720
camera_matrix: {rows: 3, cols: 3, data: [537, 0, 640, 0, 537, 360, 0, 0, 1]}
distortion_model: plumb_bob
distortion_coefficients: {rows: 1, cols: 5, data: [-0.3, 0.1, 0, 0, 0]}
"""
    assert camera_info_yaml(text) == ((537.0, 537.0, 640.0, 360.0), (-0.3, 0.1, 0.0, 0.0, 0.0))
