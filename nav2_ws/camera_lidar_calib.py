#!/usr/bin/env python3
"""Fit where the camera sits relative to the LiDAR (camera.mount in truck_hw_pi.yaml). Nothing moves.

Target: a flat checkerboard, printed centred on a stiff board (foam board, ~60 x 45 cm or more),
on a stand or chair back so the board stands free with open space around it. The same board serves
for the intrinsic calibration (docs/ORANGE_PI.md, Camera calibration); do that first.

    source nav2_ws/truck_env.sh      # stack or sensors running, with start_camera:=true
    python3 nav2_ws/camera_lidar_calib.py --board 9x6 --square 0.05

Move the board to a new spot, wait a second, press Enter; repeat 8-12 times: near (1 m) and far
(3 m), left, centre and right, low and high, turned a little each time. Type `q` + Enter to fit.

Each sample pairs the board centre seen two ways: by the camera (solvePnP on the checkerboard) and by
the LiDAR (the centroid of the board's plane, found near where the current mount guess puts it).
A rigid fit through all pairs gives the mount. It prints the camera.mount block for the YAML, the
per-sample error, and writes ~/camera_lidar_check.jpg: the LiDAR points drawn on the camera image
with the fitted mount, coloured by distance (edges of objects should line up).

Limits (first version): the LiDAR centroid is the board's centre only if the board is hit evenly
and the pattern is centred on it; expect 1-3 cm. Tape-measure the mount into the YAML first: the
LiDAR search starts from it (radius --radius).
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

from truck_hw.calibration import CameraModel, Mount, fit_plane, rigid_fit
from truck_hw.detections import image_to_bgr

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, 'src', 'truck_hw', 'config')


class Listener(Node):
    """Keeps the newest image and the last few LiDAR scans."""

    def __init__(self, image_topic, cloud_topic):
        super().__init__('camera_lidar_calib')
        self.lock = threading.Lock()
        self.image, self.clouds = None, []
        self.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, cloud_topic, self._on_cloud, qos_profile_sensor_data)

    def _on_image(self, msg):
        with self.lock:
            self.image = msg

    def _on_cloud(self, msg):
        with self.lock:
            self.clouds = (self.clouds + [msg])[-5:]       # ~0.5 s of a static scene: denser board

    def snapshot(self):
        with self.lock:
            image, clouds = self.image, list(self.clouds)
        if image is None or not clouds:
            return None, None
        frame = image_to_bgr(image.height, image.width, image.encoding, image.step, image.data)
        points = np.concatenate([np.stack([a['x'], a['y'], a['z']], 1) for a in
                                 (pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
                                  for m in clouds)]).astype(float)
        return frame, points


def board_in_camera(frame, camera, cols, rows, square):
    """Checkerboard -> (centre, normal) in camera_optical_frame, or None if not found."""
    grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(grey, (cols, rows),
                                               cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not found:
        return None
    corners = cv2.cornerSubPix(grey, corners, (5, 5), (-1, -1),
                               (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
    grid = np.array([[c, r, 0.0] for r in range(rows) for c in range(cols)]) * square
    grid -= grid.mean(0)                                   # origin at the pattern's centre
    ok, rvec, tvec = cv2.solvePnP(grid, corners, camera.k, camera.d)
    if not ok:
        return None
    return tvec.ravel(), cv2.Rodrigues(rvec)[0][:, 2]


def board_in_lidar(points, guess_centre, guess_normal, radius):
    """Board plane near the predicted centre -> (centroid, inlier count), or None."""
    near = points[np.linalg.norm(points - guess_centre, axis=1) < radius]
    if len(near) < 30:
        return None
    normal, _, inliers = fit_plane(near, tolerance=0.025)
    angle = math.degrees(math.acos(min(1.0, abs(float(normal @ guess_normal)))))
    if inliers.sum() < 30 or angle > 30:
        return None
    return near[inliers].mean(0), int(inliers.sum())


def save_check(frame, points, camera, mount, path):
    """LiDAR points drawn on the image with `mount`: red near, blue far."""
    r, t = mount.optical_to_parent()
    uv, ok = camera.project((points - t) @ r)              # lidar_link -> optical: R^T (p - t)
    depth = np.linalg.norm(points, axis=1)
    out = frame.copy()
    for (u, v), d in zip(uv[ok].astype(int), depth[ok]):
        k = min(1.0, max(0.0, (d - 0.5) / 4.0))
        cv2.circle(out, (int(u), int(v)), 2, (int(255 * k), 60, int(255 * (1 - k))), -1)
    cv2.imwrite(path, out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--board', default='9x6', help='inner corners, columns x rows (default 9x6)')
    ap.add_argument('--square', type=float, required=True, help='square size in metres')
    ap.add_argument('--intrinsics', default=os.path.join(CONFIG, 'camera_intrinsics.yaml'))
    ap.add_argument('--config', default=os.path.join(CONFIG, 'truck_hw_pi.yaml'))
    ap.add_argument('--image', default='/camera/image_raw')
    ap.add_argument('--cloud', default='/lidar/points_raw', help='LiDAR cloud in lidar_link')
    ap.add_argument('--radius', type=float, default=0.6, help='LiDAR search radius around the guess, m')
    args = ap.parse_args()
    cols, rows = (int(v) for v in args.board.lower().split('x'))
    camera = CameraModel.from_ros_yaml(yaml.safe_load(open(args.intrinsics)))
    mount = Mount.from_dict((yaml.safe_load(open(args.config)).get('camera') or {}).get('mount'))
    print(f'Starting guess (camera.mount): {mount}')

    rclpy.init()
    node = Listener(args.image, args.cloud)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    time.sleep(1.5)

    cam_pts, lidar_pts, frame, points = [], [], None, None
    log = os.path.expanduser('~/camera_lidar_samples.json')
    while True:
        cmd = input(f'[{len(cam_pts)} samples] Enter = take sample, q = fit and quit: ').strip().lower()
        if cmd == 'q':
            break
        frame, points = node.snapshot()
        if frame is None:
            print(f'  no image or no cloud yet: is {args.image} / {args.cloud} publishing?')
            continue
        if frame.shape[1] != camera.width:
            camera = camera.scaled(frame.shape[1], frame.shape[0])
        seen = board_in_camera(frame, camera, cols, rows, args.square)
        if seen is None:
            print('  camera: checkerboard not found (whole board in view? board size right?)')
            continue
        r, t = mount.optical_to_parent()
        guess_c, guess_n = r @ seen[0] + t, r @ seen[1]
        hit = board_in_lidar(points, guess_c, guess_n, args.radius)
        if hit is None:
            print(f'  LiDAR: no board plane within {args.radius} m of {np.round(guess_c, 2)} '
                  '(fix the mount guess, or raise --radius, or clear the space around the board)')
            continue
        cam_pts.append(seen[0])
        lidar_pts.append(hit[0])
        print(f'  ok: camera {np.round(seen[0], 3)} m, LiDAR {np.round(hit[0], 3)} m ({hit[1]} points), '
              f'{np.linalg.norm(hit[0] - guess_c) * 100:.1f} cm from the current guess')
        json.dump({'camera_optical': np.array(cam_pts).tolist(), 'lidar_link': np.array(lidar_pts).tolist()},
                  open(log, 'w'))
        if len(cam_pts) >= 4:                              # later samples search from the better fit
            rot, trans, _ = rigid_fit(np.array(cam_pts), np.array(lidar_pts))
            mount = Mount.from_optical(rot, trans)

    if len(cam_pts) < 4:
        sys.exit('Need at least 4 samples (8-12 spread out is better).')
    rot, trans, rms = rigid_fit(np.array(cam_pts), np.array(lidar_pts))
    mount = Mount.from_optical(rot, trans)
    errors = np.linalg.norm(np.array(cam_pts) @ rot.T + trans - np.array(lidar_pts), axis=1)
    print(f'\n{len(cam_pts)} samples, RMS {rms * 100:.1f} cm; per sample (cm): '
          + ' '.join(f'{e * 100:.1f}' for e in errors))
    if rms > 0.03:
        print('WARNING: over 3 cm. Look for one bad sample above, or a board the LiDAR only half hit.')
    print('camera.mount for truck_hw_pi.yaml:')
    for key, value in vars(mount).items():
        print(f'    {key}: {value:.{1 if key.endswith("deg") else 3}f}')
    check = os.path.expanduser('~/camera_lidar_check.jpg')
    save_check(frame, points, camera, mount, check)
    print(f'Overlay with the fitted mount: {check}. Samples saved in {log}.')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
