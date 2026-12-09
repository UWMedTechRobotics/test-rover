"""Camera calibration math with no ROS or OpenCV imports, so CI can test it (issue #4, Calibration).

Frames (REP 103 / REP 105):
  lidar_link             X forward, Y left, Z up (the LiDAR adapter's output)
  camera_link            the camera body, same axes as lidar_link; `camera.mount` in
                         truck_hw_pi.yaml places it in lidar_link (what the extrinsic calibration fits)
  camera_optical_frame   Z forward, X right, Y down: the frame image pixels and solvePnP live in

Intrinsics are a ROS camera_info YAML (what `ros2 run camera_calibration cameracalibrator` saves):
see CameraModel.from_ros_yaml. Used by nav2_ws/camera_lidar_calib.py now, and by the LiDAR-camera
fusion node later (project LiDAR clusters into YOLO boxes).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# Body axes (X fwd, Y left, Z up) -> optical axes (X right, Y down, Z fwd): p_optical = R @ p_body
OPTICAL_FROM_BODY = np.array([[0.0, -1.0, 0.0],
                              [0.0, 0.0, -1.0],
                              [1.0, 0.0, 0.0]])


def rotation_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Fixed-axis roll, pitch, yaw (radians, as in URDF and static_transform_publisher) -> 3x3."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rpy_from_rotation(r: np.ndarray) -> tuple[float, float, float]:
    """3x3 -> (roll, pitch, yaw) in radians; the inverse of rotation_from_rpy away from pitch +-90 deg."""
    return (math.atan2(r[2, 1], r[2, 2]), math.asin(-max(-1.0, min(1.0, r[2, 0]))),
            math.atan2(r[1, 0], r[0, 0]))


@dataclass
class Mount:
    """Where a child frame sits in its parent: metres and degrees, like lidar.mount in the YAML."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0

    @classmethod
    def from_dict(cls, d: dict | None) -> 'Mount':
        return cls(**{k: float(v) for k, v in (d or {}).items() if k in cls.__dataclass_fields__})

    @classmethod
    def from_transform(cls, rotation: np.ndarray, translation: np.ndarray) -> 'Mount':
        rpy = rpy_from_rotation(rotation)
        return cls(*(float(v) for v in translation), *(math.degrees(a) for a in rpy))

    @classmethod
    def from_optical(cls, rotation: np.ndarray, translation: np.ndarray) -> 'Mount':
        """The camera_link mount for p_parent = rotation @ p_optical + translation."""
        return cls.from_transform(rotation @ OPTICAL_FROM_BODY, translation)

    @property
    def rotation(self) -> np.ndarray:
        return rotation_from_rpy(*(math.radians(a) for a in (self.roll_deg, self.pitch_deg, self.yaw_deg)))

    @property
    def translation(self) -> np.ndarray:
        return np.array([self.x, self.y, self.z])

    def optical_to_parent(self) -> tuple[np.ndarray, np.ndarray]:
        """(R, t) with p_parent = R @ p_optical + t, for a camera mounted here."""
        return self.rotation @ OPTICAL_FROM_BODY.T, self.translation

    def static_tf_args(self, parent: str, child: str) -> list[str]:
        """Arguments for tf2_ros static_transform_publisher (Humble's named-flag form)."""
        values = (self.x, self.y, self.z, *(math.radians(a) for a in (self.roll_deg, self.pitch_deg,
                                                                      self.yaw_deg)))
        flags = ('--x', '--y', '--z', '--roll', '--pitch', '--yaw')
        return [a for f, v in zip(flags, values) for a in (f, f'{v:.6f}')] + [
            '--frame-id', parent, '--child-frame-id', child]


@dataclass
class CameraModel:
    """Pinhole camera with plumb_bob (k1 k2 p1 p2 k3) distortion, in pixels of width x height."""
    width: int
    height: int
    k: np.ndarray                 # 3x3
    d: np.ndarray                 # 5 distortion coefficients (zeros = none)

    @classmethod
    def from_ros_yaml(cls, data: dict) -> 'CameraModel':
        """A ROS camera_info YAML (camera_calibration's ost.yaml) as a dict."""
        model = data.get('distortion_model', 'plumb_bob')
        if model not in ('plumb_bob', 'rational_polynomial'):
            raise ValueError(f'distortion model {model!r} not supported')
        d = np.zeros(5)
        coeffs = np.asarray(data['distortion_coefficients']['data'], float)[:5]
        d[:len(coeffs)] = coeffs
        return cls(int(data['image_width']), int(data['image_height']),
                   np.asarray(data['camera_matrix']['data'], float).reshape(3, 3), d)

    def scaled(self, width: int, height: int) -> 'CameraModel':
        """The same lens at another resolution of the same aspect (e.g. calibrated at 1280x720)."""
        sx, sy = width / self.width, height / self.height
        k = self.k.copy()
        k[0] *= sx
        k[1] *= sy
        return CameraModel(width, height, k, self.d.copy())

    def project(self, points_optical: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Nx3 points in camera_optical_frame -> (Nx2 pixels, N bool: in front and inside the image)."""
        p = np.asarray(points_optical, float).reshape(-1, 3)
        z = p[:, 2]
        front = z > 1e-3
        x = np.where(front, p[:, 0] / np.where(front, z, 1.0), 0.0)
        y = np.where(front, p[:, 1] / np.where(front, z, 1.0), 0.0)
        k1, k2, p1, p2, k3 = self.d
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
        xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        u = self.k[0, 0] * xd + self.k[0, 1] * yd + self.k[0, 2]
        v = self.k[1, 1] * yd + self.k[1, 2]
        inside = front & (u >= 0) & (u < self.width) & (v >= 0) & (v < self.height)
        # Far outside the image the polynomial folds back; only trust points within ~70 deg of the axis
        inside &= r2 < 7.5
        return np.stack([u, v], axis=1), inside


def rigid_fit(src: np.ndarray, dst: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Least-squares rotation R and translation t with dst ~ R @ src + t (Kabsch), and the RMS error.

    Needs at least 3 point pairs that are not on one line; spread them out (near/far, left/right,
    high/low) for a well-conditioned rotation.
    """
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    if len(src) < 3 or src.shape != dst.shape:
        raise ValueError('need at least 3 matching point pairs')
    cs, cd = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((src - cs).T @ (dst - cd))
    sign = np.sign(np.linalg.det(vt.T @ u.T)) or 1.0
    r = vt.T @ np.diag([1.0, 1.0, sign]) @ u.T
    t = cd - r @ cs
    rms = float(np.sqrt(np.mean(np.sum((src @ r.T + t - dst) ** 2, axis=1))))
    return r, t, rms


def fit_plane(points: np.ndarray, tolerance: float = 0.02, iterations: int = 200,
              rng: np.random.Generator | None = None) -> tuple[np.ndarray, float, np.ndarray]:
    """RANSAC plane through Nx3 points: (unit normal n, offset c with n.p = c, inlier mask)."""
    p = np.asarray(points, float)
    if len(p) < 3:
        raise ValueError('need at least 3 points')
    rng = rng or np.random.default_rng(0)
    best = np.zeros(len(p), bool)
    for _ in range(iterations):
        a, b, c = p[rng.choice(len(p), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        inliers = np.abs(p @ n - n @ a) < tolerance
        if inliers.sum() > best.sum():
            best = inliers
    q = p[best]                                            # refit on all inliers (least squares)
    centre = q.mean(0)
    n = np.linalg.svd(q - centre)[2][2]
    return n, float(n @ centre), best
