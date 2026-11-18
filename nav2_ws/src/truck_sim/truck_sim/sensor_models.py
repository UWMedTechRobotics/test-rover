"""Pure-Python sensor error models and frame maths for localization:=sensors (no ROS)."""
import math

import numpy as np


class GaussMarkov:
    """First-order Gauss-Markov process: a slowly wandering error with a given steady-state std."""

    def __init__(self, stddev, correlation_time, rng, size=1, initial=None):
        self.stddev, self.tau, self.rng = float(stddev), float(correlation_time), rng
        self.value = (np.zeros(size) if initial is None else np.asarray(initial, dtype=float))

    def step(self, dt):
        if dt <= 0 or self.stddev <= 0:
            return self.value
        a = math.exp(-dt / self.tau)
        self.value = a * self.value + self.stddev * math.sqrt(1 - a * a) * self.rng.standard_normal(
            self.value.shape)
        return self.value


class Bno055Errors:
    """BNO055 error model on top of Gazebo's white noise.

    - Gyro: a per-run zero-rate offset plus a slowly drifting bias (Gauss-Markov), per axis.
    - Fused orientation: the BNO055 heading is magnetometer-referenced, so it does not drift
      without bound; its error is a constant calibration offset plus a slowly wandering part,
      plus white noise on roll/pitch/yaw.
    """

    def __init__(self, p, rng):
        self.p, self.rng = p, rng
        initial = rng.normal(0.0, p['gyro_bias_initial_stddev'], 3)
        self.gyro_drift = GaussMarkov(p['gyro_bias_drift_stddev'], p['gyro_bias_correlation_time'], rng, 3)
        self.gyro_offset = initial
        self.heading = GaussMarkov(math.radians(p['heading_drift_stddev_deg']),
                                   p['heading_correlation_time'], rng)

    def step(self, dt):
        """Returns (gyro_bias[3] rad/s, (roll, pitch, yaw) orientation error rad)."""
        bias = self.gyro_offset + self.gyro_drift.step(dt)
        white = self.rng.normal(0.0, math.radians(self.p['orientation_noise_deg']), 3)
        yaw = math.radians(self.p['heading_offset_deg']) + float(self.heading.step(dt)[0])
        return bias, (white[0], white[1], white[2] + yaw)

    def orientation_variance(self):
        return math.radians(self.p['orientation_noise_deg']) ** 2

    def heading_variance(self):
        return (math.radians(self.p['heading_offset_deg']) ** 2
                + math.radians(self.p['heading_drift_stddev_deg']) ** 2
                + self.orientation_variance())

    def gyro_variance(self, white_stddev):
        return (white_stddev ** 2 + self.p['gyro_bias_initial_stddev'] ** 2
                + self.p['gyro_bias_drift_stddev'] ** 2)


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                     cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy])  # x, y, z, w


def quat_mul(a, b):
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b
    return np.array([w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2])


def quat_from_matrix(m):
    m = np.asarray(m, dtype=float)
    t = np.trace(m)
    if t > 0:
        s = 2 * math.sqrt(t + 1)
        return np.array([(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s,
                         (m[1, 0] - m[0, 1]) / s, s / 4])
    i = int(np.argmax(np.diag(m)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * math.sqrt(1 + m[i, i] - m[j, j] - m[k, k])
    q = np.zeros(4)
    q[i] = s / 4
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    q[3] = (m[k, j] - m[j, k]) / s
    return q


def homogeneous(rotation, translation):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = rotation, translation
    return t


def lidar_to_base_pose(lidar_pose, base_T_lidar):
    """LiDAR odometry pose of the LiDAR (relative to its first frame) -> pose of base_link in odom.

    odom is defined as base_link's pose at the first frame, so
    odom_T_base(t) = base_T_lidar @ lidar0_T_lidar(t) @ inv(base_T_lidar).
    """
    return base_T_lidar @ lidar_pose @ np.linalg.inv(base_T_lidar)


def above_floor(xyz, base_T_lidar, min_height):
    """LiDAR-frame points whose height in base_link is above min_height (drops the floor).

    The flat floor is most of every scan but only constrains z, roll and pitch; left in, it pins
    ICP's x/y to "no motion" (measured: 98 % floor, KISS-ICP reported 0 m over a 2.8 m drive).
    """
    z = xyz @ base_T_lidar[2, :3] + base_T_lidar[2, 3]
    return xyz[z > min_height]


def yaw_of_matrix(m):
    return math.atan2(m[1, 0], m[0, 0])


def relative_errors(truth, estimate):
    """Per-sample (position error, |heading error|) after aligning both tracks at their start.

    truth, estimate: sequences of (x, y, yaw) sampled at the same instants.
    """
    def rel(track):
        x0, y0, h0 = track[0]
        c, s = math.cos(-h0), math.sin(-h0)
        return [(c * (x - x0) - s * (y - y0), s * (x - x0) + c * (y - y0), h - h0) for x, y, h in track]

    out = []
    for (tx, ty, th), (ex, ey, eh) in zip(rel(truth), rel(estimate)):
        out.append((math.hypot(ex - tx, ey - ty), abs(math.atan2(math.sin(eh - th), math.cos(eh - th)))))
    return out
