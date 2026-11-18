"""ROS-independent safety logic for the truck command gate. Units: metres, seconds, rad.

Adapted from the boat's vrx_nav2/core.py (freshness gate, swept-footprint obstacle check), for a
small Ackermann truck instead of a thrust-driven boat.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Sample:
    """Freshness of one input stream, in wall and simulation time (copied from the boat)."""
    wall: float = -math.inf
    stamp: float = -math.inf

    def update(self, wall, stamp, sim_now, max_sim_age=0.8):
        if not all(math.isfinite(v) for v in (wall, stamp, sim_now)):
            return False
        if stamp <= self.stamp or not -.05 <= sim_now - stamp <= max_sim_age:
            return False
        self.wall, self.stamp = wall, stamp
        return True

    def fresh(self, wall, sim_now, timeout, max_sim_age=0.8):
        return (0 <= wall - self.wall <= timeout
                and -.05 <= sim_now - self.stamp <= max_sim_age)


def limit_command(v, w, max_speed, min_turning_radius, max_reverse_speed=0.0):
    """Speed-capped command whose curvature an Ackermann truck can follow.

    Returns (v, w, note). Reverse is allowed up to max_reverse_speed (0 = refused). Turning on
    the spot is refused (zero).
    """
    if not (math.isfinite(v) and math.isfinite(w)):
        return 0.0, 0.0, 'non-finite command'
    if v <= -0.01 and max_reverse_speed <= 0.0:
        return 0.0, 0.0, 'reverse refused'
    if abs(v) < 0.01:
        return 0.0, 0.0, 'spin refused' if abs(w) > 0.01 else ''
    v = min(v, max_speed) if v > 0 else max(v, -max_reverse_speed)
    w_max = abs(v) / min_turning_radius
    note = 'curvature limited' if abs(w) > w_max else ''
    return v, max(-w_max, min(w_max, w)), note


def stop_distance(speed, reserve, reaction_time, deceleration):
    speed = max(0.0, speed)
    return reserve + speed * reaction_time + speed * speed / (2 * deceleration)


def imminent_obstacle(points, speed, yaw_rate, footprint, reserve=0.12, reaction_time=0.3,
                      deceleration=0.8, steps=10):
    """True if real returns (base_link x, y) lie in the footprint swept over the stopping distance.

    footprint: (x_min, x_max, half_width) in base_link. The sweep follows the commanded arc.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 3)[:, :2]
    if not len(points):
        return False
    x_min, x_max, half_width = footprint
    distance = stop_distance(speed, reserve, reaction_time, deceleration)
    curvature = yaw_rate / speed if speed > 0.05 else 0.0
    for s in np.linspace(0.0, distance, steps):
        if abs(curvature) > 1e-3:
            angle = curvature * s
            cx, cy = math.sin(angle) / curvature, (1 - math.cos(angle)) / curvature
        else:
            angle, cx, cy = 0.0, s, 0.0
        c, sn = math.cos(angle), math.sin(angle)
        dx, dy = points[:, 0] - cx, points[:, 1] - cy
        x = dx * c + dy * sn
        y = -dx * sn + dy * c
        if np.any((x > x_min) & (x < x_max) & (np.abs(y) < half_width)):
            return True
    return False


def band_points(xyz_base, min_height, max_height):
    """Returns in base_link inside the obstacle height band."""
    xyz_base = np.asarray(xyz_base, dtype=float).reshape(-1, 3)
    keep = np.isfinite(xyz_base).all(axis=1)
    keep &= (xyz_base[:, 2] >= min_height) & (xyz_base[:, 2] <= max_height)
    return xyz_base[keep]
