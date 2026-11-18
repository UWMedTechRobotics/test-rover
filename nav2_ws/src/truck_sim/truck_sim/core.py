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


def footprint_distance(points_xy, footprint):
    """Distance (m) of each base_link point (x, y) to the footprint rectangle; 0 inside."""
    pts = np.asarray(points_xy, dtype=float).reshape(-1, 2)
    x_min, x_max, half_width = footprint
    dx = np.maximum(np.maximum(x_min - pts[:, 0], pts[:, 0] - x_max), 0.0)
    dy = np.maximum(np.abs(pts[:, 1]) - half_width, 0.0)
    return np.hypot(dx, dy)


def sector_minima(points_xy, footprint, watch_range, sectors=16):
    """Nearest obstacle distance to the footprint per direction sector around the truck.

    Sectors are angles around the footprint centre in base_link; inf where nothing is within
    watch_range.
    """
    pts = np.asarray(points_xy, dtype=float).reshape(-1, 2)
    out = np.full(sectors, math.inf)
    if not len(pts):
        return out
    d = footprint_distance(pts, footprint)
    near = d < watch_range
    cx = 0.5 * (footprint[0] + footprint[1])
    angle = np.arctan2(pts[near, 1], pts[near, 0] - cx)
    index = ((angle + math.pi) / (2 * math.pi) * sectors).astype(int) % sectors
    np.minimum.at(out, index, d[near])
    return out


def in_fov(points_xy, lidar_xy_yaw, half_fov, max_range):
    """Mask of base_link points inside a LiDAR's horizontal field of view (lidar x, y, yaw in base_link)."""
    pts = np.asarray(points_xy, dtype=float).reshape(-1, 2)
    lx, ly, lyaw = lidar_xy_yaw
    dx, dy = pts[:, 0] - lx, pts[:, 1] - ly
    bearing = np.arctan2(dy, dx) - lyaw
    bearing = np.arctan2(np.sin(bearing), np.cos(bearing))
    return (np.abs(bearing) < half_fov) & (np.hypot(dx, dy) < max_range)


def transform_xy(points_xy, x, y, yaw):
    """Apply the 2D pose (x, y, yaw) to points: frame A coordinates -> parent frame."""
    pts = np.asarray(points_xy, dtype=float).reshape(-1, 2)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack([x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]])


def relative_pose(a, b):
    """Pose of b expressed in frame a (both (x, y, yaw) in the same parent frame)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(a[2]), math.sin(a[2])
    return (c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])))


def approaching_obstacle(prev_xy, prev_pose, cur_xy, cur_pose, dt, footprint, lidar_xy_yaw,
                         half_fov, watch_range=1.0, min_closing_speed=0.4, max_time_to_contact=1.0,
                         sectors=16, fov_margin=math.radians(8.0), max_closing_speed=4.0,
                         max_own_speed=0.6, max_own_yaw_rate=3.0):
    """Something closing in on the truck faster than the truck's own motion explains.

    prev_xy, cur_xy: obstacle points (base_link x, y) of two consecutive scans; prev_pose,
    cur_pose: the truck's odometry pose (x, y, yaw) at each scan. The previous points are moved
    into the current base_link frame, so a static obstacle keeps its distance whatever the truck
    does; only points the LiDAR could also see in the previous scan are compared (an obstacle
    coming into view at the edge of the field of view is not an approach).
    Implausible pairs are skipped: the truck's own odometry moving faster than max_own_speed /
    max_own_yaw_rate (a localization jump would fake an approach), and closing speeds above
    max_closing_speed (treated as a glitch; the swept-footprint stop still covers the path).
    Returns (detected, worst closing speed m/s, time to contact s, distance m).
    """
    if dt <= 1e-3:
        return False, 0.0, math.inf, math.inf
    own = relative_pose(prev_pose, cur_pose)
    if math.hypot(own[0], own[1]) / dt > max_own_speed or abs(own[2]) / dt > max_own_yaw_rate:
        return False, 0.0, math.inf, math.inf
    # previous points -> current base_link
    rel = relative_pose(cur_pose, prev_pose)
    prev_now = transform_xy(prev_xy, *rel)
    # current points that were inside the previous scan's field of view
    prev_lidar = transform_xy([lidar_xy_yaw[:2]], *rel)[0]
    prev_lidar_yaw = lidar_xy_yaw[2] + rel[2]
    cur = np.asarray(cur_xy, dtype=float).reshape(-1, 2)
    cur = cur[in_fov(cur, (prev_lidar[0], prev_lidar[1], prev_lidar_yaw), half_fov - fov_margin, 30.0)]
    before = sector_minima(prev_now, footprint, watch_range + 0.5, sectors)
    now = sector_minima(cur, footprint, watch_range, sectors)
    best = (False, 0.0, math.inf, math.inf)
    for b, n in zip(before, now):
        if not (math.isfinite(b) and math.isfinite(n)):
            continue
        closing = (b - n) / dt
        if closing <= 0.0:
            continue
        ttc = n / closing
        hit = min_closing_speed < closing <= max_closing_speed and ttc < max_time_to_contact
        if hit and (not best[0] or ttc < best[2]) or not best[0] and closing > best[1]:
            best = (hit, closing, ttc, n)
    return best
