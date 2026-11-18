"""Pure helpers for the Gazebo click bridge (no ROS): world -> map, and goal checks.

Map convention is the same as sensor localization: `map` = `odom` = the truck's declared start
pose (truck.yaml `spawn`), +X forward, +Y left. Nothing here reads the simulator's state.
"""
import math

# nav_msgs/OccupancyGrid values published by Nav2 costmaps: 100 lethal, 99 inscribed, -1 unknown.
INSCRIBED = 99


def world_to_map(x, y, start_x=0.0, start_y=0.0, start_yaw=0.0):
    """Gazebo world (click) -> map frame, given the declared start pose."""
    if not all(math.isfinite(v) for v in (x, y, start_x, start_y, start_yaw)):
        raise ValueError('Click coordinates must be finite')
    dx, dy = x - start_x, y - start_y
    c, s = math.cos(start_yaw), math.sin(start_yaw)
    return c * dx + s * dy, -s * dx + c * dy


def goal_problem(grid, x, y, clearance=0.08):
    """Why (x, y) in the costmap frame is not a valid goal, or '' when it is.

    grid: dict(origin_x, origin_y, resolution, width, height, data) from an OccupancyGrid.
    A goal is rejected outside the grid, on unknown cells, or when any cell within `clearance`
    metres is lethal/inscribed (the truck would not fit there).
    """
    res, width, height = grid['resolution'], grid['width'], grid['height']
    ix = math.floor((x - grid['origin_x']) / res)
    iy = math.floor((y - grid['origin_y']) / res)
    if not (0 <= ix < width and 0 <= iy < height):
        return 'outside the planning area'
    data = grid['data']
    value = data[iy * width + ix]
    if value < 0:
        return 'unknown space (not observed by the LiDAR)'
    if value >= INSCRIBED:
        return 'on an obstacle seen by the LiDAR'
    r = int(math.ceil(clearance / res))
    for j in range(max(0, iy - r), min(height, iy + r + 1)):
        for i in range(max(0, ix - r), min(width, ix + r + 1)):
            if (math.hypot(i - ix, j - iy) * res <= clearance
                    and data[j * width + i] >= INSCRIBED):
                return 'too close to an obstacle seen by the LiDAR'
    return ''


def _mod2pi(a):
    return a % (2 * math.pi)


def dubins_length(start, goal, radius):
    """Shortest forward-only path length (Dubins: 6 words) from start to goal, ignoring obstacles.

    start, goal: (x, y, yaw). Returns metres. Used to choose an arrival heading that does not
    force the truck into a loop.
    """
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    d = math.hypot(dx, dy) / radius
    theta = math.atan2(dy, dx) if d > 1e-9 else 0.0
    a, b = _mod2pi(start[2] - theta), _mod2pi(goal[2] - theta)
    sa, sb, ca, cb, cab = math.sin(a), math.sin(b), math.cos(a), math.cos(b), math.cos(a - b)
    best = math.inf
    p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb)  # LSL
    if p2 >= -1e-9:
        tmp = math.atan2(cb - ca, d + sa - sb)
        best = min(best, _mod2pi(-a + tmp) + math.sqrt(max(p2, 0.0)) + _mod2pi(b - tmp))
    p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa)  # RSR
    if p2 >= -1e-9:
        tmp = math.atan2(ca - cb, d - sa + sb)
        best = min(best, _mod2pi(a - tmp) + math.sqrt(max(p2, 0.0)) + _mod2pi(-b + tmp))
    p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb)  # LSR
    if p2 >= -1e-9:
        p = math.sqrt(max(p2, 0.0))
        tmp = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        best = min(best, _mod2pi(-a + tmp) + p + _mod2pi(-b + tmp))
    p2 = d * d - 2 + 2 * cab - 2 * d * (sa + sb)  # RSL
    if p2 >= -1e-9:
        p = math.sqrt(max(p2, 0.0))
        tmp = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        best = min(best, _mod2pi(a - tmp) + p + _mod2pi(b - tmp))
    tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8  # RLR
    if abs(tmp) <= 1:
        p = _mod2pi(2 * math.pi - math.acos(tmp))
        t = _mod2pi(a - math.atan2(ca - cb, d - sa + sb) + p / 2)
        best = min(best, t + p + _mod2pi(a - b - t + p))
    tmp = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8  # LRL
    if abs(tmp) <= 1:
        p = _mod2pi(2 * math.pi - math.acos(tmp))
        t = _mod2pi(-a - math.atan2(ca - cb, d + sa - sb) + p / 2)
        best = min(best, t + p + _mod2pi(b - a - t + p))
    return best * radius


def footprint_free(grid, x, y, yaw, footprint):
    """True when the truck rectangle (x_min, x_max, half_width in base_link) at (x, y, yaw)
    touches no lethal/inscribed or unknown cell and stays inside the grid."""
    x_min, x_max, half = footprint
    res = grid['resolution']
    step = res / 2
    c, s = math.cos(yaw), math.sin(yaw)
    nx, ny = int(math.ceil((x_max - x_min) / step)) + 1, int(math.ceil(2 * half / step)) + 1
    for i in range(nx):
        bx = x_min + (x_max - x_min) * i / (nx - 1)
        for j in range(ny):
            by = -half + 2 * half * j / (ny - 1)
            px, py = x + c * bx - s * by, y + s * bx + c * by
            ix = math.floor((px - grid['origin_x']) / res)
            iy = math.floor((py - grid['origin_y']) / res)
            if not (0 <= ix < grid['width'] and 0 <= iy < grid['height']):
                return False
            value = grid['data'][iy * grid['width'] + ix]
            if value < 0 or value >= INSCRIBED:
                return False
    return True


def best_arrival_heading(start, goal_xy, radius, grid=None, footprint=None, steps=72):
    """Arrival yaw with the shortest Dubins path from start whose footprint at the goal is free.

    Falls back to the shortest path overall when no heading is free (the planner then decides).
    """
    candidates = sorted((dubins_length(start, (*goal_xy, yaw), radius), yaw)
                        for yaw in (2 * math.pi * k / steps - math.pi for k in range(steps)))
    if grid is not None and footprint is not None:
        for _, yaw in candidates:
            if footprint_free(grid, goal_xy[0], goal_xy[1], yaw, footprint):
                return yaw
    return candidates[0][1]


def path_cost(poses, reverse_weight=2.0):
    """Length of a nav_msgs/Path pose list, with reverse segments weighted (prefer forward).

    A segment is reverse when the motion points against the pose's heading.
    """
    cost = 0.0
    for a, b in zip(poses, poses[1:]):
        dx = b.pose.position.x - a.pose.position.x
        dy = b.pose.position.y - a.pose.position.y
        q = a.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        step = math.hypot(dx, dy)
        reverse = dx * math.cos(yaw) + dy * math.sin(yaw) < -1e-6
        cost += step * (reverse_weight if reverse else 1.0)
    return cost
