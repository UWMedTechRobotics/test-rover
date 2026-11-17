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
