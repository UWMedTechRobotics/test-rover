"""Track LiDAR obstacles in odom and retire occupied voxels on measured free space."""
from collections import deque
from dataclasses import dataclass

import numpy as np


VOXEL = 0.05
MARK_RANGE = 4.0
CLEAR_RANGE = 5.0
TOPIC = '/lidar/obstacle_memory'
_ANGLE_BINS = (360, 180)  # azimuth and elevation at one degree per bin
_NEIGHBORS = np.array([(x, y) for x in (-1, 0, 1) for y in (-1, 0, 1)])


def angle_bins(points):
    x, y, z = points.T
    azimuth = np.rad2deg(np.arctan2(y, x)) + 180
    elevation = np.rad2deg(np.arctan2(z, np.hypot(x, y))) + 90
    return np.minimum(np.floor(np.c_[azimuth, elevation]).astype(int), _ANGLE_BINS - np.ones(2, int))


def cleared_voxels(keys, returns, origin, rotation):
    """Test occupied cubes against real rays in nearby angular bins.

    The nearest return in each bin limits free space at occlusions. A return must
    be beyond the far face of the cube. Missing returns provide no evidence.
    """
    if not len(keys) or not len(returns):
        return np.zeros(len(keys), dtype=bool)

    distances = np.linalg.norm(returns, axis=1)
    order = np.argsort(distances, kind='stable')
    bins = angle_bins(returns[order])
    lookup = np.full(np.prod(_ANGLE_BINS), -1, dtype=int)
    unique_bins, first = np.unique(np.ravel_multi_index(bins.T, _ANGLE_BINS), return_index=True)
    lookup[unique_bins] = order[first]
    lookup = lookup.reshape(_ANGLE_BINS)

    centers = ((keys + 0.5) * VOXEL - origin) @ rotation
    candidates = angle_bins(centers)[:, None, :] + _NEIGHBORS
    candidates[..., 0] %= _ANGLE_BINS[0]
    candidates[..., 1] = np.clip(candidates[..., 1], 0, _ANGLE_BINS[1] - 1)
    indices = lookup[candidates[..., 0], candidates[..., 1]]
    rays = (returns[indices] / distances[indices][..., None]) @ rotation.T

    lower = keys[:, None, :] * VOXEL - origin
    upper = lower + VOXEL
    parallel = np.abs(rays) < 1e-9
    divisor = np.where(parallel, 1.0, rays)
    a, b = lower / divisor, upper / divisor
    enter = np.max(np.where(parallel, -np.inf, np.minimum(a, b)), axis=2)
    leave = np.min(np.where(parallel, np.inf, np.maximum(a, b)), axis=2)
    miss = np.any(parallel & ((lower > 0) | (upper < 0)), axis=2)
    return np.any((indices >= 0) & ~miss & (leave > np.maximum(0.0, enter))
                  & (leave + 0.02 < np.minimum(distances[indices], CLEAR_RANGE)), axis=1)


def clusters(keys):
    """Connect floor-plane bins of adjacent occupied voxels."""
    bins = {}
    for key in keys:
        cell = key[0] // 3, key[1] // 3
        bins.setdefault(cell, []).append(key)
    while bins:
        (x, y), points = bins.popitem()
        frontier = [(x, y)]
        while frontier:
            x, y = frontier.pop()
            for dx, dy in _NEIGHBORS:
                neighbor = x + dx, y + dy
                nearby = bins.pop(neighbor, None)
                if nearby:
                    points.extend(nearby)
                    frontier.append(neighbor)
        yield points


@dataclass
class Track:
    center: np.ndarray
    anchor: np.ndarray
    stable_since: float
    last_seen: float
    stationary: bool = False


class ObstacleMemory:
    """Share one occupied-voxel snapshot between the two Nav2 costmaps."""

    def __init__(self, size):
        self.width = int(np.ceil(size / VOXEL))
        self.cells = {}  # voxel -> (last observation time, stationary)
        self.tracks = []

    def mark(self, occupied, stamp):
        available = [track for track in self.tracks if stamp - track.last_seen <= 0.5]
        active = []
        for cluster in clusters(occupied):
            center = (np.mean(cluster, axis=0)[:2] + 0.5) * VOXEL
            track = min(available, key=lambda candidate: np.linalg.norm(candidate.center - center),
                        default=None)
            if track is None or np.linalg.norm(track.center - center) > 0.45:
                track = Track(center, center, stamp, stamp)
            else:
                available = [candidate for candidate in available if candidate is not track]
                if np.linalg.norm(track.anchor - center) > 0.12:
                    track.anchor, track.stable_since = center, stamp
                track.center, track.last_seen = center, stamp
                track.stationary = bool(stamp - track.stable_since >= 1.0)
            active.append(track)
            for key in cluster:
                self.cells[key] = stamp, track.stationary
        self.tracks = active + available

    def update(self, obstacles, returns, origin, rotation, stamp):
        distances = np.linalg.norm(obstacles, axis=1)
        points = obstacles[(distances > 0) & (distances <= MARK_RANGE)]
        occupied = set(map(tuple, np.floor((points @ rotation.T + origin) / VOXEL).astype(int)))

        distances = np.linalg.norm(returns, axis=1)
        # Far returns still provide free-space evidence up to CLEAR_RANGE.
        returns = returns[np.isfinite(distances) & (distances > 0)]
        candidates = list(self.cells.keys() - occupied)
        if candidates:
            cleared = cleared_voxels(np.asarray(candidates), returns, origin, rotation)
            half_width = self.width / 2
            center = origin[:2] / VOXEL
            for key, free in zip(candidates, cleared):
                seen, stationary = self.cells[key]
                dx, dy = key[0] + 0.5 - center[0], key[1] + 0.5 - center[1]
                outside_window = max(abs(dx), abs(dy)) > half_width
                # Keep occluded detections inside the sensing horizon until there is
                # a ray through them. Stationary cells also persist beyond that horizon.
                expired = (not stationary and stamp - seen > 0.5
                           and np.hypot(dx, dy) * VOXEL > CLEAR_RANGE)
                if free or outside_window or expired:
                    del self.cells[key]
        self.mark(occupied, stamp)

        start = np.floor(origin[:2] / VOXEL).astype(int) - self.width // 2
        grid = np.zeros((self.width, self.width), dtype=np.int8)
        if self.cells:
            indices = np.array(list(self.cells))[:, :2] - start
            x, y = indices[np.all((indices >= 0) & (indices < self.width), axis=1)].T
            grid[y, x] = 100
        return start * VOXEL, grid


def rotation_matrix(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return np.array([[1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
                     [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
                     [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])


def main():
    from array import array

    import message_filters
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = Node('obstacle_memory')
    marks = node.declare_parameter('obstacle_topic', '/lidar/obstacles').value
    memory = ObstacleMemory(float(node.declare_parameter('size', 17.0).value))
    transforms = Buffer()
    listener = TransformListener(transforms, node)
    grid_pub = node.create_publisher(
        OccupancyGrid, TOPIC, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    raw_sub = message_filters.Subscriber(node, PointCloud2, '/lidar/points',
                                         qos_profile=qos_profile_sensor_data)
    mark_sub = message_filters.Subscriber(node, PointCloud2, marks,
                                          qos_profile=qos_profile_sensor_data)
    sync = message_filters.TimeSynchronizer([raw_sub, mark_sub], 6)
    pending = deque(maxlen=6)
    last_stamp = -1

    def on_pair(raw, obstacles):
        if raw.header.frame_id and raw.header.frame_id == obstacles.header.frame_id:
            pending.append((raw, obstacles))

    def xyz(msg):
        points = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        return points[np.all(np.isfinite(points), axis=1)]

    def update():
        nonlocal last_stamp
        # The EKF transform can arrive just after the paired clouds.
        for raw, obstacles in reversed(pending):
            stamp = Time.from_msg(raw.header.stamp)
            if stamp.nanoseconds <= last_stamp:
                continue
            try:
                transform = transforms.lookup_transform('odom', raw.header.frame_id, stamp).transform
            except TransformException:
                continue
            last_stamp = stamp.nanoseconds
            pending.clear()
            translation = transform.translation
            origin = np.array([translation.x, translation.y, translation.z])
            returns = xyz(raw)
            if not len(returns):
                return
            start, grid = memory.update(xyz(obstacles), returns, origin,
                                        rotation_matrix(transform.rotation), last_stamp * 1e-9)
            message = OccupancyGrid()
            message.header.stamp, message.header.frame_id = raw.header.stamp, 'odom'
            message.info.resolution = VOXEL
            message.info.width = message.info.height = memory.width
            message.info.origin.position.x, message.info.origin.position.y = map(float, start)
            message.info.origin.orientation.w = 1.0
            message.data = array('b', grid.tobytes())
            grid_pub.publish(message)
            return

    sync.registerCallback(on_pair)
    node.create_timer(0.02, update)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        listener.unregister()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
