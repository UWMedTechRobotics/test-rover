"""Track LiDAR obstacles in odom and retire occupied voxels on measured free space."""
from collections import deque
from dataclasses import dataclass

import numpy as np


VOXEL = 0.05
MARK_RANGE = 4.0
CLEAR_RANGE = 5.0
TOPIC = '/lidar/obstacle_memory'
HEARTBEAT_TOPIC = TOPIC + '/heartbeat'
UPDATE_PERIOD = 0.2  # Match the 5 Hz local costmap.
_ANGLE_BINS = (360, 180)  # azimuth and elevation at one degree per bin
_CLUSTER_NEIGHBORS = tuple((x, y) for x in (-1, 0, 1) for y in (-1, 0, 1) if x or y)
_RAY_NEIGHBORS = np.array(((0, 0), *_CLUSTER_NEIGHBORS))


def angle_bins(points):
    x, y, z = points.T
    azimuth = np.rad2deg(np.arctan2(y, x)) + 180
    elevation = np.rad2deg(np.arctan2(z, np.hypot(x, y))) + 90
    return np.minimum(np.floor(np.c_[azimuth, elevation]).astype(int), _ANGLE_BINS - np.ones(2, int))


def cleared_voxels(keys, returns, origin, rotation, distances=None):
    """Test occupied cubes against real rays in nearby angular bins.

    The nearest return in each bin limits free space at occlusions. A return must
    be beyond the far face of the cube. Missing returns provide no evidence.
    """
    if not len(keys) or not len(returns):
        return np.zeros(len(keys), dtype=bool)

    if distances is None:
        distances = np.linalg.norm(returns, axis=1)
    bins = angle_bins(returns)
    flat_bins = bins[:, 0] * _ANGLE_BINS[1] + bins[:, 1]
    bin_count = _ANGLE_BINS[0] * _ANGLE_BINS[1]
    nearest = np.full(bin_count, np.inf)
    np.minimum.at(nearest, flat_bins, distances)
    first_hits = np.flatnonzero(distances == nearest[flat_bins])
    lookup = np.full(bin_count, len(returns), dtype=int)
    np.minimum.at(lookup, flat_bins[first_hits], first_hits)
    lookup = lookup.reshape(_ANGLE_BINS)

    centers = ((keys + 0.5) * VOXEL - origin) @ rotation
    candidates = angle_bins(centers)[:, None, :] + _RAY_NEIGHBORS
    candidates[..., 0] %= _ANGLE_BINS[0]
    candidates[..., 1] = np.clip(candidates[..., 1], 0, _ANGLE_BINS[1] - 1)
    indices = lookup[candidates[..., 0], candidates[..., 1]]
    key_rows, ray_columns = np.nonzero(indices < len(returns))
    ray_indices = indices[key_rows, ray_columns]
    hits = distances[ray_indices]
    rays = (returns[ray_indices] / hits[:, None]) @ rotation.T

    lower = keys[key_rows] * VOXEL - origin
    upper = lower + VOXEL
    parallel = np.abs(rays) < 1e-9
    divisor = np.where(parallel, 1.0, rays)
    a, b = lower / divisor, upper / divisor
    enter = np.max(np.where(parallel, -np.inf, np.minimum(a, b)), axis=1)
    leave = np.min(np.where(parallel, np.inf, np.maximum(a, b)), axis=1)
    miss = np.any(parallel & ((lower > 0) | (upper < 0)), axis=1)
    reaches_beyond = ~miss & (leave > np.maximum(0.0, enter)) & (leave + 0.02 < np.minimum(hits, CLEAR_RANGE))
    cleared = np.zeros(len(keys), dtype=bool)
    cleared[key_rows[reaches_beyond]] = True
    return cleared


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
            for dx, dy in _CLUSTER_NEIGHBORS:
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

        candidates = list(self.cells.keys() - occupied)
        if candidates:
            keys = np.asarray(candidates)
            offsets = (keys + 0.5) * VOXEL - origin
            ranges = np.linalg.norm(offsets, axis=1)
            in_reach = ranges <= CLEAR_RANGE + np.sqrt(3.0) * VOXEL / 2
            clear = np.zeros(len(keys), dtype=bool)
            if np.any(in_reach):
                distances = np.linalg.norm(returns, axis=1)
                valid = np.isfinite(distances) & (distances > 0)
                # Far returns still provide free-space evidence up to CLEAR_RANGE.
                clear[in_reach] = cleared_voxels(
                    keys[in_reach], returns[valid], origin, rotation, distances[valid])
            outside_window = np.max(np.abs(offsets[:, :2]), axis=1) > self.width * VOXEL / 2
            beyond_horizon = np.linalg.norm(offsets[:, :2], axis=1) > CLEAR_RANGE
            for index in np.flatnonzero(beyond_horizon & ~outside_window):
                seen, stationary = self.cells[candidates[index]]
                # Occluded cells in the sensing horizon stay occupied until a ray clears them.
                if not stationary and stamp - seen > 0.5:
                    clear[index] = True
            for index in np.flatnonzero(clear | outside_window):
                del self.cells[candidates[index]]
        self.mark(occupied, stamp)

        # Snap the snapshot center to 25 cm. The 1 m size margin covers this
        # offset while avoiding a new full map every time the vehicle moves one cell.
        start = np.rint(origin[:2] / (5 * VOXEL)).astype(int) * 5 - self.width // 2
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
    from std_msgs.msg import Header
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = Node('obstacle_memory')
    marks = node.declare_parameter('obstacle_topic', '/lidar/obstacles').value
    memory = ObstacleMemory(float(node.declare_parameter('size', 17.0).value))
    transforms = Buffer()
    listener = TransformListener(transforms, node)
    grid_pub = node.create_publisher(
        OccupancyGrid, TOPIC, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    heartbeat = node.create_publisher(Header, HEARTBEAT_TOPIC, 1)
    raw_sub = message_filters.Subscriber(node, PointCloud2, '/lidar/points',
                                         qos_profile=qos_profile_sensor_data)
    mark_sub = message_filters.Subscriber(node, PointCloud2, marks,
                                          qos_profile=qos_profile_sensor_data)
    sync = message_filters.TimeSynchronizer([raw_sub, mark_sub], 6)
    pending = deque(maxlen=6)
    last_stamp = -1
    last_start, last_grid = None, None

    def on_pair(raw, obstacles):
        if raw.header.frame_id and raw.header.frame_id == obstacles.header.frame_id:
            pending.append((raw, obstacles))

    def xyz(msg):
        points = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        return points[np.all(np.isfinite(points), axis=1)]

    def update():
        nonlocal last_stamp, last_start, last_grid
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
            header = Header(stamp=raw.header.stamp, frame_id='odom')
            if not (np.array_equal(start, last_start) and np.array_equal(grid, last_grid)):
                message = OccupancyGrid()
                message.header = header
                message.info.resolution = VOXEL
                message.info.width = message.info.height = memory.width
                message.info.origin.position.x, message.info.origin.position.y = map(float, start)
                message.info.origin.orientation.w = 1.0
                message.data = array('b', grid.tobytes())
                grid_pub.publish(message)
                last_start, last_grid = start, grid
            heartbeat.publish(header)
            return

    sync.registerCallback(on_pair)
    node.create_timer(UPDATE_PERIOD, update)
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
