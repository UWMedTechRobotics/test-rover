"""Remember LiDAR obstacles in odom; forget them when the LiDAR sees through them.

ground_filter feeds every scan in (it already holds the cloud, so nothing is deserialized twice)
and publishes the snapshot that both rolling Nav2 costmaps read through a StaticLayer.

Rules, per 5 cm voxel in odom:
- A current obstacle return marks the voxel (and wins over any clearing in the same scan).
- A voxel is cleared when every ray near its direction reaches clearly beyond it: seen through.
  A missing return proves nothing, and a nearer return (occlusion) keeps the voxel.
- A voxel seen for STATIONARY_AFTER seconds or more is stationary: it is kept until seen through
  or until it leaves the window. Anything younger (a person walking by) is also forgotten
  TRANSIENT_TTL after its last sighting once it is beyond the sensing horizon.

Everything is whole-array numpy (sorted integer voxel keys, one range image per scan): no Python
loop runs per point or per voxel, so the cost stays flat as the memory fills.
"""
import numpy as np


VOXEL = 0.05
MARK_RANGE = 4.0
CLEAR_RANGE = 5.0
STATIONARY_AFTER = 1.0
TRANSIENT_TTL = 0.5
UPDATE_PERIOD = 0.2  # Match the 5 Hz local costmap.
TOPIC = '/lidar/obstacle_memory'
HEARTBEAT_TOPIC = TOPIC + '/heartbeat'

_BINS = (360, 180)                              # range image: 1 degree azimuth x elevation
_MARGIN = np.sqrt(3.0) * VOXEL / 2 + 0.02       # a return must lie beyond the voxel's far side
_OFFSET, _BITS = 1 << 20, 21                    # voxel index -> 21 bits per axis in one int64


def encode(ijk):
    ijk = np.asarray(ijk, dtype=np.int64) + _OFFSET
    return (ijk[:, 0] << 2 * _BITS) | (ijk[:, 1] << _BITS) | ijk[:, 2]


def decode(keys):
    mask = (1 << _BITS) - 1
    return np.stack([keys >> 2 * _BITS, (keys >> _BITS) & mask, keys & mask], axis=1) - _OFFSET


def angle_bins(points):
    x, y, z = points.T
    azimuth = np.minimum((np.degrees(np.arctan2(y, x)) + 180).astype(int), _BINS[0] - 1)
    elevation = np.minimum((np.degrees(np.arctan2(z, np.hypot(x, y))) + 90).astype(int), _BINS[1] - 1)
    return azimuth, elevation


def range_image(returns):
    """Nearest return per bin, then the nearest over each 3x3 neighbourhood (azimuth wraps).

    Bins without a return stay inf and so add no evidence of free space.
    """
    image = np.full(_BINS[0] * _BINS[1], np.inf)
    azimuth, elevation = angle_bins(returns)
    np.minimum.at(image, azimuth * _BINS[1] + elevation, np.linalg.norm(returns, axis=1))
    image = np.pad(image.reshape(_BINS), ((1, 1), (1, 1)), constant_values=np.inf)
    image[0], image[-1] = image[-2], image[1]
    rows = np.minimum(np.minimum(image[:-2], image[1:-1]), image[2:])
    return np.minimum(np.minimum(rows[:, :-2], rows[:, 1:-1]), rows[:, 2:])


def cleared_voxels(keys, returns, origin, rotation):
    """True for voxels (odom indices) that every nearby ray of this scan reached past.

    origin and rotation place the sensor in odom; returns are in the sensor frame.
    """
    if not len(keys) or not len(returns):
        return np.zeros(len(keys), dtype=bool)
    local = ((np.asarray(keys) + 0.5) * VOXEL - origin) @ rotation
    depth = range_image(returns)[angle_bins(local)]
    distance = np.linalg.norm(local, axis=1) + _MARGIN
    return np.isfinite(depth) & (depth > distance) & (distance < CLEAR_RANGE)


class ObstacleMemory:
    """Occupied voxels as sorted keys with first and last sighting times."""

    def __init__(self, size):
        self.width = int(np.ceil(size / VOXEL))
        self.keys = np.empty(0, dtype=np.int64)
        self.first = np.empty(0)
        self.seen = np.empty(0)

    @property
    def stationary(self):
        return self.seen - self.first >= STATIONARY_AFTER

    def update(self, obstacles, returns, origin, rotation, stamp):
        """Fold one scan in. Returns (grid origin in odom, width x width int8 grid)."""
        distance = np.linalg.norm(obstacles, axis=1)
        points = obstacles[(distance > 0) & (distance <= MARK_RANGE)]
        hits = np.unique(encode(np.floor((points @ rotation.T + origin) / VOXEL)))

        voxels = decode(self.keys)
        planar = (voxels[:, :2] + 0.5) * VOXEL - origin[:2]
        hit = np.isin(self.keys, hits, assume_unique=True)
        returns = returns[np.isfinite(returns).all(axis=1)]
        forget = ~hit & (np.hypot(*planar.T) > CLEAR_RANGE) & ~self.stationary \
            & (stamp - self.seen > TRANSIENT_TTL)
        drop = (~hit & cleared_voxels(voxels, returns, origin, rotation)) | forget \
            | (np.abs(planar).max(axis=1) > self.width * VOXEL / 2)
        self.seen[hit] = stamp

        new = hits[~np.isin(hits, self.keys, assume_unique=True)]
        keep = ~drop
        keys = np.concatenate([self.keys[keep], new])
        order = np.argsort(keys)
        self.keys = keys[order]
        self.first = np.concatenate([self.first[keep], np.full(len(new), stamp)])[order]
        self.seen = np.concatenate([self.seen[keep], np.full(len(new), stamp)])[order]

        # Snap the snapshot to 25 cm: the 1 m size margin covers the offset, and the grid moves
        # (a full map for Nav2) only every 25 cm of travel instead of every cell.
        start = np.rint(origin[:2] / (5 * VOXEL)).astype(int) * 5 - self.width // 2
        grid = np.zeros((self.width, self.width), dtype=np.int8)
        cells = decode(self.keys)[:, :2] - start
        x, y = cells[((cells >= 0) & (cells < self.width)).all(axis=1)].T
        grid[y, x] = 100
        return start * VOXEL, grid


def rotation_matrix(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return np.array([[1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
                     [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
                     [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])


def attach(node, size):
    """Run the memory inside a node that already has each scan. Returns feed(header, xyz,
    obstacles): call it per scan; a 5 Hz timer folds in the newest scan whose odom pose is known.
    """
    from array import array

    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from std_msgs.msg import Header
    from tf2_ros import Buffer, TransformException, TransformListener

    memory = ObstacleMemory(size)
    transforms = Buffer()
    node._obstacle_memory_tf = TransformListener(transforms, node)   # keep it alive
    grid_pub = node.create_publisher(
        OccupancyGrid, TOPIC, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    heartbeat = node.create_publisher(Header, HEARTBEAT_TOPIC, 1)
    pending = []   # newest last; arrays only, so holding a few scans is cheap
    last = {'stamp': -1, 'start': None, 'grid': None}

    def feed(header, xyz, obstacles):
        pending.append((header, xyz, obstacles))
        del pending[:-3]

    def update():
        # The EKF transform can arrive just after the scan: try the newest that resolves.
        for header, xyz, obstacles in reversed(pending):
            stamp = Time.from_msg(header.stamp)
            if stamp.nanoseconds <= last['stamp']:
                continue
            try:
                transform = transforms.lookup_transform('odom', header.frame_id, stamp).transform
            except TransformException:
                continue
            pending.clear()
            last['stamp'] = stamp.nanoseconds
            t = transform.translation
            start, grid = memory.update(obstacles, xyz, np.array([t.x, t.y, t.z]),
                                        rotation_matrix(transform.rotation), stamp.nanoseconds * 1e-9)
            out = Header(stamp=header.stamp, frame_id='odom')
            if not (np.array_equal(start, last['start']) and np.array_equal(grid, last['grid'])):
                message = OccupancyGrid(header=out)
                message.info.resolution = VOXEL
                message.info.width = message.info.height = memory.width
                message.info.origin.position.x, message.info.origin.position.y = map(float, start)
                message.info.origin.orientation.w = 1.0
                message.data = array('b', grid.tobytes())
                grid_pub.publish(message)
                last['start'], last['grid'] = start, grid
            heartbeat.publish(out)
            return

    node.create_timer(UPDATE_PERIOD, update)
    return feed
