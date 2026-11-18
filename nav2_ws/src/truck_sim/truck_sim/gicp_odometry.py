"""Scan-to-map LiDAR odometry with VGICP (small_gicp). Pure Python + small_gicp, no ROS.

Why not KISS-ICP: it matches point to point. LiDAR hits on a wall slide along the wall as the
truck moves, so nearest-point matching says "nothing moved" (measured: up to ~35 % of the travel
lost along walls). GICP matches each point against the local surface shape (covariance), so
sliding along a surface is not mistaken for standing still, while the surface still pins the
direction across it.

Usage: odom = GicpOdometry(); pose = odom.register(points_xyz)  -> 4x4 pose of the scan frame
relative to the first scan (same convention as KISS-ICP's last_pose).
"""
import numpy as np

try:
    import small_gicp
except ImportError as error:  # pragma: no cover - reported by the node
    small_gicp = None
    IMPORT_ERROR = error


class GicpOdometry:
    def __init__(self, downsampling=0.05, voxel=0.1, max_correspondence=0.3, num_neighbors=10,
                 lru_horizon=100, lru_clear_cycle=10, num_threads=2, max_range=10.0,
                 min_range=0.1):
        if small_gicp is None:
            raise RuntimeError(f'small_gicp is not importable ({IMPORT_ERROR})')
        self.downsampling = downsampling
        self.voxel = voxel
        self.max_correspondence = max_correspondence
        self.num_neighbors = num_neighbors
        self.num_threads = num_threads
        self.max_range, self.min_range = max_range, min_range
        self.lru = (lru_horizon, lru_clear_cycle)
        self.reset()

    def reset(self):
        self.map = small_gicp.GaussianVoxelMap(self.voxel)
        self.map.set_lru(horizon=self.lru[0], clear_cycle=self.lru[1])
        self.last_pose = np.eye(4)   # map_T_scan
        self.last_delta = np.eye(4)  # previous scan -> current scan (constant-velocity guess)
        self.last_result = None

    def register(self, xyz):
        """Register one scan (N x 3, scan frame). Returns map_T_scan (4x4)."""
        xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
        r = np.linalg.norm(xyz, axis=1)
        xyz = xyz[(r > self.min_range) & (r < self.max_range)]
        cloud, _ = small_gicp.preprocess_points(xyz, self.downsampling,
                                                num_neighbors=self.num_neighbors,
                                                num_threads=self.num_threads)
        if self.map.size() == 0:
            self.map.insert(cloud, self.last_pose)
            return self.last_pose
        guess = self.last_pose @ self.last_delta
        result = small_gicp.align(self.map, cloud, guess,
                                  max_correspondence_distance=self.max_correspondence,
                                  num_threads=self.num_threads)
        pose = result.T_target_source
        self.last_delta = np.linalg.inv(self.last_pose) @ pose
        self.last_pose = pose
        self.last_result = result
        self.map.insert(cloud, pose)
        return pose
