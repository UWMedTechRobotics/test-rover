"""Scan-to-map LiDAR odometry with VGICP (small_gicp). Pure Python + small_gicp, no ROS.

Why not KISS-ICP: it matches point to point. LiDAR hits on a wall slide along the wall as the
truck moves, so nearest-point matching says "nothing moved" (measured: up to ~35 % of the travel
lost along walls). GICP matches each point against the local surface shape (covariance), so
sliding along a surface is not mistaken for standing still, while the surface still pins the
direction across it.

Degeneracy: facing one flat wall, motion along the wall is unobservable (the translation
Hessian has a near-zero eigenvalue; measured ratio weakest/strongest ~0.01 vs 0.5-0.96 normally).
Online, GICP then slid 2.4 m along a wall in about 1 s. In weak directions the result is replaced
by the motion prediction (previous step, decayed), and every step is capped at max_step metres,
since the truck cannot move faster than that.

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
                 min_range=0.1, degenerate_ratio=0.1, degenerate_decay=0.8, max_step=0.06):
        if small_gicp is None:
            raise RuntimeError(f'small_gicp is not importable ({IMPORT_ERROR})')
        self.downsampling = downsampling
        self.voxel = voxel
        self.max_correspondence = max_correspondence
        self.num_neighbors = num_neighbors
        self.num_threads = num_threads
        self.max_range, self.min_range = max_range, min_range
        self.lru = (lru_horizon, lru_clear_cycle)
        self.degenerate_ratio = degenerate_ratio  # weakest/strongest translation eigenvalue
        self.degenerate_decay = degenerate_decay  # predicted motion kept per degenerate scan
        self.max_step = max_step                  # m per scan (0.06 at 10 Hz = 0.6 m/s, 2x top speed)
        self.reset()

    def reset(self):
        self.map = small_gicp.GaussianVoxelMap(self.voxel)
        self.map.set_lru(horizon=self.lru[0], clear_cycle=self.lru[1])
        self.last_pose = np.eye(4)   # map_T_scan
        self.last_delta = np.eye(4)  # previous scan -> current scan (constant-velocity guess)
        self.last_result = None
        self.degenerate = False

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
        delta = np.linalg.inv(self.last_pose) @ result.T_target_source
        delta[:3, 3] = self.constrain_step(delta[:3, 3], self.last_delta[:3, 3], result.H,
                                           delta[:3, :3])
        pose = self.last_pose @ delta
        self.last_delta = delta
        self.last_pose = pose
        self.last_result = result
        self.map.insert(cloud, pose)
        return pose

    def constrain_step(self, step, predicted, hessian, rotation=np.eye(3)):
        """Translation of this scan's step (scan frame), made safe.

        hessian: small_gicp 6x6 (rotation first, then translation, in the scan frame). Horizontal
        directions whose eigenvalue is below degenerate_ratio x the strongest HORIZONTAL one are
        not measured by this scan: there the decayed prediction replaces GICP's value. The result
        is capped at max_step.
        rotation: this scan's rotation relative to the previous one (step is in the previous
        scan's frame, the Hessian in this scan's).

        Only horizontal directions are compared with each other. Comparing with the vertical one
        (as before 2026-12-01) flagged every real scan: on the real D1R, tabletops, shelves and
        floor points just above min_height make vertical ~20x stronger than forward, while
        forward was measured exactly (3 / 6 cm shifts read 0.030 / 0.060 m) and forward/sideways
        was 0.34. The truck then "stood still" while driving 1.8 m.
        """
        step = np.asarray(step, dtype=float).copy()
        values, vectors = np.linalg.eigh(np.asarray(hessian, dtype=float)[3:6, 3:6])
        vectors = np.asarray(rotation, dtype=float) @ vectors
        self.degenerate = False
        horizontal = [abs(v[2]) < 0.7 for v in vectors.T]
        strongest = max((val for val, h in zip(values, horizontal) if h), default=0.0)
        if strongest > 0:
            for value, v, h in zip(values, vectors.T, horizontal):
                if h and value < self.degenerate_ratio * strongest:
                    self.degenerate = True
                    step += (self.degenerate_decay * (predicted @ v) - step @ v) * v
        norm = np.linalg.norm(step)
        if norm > self.max_step:
            step *= self.max_step / norm
        return step
