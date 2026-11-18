"""LiDAR odometry: /lidar/points -> /lidar_odom (odom -> base_link, no TF) + /lidar_odom/tracking.

Each scan is registered against a local map built from earlier scans:
  backend gicp (default): VGICP from small_gicp (truck_sim/gicp_odometry.py). Matches points to
      the local surface shape, so LiDAR hits sliding along a wall are not read as "no motion".
      Offline on recorded room drives: 2-3 mm mean error vs 127-132 mm for KISS-ICP.
  backend kiss: KISS-ICP (point to point), kept for comparison.
Floor points (below min_height in base_link) are removed first: on a flat floor they are ~98 %
of the scan and only pin z, roll and pitch. Scans with fewer than min_points above the floor are
not registered: the last pose is held (so the EKF does not extrapolate), tracking=false is
published, and the motion guess is reset (the gate stops the truck while blind).
The EKF (robot_localization) fuses this with the BNO055 and owns the odom -> base_link TF.
Requires small_gicp (or kiss_icp for backend kiss) in nav2_ws/.deps/truck_python; see README_truck.md.
"""
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool

from .config_tools import rotation_from_rpy
from .sensor_models import above_floor, homogeneous, lidar_to_base_pose, quat_from_matrix, yaw_of_matrix


class KissBackend:
    """KISS-ICP behind the same interface as GicpOdometry (register, last_pose, last_delta)."""

    def __init__(self, max_range, min_range, voxel_size, max_points_per_voxel, initial_threshold,
                 min_motion_threshold):
        try:
            from kiss_icp.config import KISSConfig
            from kiss_icp.config.config import AdaptiveThresholdConfig, DataConfig, MappingConfig
            from kiss_icp.kiss_icp import KissICP
        except ImportError as error:
            raise RuntimeError(f'kiss_icp is not importable ({error}); see README_truck.md') from error
        self.icp = KissICP(config=KISSConfig(
            data=DataConfig(max_range=max_range, min_range=min_range, deskew=False),
            mapping=MappingConfig(voxel_size=voxel_size, max_points_per_voxel=max_points_per_voxel),
            adaptive_threshold=AdaptiveThresholdConfig(initial_threshold=initial_threshold,
                                                       min_motion_th=min_motion_threshold)))

    @property
    def last_pose(self):
        return self.icp.last_pose

    @property
    def last_delta(self):
        return self.icp.last_delta

    @last_delta.setter
    def last_delta(self, value):
        self.icp.last_delta = value

    def register(self, xyz):
        self.icp.register_frame(xyz, np.zeros(len(xyz)))
        return self.icp.last_pose


class LidarOdometry(Node):
    def __init__(self):
        super().__init__('lidar_odometry')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.backend_name = p('backend', 'gicp')
        self.max_range, self.min_range = float(p('max_range', 10.0)), float(p('min_range', 0.1))
        self.gicp_cfg = dict(downsampling=float(p('gicp.downsampling', 0.05)),
                             voxel=float(p('gicp.voxel', 0.1)),
                             max_correspondence=float(p('gicp.max_correspondence', 0.3)),
                             num_threads=int(p('gicp.num_threads', 2)),
                             degenerate_ratio=float(p('gicp.degenerate_ratio', 0.1)),
                             degenerate_decay=float(p('gicp.degenerate_decay', 0.8)),
                             max_step=float(p('gicp.max_step', 0.06)))
        self.kiss_cfg = dict(voxel_size=float(p('kiss.voxel_size', 0.05)),
                             max_points_per_voxel=int(p('kiss.max_points_per_voxel', 20)),
                             initial_threshold=float(p('kiss.initial_threshold', 0.5)),
                             min_motion_threshold=float(p('kiss.min_motion_threshold', 0.02)))
        self.base_T_lidar = homogeneous(rotation_from_rpy(*p('mount_rpy', [0.0, 0.0, 0.0])),
                                        np.array(p('mount_xyz', [0.16, 0.0, 0.1235]), dtype=float))
        self.min_height = float(p('min_height', 0.04))
        self.min_points = int(p('min_points', 20))
        self.pose_cov = [float(v) for v in p('pose_covariance_xy_yaw', [1e-4, 1e-4, 4e-4])]
        self.odom_frame, self.base_frame = p('odom_frame', 'odom'), p('base_frame', 'base_link')
        self.pub = self.create_publisher(Odometry, p('output_topic', '/lidar_odom'), 10)
        self.tracking_pub = self.create_publisher(Bool, p('tracking_topic', '/lidar_odom/tracking'), 10)
        self.create_subscription(PointCloud2, p('input_topic', '/lidar/points'), self.on_cloud,
                                 qos_profile_sensor_data)
        self.reset()
        self.get_logger().info(f'LiDAR odometry backend {self.backend_name}, floor removed below '
                               f'{self.min_height} m')

    def reset(self):
        if self.backend_name == 'gicp':
            from .gicp_odometry import GicpOdometry
            self.odom = GicpOdometry(max_range=self.max_range, min_range=self.min_range,
                                     **self.gicp_cfg)
        elif self.backend_name == 'kiss':
            self.odom = KissBackend(self.max_range, self.min_range, **self.kiss_cfg)
        else:
            raise RuntimeError(f'backend must be gicp or kiss, not {self.backend_name!r}')
        self.previous = None  # (stamp, odom_T_base)
        self.was_tracking = True

    def on_cloud(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.previous is not None and stamp <= self.previous[0]:
            if stamp < self.previous[0]:
                self.get_logger().warn('Cloud time went backwards; restarting LiDAR odometry')
                self.reset()
            return
        p = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.column_stack([p[k].reshape(-1) for k in ('x', 'y', 'z')]).astype(np.float64)
        xyz = above_floor(xyz, self.base_T_lidar, self.min_height)
        tracking = len(xyz) >= self.min_points
        if tracking:
            if not self.was_tracking:
                self.odom.last_delta = np.eye(4)  # the gate stopped the truck while blind
            self.odom.register(xyz)
            if getattr(self.odom, 'degenerate', False):
                self.get_logger().warn('LiDAR sees mostly one flat surface: motion along it is '
                                       'predicted, not measured', throttle_duration_sec=5.0)
        else:
            # Only floor in view: x/y is unobservable. Hold the last pose (so the EKF does not
            # extrapolate its velocity) and report tracking=false; the gate disarms if it lasts.
            self.get_logger().warn(f'Only {len(xyz)} points above the floor: not tracking, '
                                   'holding the last pose', throttle_duration_sec=5.0)
        self.was_tracking = tracking
        self.tracking_pub.publish(Bool(data=tracking))
        pose = lidar_to_base_pose(self.odom.last_pose, self.base_T_lidar)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id, out.child_frame_id = self.odom_frame, self.base_frame
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = map(
            float, pose[:3, 3])
        q = quat_from_matrix(pose[:3, :3])
        (out.pose.pose.orientation.x, out.pose.pose.orientation.y,
         out.pose.pose.orientation.z, out.pose.pose.orientation.w) = map(float, q)
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = self.pose_cov
        cov[14] = cov[21] = cov[28] = 1e-2
        out.pose.covariance = cov
        if self.previous is not None:
            dt = stamp - self.previous[0]
            delta = np.linalg.inv(self.previous[1]) @ pose  # motion in the previous body frame
            out.twist.twist.linear.x = float(delta[0, 3] / dt)
            out.twist.twist.linear.y = float(delta[1, 3] / dt)
            out.twist.twist.angular.z = float(yaw_of_matrix(delta) / dt)
            out.twist.covariance = [0.0] * 36
            out.twist.covariance[0] = out.twist.covariance[7] = 4e-3
            out.twist.covariance[35] = 1e-2
        self.previous = (stamp, pose)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = LidarOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
