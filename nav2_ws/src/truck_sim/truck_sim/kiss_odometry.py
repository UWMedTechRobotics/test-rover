"""LiDAR odometry with KISS-ICP: /lidar/points -> /lidar_odom (odom -> base_link, no TF).

KISS-ICP registers each full 3D cloud (floor included, which pins height, roll and pitch) against
a local voxel map. It needs no particular field of view, so it suits the forward-only D1R. The
EKF (robot_localization) fuses this with the BNO055 and owns the odom -> base_link TF.
Requires the kiss_icp Python package (see README_truck.md). Simulation only.
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from .config_tools import rotation_from_rpy
from .sensor_models import homogeneous, lidar_to_base_pose, quat_from_matrix, yaw_of_matrix

try:
    from kiss_icp.config import KISSConfig
    from kiss_icp.config.config import AdaptiveThresholdConfig, DataConfig, MappingConfig
    from kiss_icp.kiss_icp import KissICP
except ImportError as error:  # pragma: no cover - reported at runtime
    KissICP = None
    IMPORT_ERROR = error


class KissOdometry(Node):
    def __init__(self):
        super().__init__('kiss_odometry')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        if KissICP is None:
            raise RuntimeError(f'kiss_icp is not importable ({IMPORT_ERROR}); '
                               'see "Install KISS-ICP" in README_truck.md')
        self.config = KISSConfig(
            data=DataConfig(max_range=float(p('max_range', 30.0)),
                            min_range=float(p('min_range', 0.1)), deskew=False),
            mapping=MappingConfig(voxel_size=float(p('voxel_size', 0.05)),
                                  max_points_per_voxel=int(p('max_points_per_voxel', 20))),
            adaptive_threshold=AdaptiveThresholdConfig(
                initial_threshold=float(p('initial_threshold', 0.5)),
                min_motion_th=float(p('min_motion_threshold', 0.02))))
        self.base_T_lidar = homogeneous(rotation_from_rpy(*p('mount_rpy', [0.0, 0.0, 0.0])),
                                        np.array(p('mount_xyz', [0.16, 0.0, 0.1235]), dtype=float))
        self.pose_cov = [float(v) for v in p('pose_covariance_xy_yaw', [1e-4, 1e-4, 4e-4])]
        self.odom_frame, self.base_frame = p('odom_frame', 'odom'), p('base_frame', 'base_link')
        self.pub = self.create_publisher(Odometry, p('output_topic', '/lidar_odom'), 10)
        self.create_subscription(PointCloud2, p('input_topic', '/lidar/points'), self.on_cloud,
                                 qos_profile_sensor_data)
        self.reset()
        self.get_logger().info(f'KISS-ICP LiDAR odometry, voxel {self.config.mapping.voxel_size} m')

    def reset(self):
        self.icp = KissICP(config=self.config)
        self.previous = None  # (stamp, odom_T_base)

    def on_cloud(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.previous is not None and stamp <= self.previous[0]:
            if stamp < self.previous[0]:
                self.get_logger().warn('Cloud time went backwards; restarting KISS-ICP')
                self.reset()
            return
        p = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.column_stack([p[k].reshape(-1) for k in ('x', 'y', 'z')]).astype(np.float64)
        if len(xyz) < 50:
            self.get_logger().warn(f'Only {len(xyz)} points; skipping cloud', throttle_duration_sec=5.0)
            return
        self.icp.register_frame(xyz, np.zeros(len(xyz)))
        pose = lidar_to_base_pose(self.icp.last_pose, self.base_T_lidar)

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
    node = KissOdometry()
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
