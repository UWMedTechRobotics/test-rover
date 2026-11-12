"""Remove the truck's own body from the roof LiDAR: /lidar/points_raw -> /lidar/points.

Points are tested against a crop box in base_link (via the configured, static LiDAR mount) and
republished unchanged in lidar_link with all original fields. No-return (nonfinite) points are
dropped, so the output is an unorganised, dense cloud with best-effort (sensor data) QoS.
"""
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from .config_tools import keep_mask, rotation_from_rpy


class CloudFilter(Node):
    def __init__(self):
        super().__init__('lidar_self_filter')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.enabled = p('enabled', True)
        self.translation = np.array(p('mount_xyz', [0.16, 0.0, 0.1235]), dtype=float)
        self.rotation = rotation_from_rpy(*p('mount_rpy', [0.0, 0.0, 0.0]))
        self.box_min = np.array(p('box_min', [-0.04, -0.09, -0.01]), dtype=float)
        self.box_max = np.array(p('box_max', [0.23, 0.09, 0.15]), dtype=float)
        self.frame_id = p('frame_id', 'lidar_link')
        self.publisher = self.create_publisher(PointCloud2, p('output_topic', '/lidar/points'),
                                               qos_profile_sensor_data)
        self.create_subscription(PointCloud2, p('input_topic', '/lidar/points_raw'),
                                 self.on_cloud, qos_profile_sensor_data)
        self.stats = np.zeros(3, dtype=np.int64)  # raw, returns (finite), self-hits removed
        self.clouds = 0
        self.last_log = time.monotonic()
        self.get_logger().info(
            f'Self-filter box in base_link: min={np.round(self.box_min, 3).tolist()} '
            f'max={np.round(self.box_max, 3).tolist()} enabled={self.enabled}')

    def on_cloud(self, msg):
        if msg.header.frame_id != self.frame_id:
            self.get_logger().warn(f'Expected frame {self.frame_id}, got {msg.header.frame_id}',
                                   throttle_duration_sec=5.0)
        n = msg.width * msg.height
        xyz = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=False)
        xyz = np.column_stack([xyz[k].reshape(-1) for k in ('x', 'y', 'z')])
        finite = np.isfinite(xyz).all(axis=1)
        if self.enabled:
            keep = keep_mask(xyz, self.translation, self.rotation, self.box_min, self.box_max)
        else:
            keep = finite
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.row_step)
        rows = rows[:, :msg.width * msg.point_step].reshape(n, msg.point_step)
        kept = rows[keep]

        out = PointCloud2()
        out.header = msg.header
        out.height, out.width = 1, int(kept.shape[0])
        out.fields, out.is_bigendian = msg.fields, msg.is_bigendian
        out.point_step = msg.point_step
        out.row_step = msg.point_step * out.width
        out.is_dense = True
        out.data = kept.tobytes()
        self.publisher.publish(out)

        self.clouds += 1
        self.stats += (n, int(finite.sum()), int(finite.sum() - keep.sum()))
        now = time.monotonic()
        if now - self.last_log >= 5.0:
            raw, returns, removed = (self.stats / max(self.clouds, 1)).round().astype(int)
            self.get_logger().info(f'{self.clouds} clouds; per cloud: {raw} rays, {returns} returns, '
                                   f'{removed} self-hits removed, {returns - removed} published')
            self.stats[:] = 0
            self.clouds = 0
            self.last_log = now


def main():
    rclpy.init()
    node = CloudFilter()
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
