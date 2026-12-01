"""LiDAR driver cloud -> /lidar/points_raw in lidar_link (X forward, Y left, Z up), x y z float32.

Keeps the driver's stamp unless restamp is set. Nonfinite and all-zero (no return) points are dropped.
"""
import numpy as np


def axis_matrix(axes):
    """['z', '-y', 'x'] -> 3x3 matrix taking driver coordinates to Forward, Left, Up."""
    m = np.zeros((3, 3), dtype=np.float32)
    for row, name in enumerate(axes):
        sign = -1.0 if name.startswith('-') else 1.0
        m[row, 'xyz'.index(name.lstrip('-'))] = sign
    if len(axes) != 3 or not np.allclose(m @ m.T, np.eye(3)):
        raise ValueError(f'axes {axes} must use x, y and z once each')
    if np.linalg.det(m) < 0:
        raise ValueError(f'axes {axes} mirror the scene (left-handed); check a sign')
    return m


def convert(xyz, matrix):
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    keep = np.isfinite(xyz).all(axis=1) & (np.abs(xyz).sum(axis=1) > 0)
    return xyz[keep] @ matrix.T


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header

    rclpy.init()
    node = Node('lidar_adapter')
    p = lambda name, default: node.declare_parameter(name, default).value  # noqa: E731
    matrix, restamp = axis_matrix(p('axes', 'x,y,z').split(',')), p('restamp', False)
    frame = p('frame_id', 'lidar_link')
    pub = node.create_publisher(PointCloud2, p('output_topic', '/lidar/points_raw'),
                                qos_profile_sensor_data)

    def on_cloud(msg):
        raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=False)
        xyz = convert(np.column_stack([raw[k].reshape(-1) for k in 'xyz']), matrix)
        now = node.get_clock().now()
        age = now.nanoseconds * 1e-9 - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9
        if not restamp and not -0.05 <= age <= 0.6:
            node.get_logger().warn(f'LiDAR stamps are {age:.2f} s old by this clock; the gate will '
                                   'refuse them. Sync the LiDAR clock (PTP/NTP) or set restamp.',
                                   throttle_duration_sec=5.0)
        stamp = now.to_msg() if restamp else msg.header.stamp
        pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id=frame), xyz))

    node.create_subscription(PointCloud2, p('input_topic', '/seyond_lidar/pointcloud'), on_cloud,
                             qos_profile_sensor_data)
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
