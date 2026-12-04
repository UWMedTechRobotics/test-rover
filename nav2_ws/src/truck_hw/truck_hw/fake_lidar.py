"""Stand-in LiDAR for the browser view when the real one is unplugged: sensors.launch.py ONLY.

Publishes a synthetic scene (floor, two boxes, a back wall, a few lone points, hits on the truck
body) on /lidar/points_raw in lidar_link at 10 Hz, so the filters and the view have something to
show. It goes quiet the moment the real driver's cloud (real_topic) arrives, and resumes when
that has been silent for `yield_s`. /lidar/source says which one is live ({"source": "simulated"}
or "real"), and the view shows a SIMULATED LIDAR banner while it is the fake one.

Interlock: if the pot driver reports a real DAC backend (/truck_hw/status), this node stops for
good: a truck driven by the real DAC never plans around boxes that are not there. A dry run (mock
DAC) keeps the scene, so the whole page can be tried without the hardware.
"""
import json
import time

import numpy as np


def scene(rng, box_min, box_max):
    """Synthetic base_link points: floor, two boxes, a wall at 5 m, lone points, truck body."""
    n = 9000
    floor = np.c_[rng.uniform(0.3, 6, n), rng.uniform(-2.5, 2.5, n), rng.normal(0, 0.006, n)]
    parts = [floor]
    for x0, y0, w, h in ((1.6, 0.3, 0.3, 0.25), (2.8, -0.9, 0.5, 0.45)):
        k = 700
        parts.append(np.c_[x0 + rng.normal(0, .005, k), y0 + rng.uniform(-w / 2, w / 2, k),
                           rng.uniform(0, h, k)])
    parts.append(np.c_[np.full(1500, 5.0), rng.uniform(-2.5, 2.5, 1500), rng.uniform(0, 1.5, 1500)])
    parts.append(np.c_[rng.uniform(0.8, 4, 12), rng.uniform(-1.5, 1.5, 12), rng.uniform(0.1, 0.4, 12)])
    parts.append(box_min + (box_max - box_min) * rng.uniform(0.1, 0.9, (300, 3)))
    return np.vstack(parts)


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header, String
    from truck_sim.config_tools import rotation_from_rpy

    rclpy.init()
    node = Node('fake_lidar')
    p = lambda name, default: node.declare_parameter(name, default).value  # noqa: E731
    R = rotation_from_rpy(*p('mount_rpy', [0.0, 0.07, 0.0]))
    t = np.array(p('mount_xyz', [0.19, 0.0, 0.192]), dtype=float)
    box_min = np.array(p('box_min', [-0.12, -0.1, -0.01]), dtype=float)
    box_max = np.array(p('box_max', [0.36, 0.1, 0.25]), dtype=float)
    yield_s = float(p('yield_s', 2.0))
    frame = p('frame_id', 'lidar_link')
    pub = node.create_publisher(PointCloud2, p('output_topic', '/lidar/points_raw'), qos_profile_sensor_data)
    source = node.create_publisher(String, '/lidar/source', 10)
    rng = np.random.default_rng()
    real = {'last': -1e9, 'locked': False}

    def on_driver(msg):
        try:
            backend = json.loads(msg.data).get('backend')
        except ValueError:
            return
        if backend and backend != 'mock' and not real['locked']:
            real['locked'] = True
            node.get_logger().error(f'Real DAC backend ({backend}) is running: synthetic scene off for good')

    def on_real(_msg):
        if time.monotonic() - real['last'] > yield_s:
            node.get_logger().info('Real LiDAR is publishing: synthetic scene stopped')
        real['last'] = time.monotonic()

    def live():
        return 'real' if time.monotonic() - real['last'] <= yield_s else 'simulated'

    def tick():
        if live() == 'real' or real['locked']:
            return
        lid = (scene(rng, box_min, box_max) - t) @ R          # base_link -> lidar_link
        header = Header(stamp=node.get_clock().now().to_msg(), frame_id=frame)
        pub.publish(point_cloud2.create_cloud_xyz32(header, lid.astype(np.float32)))

    node.create_subscription(PointCloud2, p('real_topic', '/seyond/points'), on_real, qos_profile_sensor_data)
    node.create_timer(0.1, tick)
    node.create_subscription(String, '/truck_hw/status', on_driver, 10)
    node.create_timer(1.0, lambda: None if real['locked'] else
                      source.publish(String(data=json.dumps({'source': live()}))))
    node.get_logger().warn('SIMULATED LiDAR scene on /lidar/points_raw until the real LiDAR publishes')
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
