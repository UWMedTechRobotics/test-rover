"""localization:=ground_truth: TF map -> odom -> base_link from the simulator's true pose.

/ground_truth/odom (Gazebo OdometryPublisher, frame map) becomes odom -> base_link, and map -> odom
is a static identity, so the TF chain matches the sensor-based mode. Simulation only.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class GroundTruthLocalization(Node):
    def __init__(self):
        super().__init__('ground_truth_localization')
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        identity = TransformStamped()
        identity.header.frame_id, identity.child_frame_id = 'map', 'odom'
        identity.transform.rotation.w = 1.0
        self.static.sendTransform(identity)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 50)
        self.get_logger().info('Ground-truth localization: map -> odom (identity) -> base_link')

    def on_odom(self, msg):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id, t.child_frame_id = 'odom', msg.child_frame_id
        p = msg.pose.pose
        t.transform.translation.x, t.transform.translation.y = p.position.x, p.position.y
        t.transform.translation.z = p.position.z
        t.transform.rotation = p.orientation
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = GroundTruthLocalization()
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
