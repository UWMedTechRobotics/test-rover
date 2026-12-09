"""Stand-in for people_tracker, to try tapping a person in truck_viz before the real one runs.

    ros2 run truck_hw fake_people

Publishes /people/tracks (the tracker's JSON) at 10 Hz in the map frame: person 1 stands at
(2.5, 1.0), person 2 walks back and forth across the truck's path at x = 3.5.
Never run it with the real DAC: the truck would plan to people who are not there.
"""
import json
import math


def tracks(t):
    walk = 1.5 * math.sin(t * 0.4)
    return [{'id': 1, 'x': 2.5, 'y': 1.0, 'vx': 0.0, 'vy': 0.0, 'conf': 0.93, 'r': 0.25},
            {'id': 2, 'x': 3.5, 'y': round(walk, 3), 'vx': 0.0,
             'vy': round(0.6 * math.cos(t * 0.4), 3), 'conf': 0.81, 'r': 0.25}]


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    rclpy.init()
    node = Node('fake_people')
    pub = node.create_publisher(String, '/people/tracks', 10)

    def tick():
        t = node.get_clock().now().nanoseconds * 1e-9
        pub.publish(String(data=json.dumps({'stamp': t, 'frame': 'map', 'people': tracks(t)})))

    node.create_timer(0.1, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
