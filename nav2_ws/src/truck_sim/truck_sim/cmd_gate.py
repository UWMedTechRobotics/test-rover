"""Arming gate between Nav2 and the simulated truck: /nav/cmd_vel -> /cmd_vel.

Adapted from the boat's thrust_adapter. Starts DISARMED. Arming (/nav/arm) needs fresh pose and
LiDAR, three good clouds and one second of stable inputs. A stale pose, LiDAR or LiDAR odometry
(/lidar_odom/tracking false: only floor in view) while armed latches DISARMED (explicit re-arm required). Command loss, or real LiDAR returns inside the
swept footprint over the stopping distance, command a stop without disarming.
Watchdogs run on wall time so they still fire if the simulation stalls.

While armed the gate publishes /cmd_vel at 20 Hz. After disarming it publishes zero for one
second (the Gazebo Ackermann plugin holds its last command) and then goes quiet, so manual
teleop works while disarmed.
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from .config_tools import rotation_from_rpy
from .core import Sample, band_points, imminent_obstacle, limit_command


class CmdGate(Node):
    def __init__(self):
        super().__init__('truck_cmd_gate')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.armed = bool(p('initially_armed', False))
        self.max_speed = float(p('max_speed', 0.3))
        self.max_reverse_speed = float(p('max_reverse_speed', 0.15))
        self.min_radius = float(p('min_turning_radius', 0.40))
        self.pose_timeout = float(p('pose_timeout', 0.5))
        self.lidar_timeout = float(p('lidar_timeout', 1.0))
        self.lidar_max_sim_age = float(p('lidar_max_sim_age', 0.6))
        self.command_timeout = float(p('command_timeout', 0.5))
        self.lidar_odom_timeout = float(p('lidar_odom_timeout', 1.0))
        self.band = (float(p('obstacle_min_height', 0.04)), float(p('obstacle_max_height', 0.6)))
        self.stop_cfg = dict(reserve=float(p('stop_reserve', 0.12)),
                             reaction_time=float(p('reaction_time', 0.3)),
                             deceleration=float(p('deceleration', 0.8)))
        self.footprint = tuple(p('footprint', [-0.04, 0.23, 0.09]))  # x_min, x_max, half_width
        self.mount_t = np.array(p('mount_xyz', [0.16, 0.0, 0.1235]), dtype=float)
        self.mount_r = rotation_from_rpy(*p('mount_rpy', [0.0, 0.0, 0.0]))

        self.pose, self.lidar, self.lidar_odom = Sample(), Sample(), Sample()
        self.velocity = (0.0, 0.0)
        self.command, self.command_wall = (0.0, 0.0), -math.inf
        self.points = np.empty((0, 3))
        self.good_clouds, self.stable_since = 0, None
        self.last_fault, self.last_fault_details = '', {}
        self.quiet_after = -math.inf  # wall time after which a disarmed gate stops publishing
        self.reason, self.note = 'disarmed', ''

        self.out = self.create_publisher(Twist, p('cmd_out', '/cmd_vel'), 10)
        self.status = self.create_publisher(String, '/nav/safety_status', 10)
        self.create_subscription(Twist, p('cmd_in', '/nav/cmd_vel'), self.on_command, 10)
        self.create_subscription(Odometry, p('odom_topic', '/odometry/filtered'), self.on_pose, 10)
        self.create_subscription(PointCloud2, p('lidar_topic', '/lidar/points'), self.on_cloud,
                                 qos_profile_sensor_data)
        # LiDAR odometry stops when only floor is in view; the EKF would then extrapolate.
        # tracking=false (only floor in view) for lidar_odom_timeout latches DISARMED.
        tracking_topic = p('lidar_tracking_topic', '/lidar_odom/tracking')
        self.watch_lidar_odom = bool(tracking_topic)
        if self.watch_lidar_odom:
            self.create_subscription(Bool, tracking_topic, self.on_lidar_tracking, 10)
        self.create_service(SetBool, '/nav/arm', self.on_arm)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'DISARMED. max_speed={self.max_speed} m/s, '
                               f'max_reverse_speed={self.max_reverse_speed} m/s, '
                               f'min_turning_radius={self.min_radius} m; call /nav/arm to drive')

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_command(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y,
                  msg.angular.z)
        if not all(math.isfinite(v) for v in values):
            self.command_wall = -math.inf
            return
        self.command, self.command_wall = (msg.linear.x, msg.angular.z), time.monotonic()

    def on_pose(self, msg):
        if msg.child_frame_id != 'base_link':
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t = msg.twist.twist
        # Signed: negative while reversing (an obstacle ahead must not stop backing away from it).
        speed = math.copysign(math.hypot(t.linear.x, t.linear.y), t.linear.x)
        yaw_rate = t.angular.z
        if (all(math.isfinite(v) for v in (speed, yaw_rate))
                and self.pose.update(time.monotonic(), stamp, self.sim_now())):
            self.velocity = speed, yaw_rate

    def on_lidar_tracking(self, msg):
        if msg.data:  # Bool has no stamp: freshness on wall time only.
            self.lidar_odom.wall = time.monotonic()

    def on_cloud(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        try:
            p = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=False)
            xyz = np.column_stack([p[k].reshape(-1) for k in ('x', 'y', 'z')]).astype(float)
        except (ValueError, KeyError, AssertionError):
            return
        if self.lidar.update(time.monotonic(), stamp, self.sim_now(), self.lidar_max_sim_age):
            self.points = band_points(xyz @ self.mount_r.T + self.mount_t, *self.band)
            self.good_clouds += 1

    def input_fault(self):
        now, sim = time.monotonic(), self.sim_now()
        if not self.pose.fresh(now, sim, self.pose_timeout):
            return 'stale_pose'
        if not self.lidar.fresh(now, sim, self.lidar_timeout, self.lidar_max_sim_age):
            return 'stale_lidar'
        if self.watch_lidar_odom and not 0 <= now - self.lidar_odom.wall <= self.lidar_odom_timeout:
            return 'lidar_odometry_lost'
        return ''

    def on_arm(self, req, response):
        fault = self.input_fault()
        if req.data and not fault and (self.good_clouds < 3 or self.stable_since is None
                                      or time.monotonic() - self.stable_since < 1.0):
            fault = 'waiting for three fresh clouds and one second of stable inputs'
        was_armed = self.armed
        self.armed = bool(req.data and not fault)
        if self.armed:
            self.last_fault, self.last_fault_details = '', {}
        elif was_armed or not req.data:
            self.stop()
        response.success = not req.data or self.armed
        response.message = fault if req.data and fault else ('armed' if self.armed else 'disarmed')
        self.get_logger().info(f'/nav/arm {req.data}: {response.message}')
        return response

    def stop(self):
        self.quiet_after = time.monotonic() + 1.0
        self.out.publish(Twist())

    def tick(self):
        now, sim = time.monotonic(), self.sim_now()
        fault = self.input_fault()
        if fault:
            self.good_clouds, self.stable_since = 0, None
        elif self.stable_since is None:
            self.stable_since = now
        if self.armed and fault:
            age = lambda v: round(v, 3) if math.isfinite(v) else None  # noqa: E731
            self.last_fault = fault
            self.last_fault_details = dict(sim_time=round(sim, 3),
                                           pose_wall_age=age(now - self.pose.wall),
                                           pose_sim_age=age(sim - self.pose.stamp),
                                           lidar_wall_age=age(now - self.lidar.wall),
                                           lidar_sim_age=age(sim - self.lidar.stamp))
            self.get_logger().warn('Disarmed: ' + fault + ' ' + json.dumps(self.last_fault_details))
            self.armed = False  # Sensor loss latches; fresh commands cannot re-arm.
            self.stop()

        reason = fault or ('disarmed' if not self.armed else '')
        if not reason and now - self.command_wall > self.command_timeout:
            reason = 'command_timeout'
        v, w, self.note = limit_command(*self.command, self.max_speed, self.min_radius,
                                        self.max_reverse_speed)
        # The D1R only looks forward: the LiDAR stop covers forward motion. Reversing relies on
        # Nav2's costmap (obstacles seen earlier) and the low reverse speed cap.
        if not reason and v >= 0.0 and imminent_obstacle(
                self.points, max(self.velocity[0], v), w, self.footprint, **self.stop_cfg):
            reason = 'obstacle_stop'
        if self.armed:
            out = Twist()
            if not reason:
                out.linear.x, out.angular.z = v, w
            self.out.publish(out)
        elif now < self.quiet_after:
            self.out.publish(Twist())
        self.reason = reason or 'running'
        self.status.publish(String(data=json.dumps(dict(
            armed=self.armed, reason=self.reason, note=self.note,
            command_v=round(self.command[0], 3), command_w=round(self.command[1], 3),
            out_v=round(v, 3) if not reason else 0.0, out_w=round(w, 3) if not reason else 0.0,
            speed=round(self.velocity[0], 3), yaw_rate=round(self.velocity[1], 3),
            last_fault=self.last_fault, last_fault_details=self.last_fault_details))))


def main():
    rclpy.init()
    node = CmdGate()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.out.publish(Twist())
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
