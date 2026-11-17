"""Make Gazebo's ideal IMU/magnetometer look like a BNO055: /bno055/*_sim -> bno055 topics.

Adds gyro bias (per-run offset + slow drift), fused-orientation error (heading offset + slow
wander + white noise), a magnetometer hard-iron offset, and fills the covariances (Gazebo leaves
orientation and magnetometer covariance at zero). Error parameters are in truck.yaml (bno055).
Simulation only.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField

from .sensor_models import Bno055Errors, quat_from_rpy, quat_mul

PARAMS = ('gyro_bias_initial_stddev', 'gyro_bias_drift_stddev', 'gyro_bias_correlation_time',
          'heading_offset_deg', 'heading_drift_stddev_deg', 'heading_correlation_time',
          'orientation_noise_deg')


class Bno055Conditioner(Node):
    def __init__(self):
        super().__init__('bno055_conditioner')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        model = {name: float(p(name, 0.0)) for name in PARAMS}
        seed = int(p('seed', 0))
        self.errors = Bno055Errors(model, np.random.default_rng(seed or None))
        self.gyro_white = float(p('gyro_noise_stddev', 0.0025))
        self.accel_white = float(p('accel_noise_stddev', 0.015))
        self.mag_white = float(p('mag_noise_stddev', 4e-7))
        self.hard_iron = np.array(p('mag_hard_iron_offset', [0.0, 0.0, 0.0]), dtype=float)
        self.last_stamp = None
        self.imu_out = self.create_publisher(Imu, p('imu_out', '/bno055/imu'), qos_profile_sensor_data)
        self.mag_out = self.create_publisher(MagneticField, p('mag_out', '/bno055/mag'),
                                             qos_profile_sensor_data)
        self.create_subscription(Imu, p('imu_in', '/bno055/imu_sim'), self.on_imu, qos_profile_sensor_data)
        self.create_subscription(MagneticField, p('mag_in', '/bno055/mag_sim'), self.on_mag,
                                 qos_profile_sensor_data)
        b = self.errors.gyro_offset
        self.get_logger().info('BNO055 model: gyro offset this run (deg/s) '
                               f'{np.round(np.degrees(b), 3).tolist()}, heading offset '
                               f'{model["heading_offset_deg"]} deg')

    def on_imu(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_stamp is None else max(0.0, stamp - self.last_stamp)
        if self.last_stamp is not None and stamp < self.last_stamp:  # simulation reset
            dt = 0.0
        self.last_stamp = stamp
        bias, (er, ep, ey) = self.errors.step(dt)
        q = msg.orientation
        noisy = quat_mul(quat_from_rpy(0.0, 0.0, ey), quat_mul(
            np.array([q.x, q.y, q.z, q.w]), quat_from_rpy(er, ep, 0.0)))
        noisy /= np.linalg.norm(noisy)
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = map(float, noisy)
        msg.angular_velocity.x += float(bias[0])
        msg.angular_velocity.y += float(bias[1])
        msg.angular_velocity.z += float(bias[2])
        ov, hv = self.errors.orientation_variance(), self.errors.heading_variance()
        gv, av = self.errors.gyro_variance(self.gyro_white), self.accel_white ** 2
        msg.orientation_covariance = [ov, 0.0, 0.0, 0.0, ov, 0.0, 0.0, 0.0, hv]
        msg.angular_velocity_covariance = [gv, 0.0, 0.0, 0.0, gv, 0.0, 0.0, 0.0, gv]
        msg.linear_acceleration_covariance = [av, 0.0, 0.0, 0.0, av, 0.0, 0.0, 0.0, av]
        self.imu_out.publish(msg)

    def on_mag(self, msg):
        msg.magnetic_field.x += float(self.hard_iron[0])
        msg.magnetic_field.y += float(self.hard_iron[1])
        msg.magnetic_field.z += float(self.hard_iron[2])
        v = self.mag_white ** 2
        msg.magnetic_field_covariance = [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, v]
        self.mag_out.publish(msg)


def main():
    rclpy.init()
    node = Bno055Conditioner()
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
