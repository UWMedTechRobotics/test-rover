"""BNO055 over I2C (smbus2) -> sensor_msgs/Imu, for ROS 2 Humble on the Orange Pi.

Replaces the Jazzy apt driver (ros-jazzy-bno055), which assumes a flat-mounted board.
The truck's board stands on its edge, so the chip's axis remap is written at start-up
(AXIS_MAP_CONFIG / AXIS_MAP_SIGN) to give X right, Y forward, Z up.

Publishes in the IMU frame with REP 103 conventions (what the EKF expects):
  orientation       yaw only (two_d_mode EKF), CCW positive = -BNO055 heading
  angular_velocity  rad/s, z = yaw rate CCW positive
  linear_acceleration  m/s^2 including gravity
The EKF (ekf.yaml) uses yaw (relative) and yaw rate only.
"""
import json
import math
import struct
import time

CHIP_ID, ACC, GYRO, EULER = 0x00, 0x08, 0x14, 0x1A
CALIB_STAT, OPR_MODE, SYS_TRIGGER = 0x35, 0x3D, 0x3F
AXIS_MAP_CONFIG, AXIS_MAP_SIGN = 0x41, 0x42
MODE_CONFIG = 0x00


def yaw_quaternion(yaw):
    """(x, y, z, w) for a rotation of `yaw` radians about +Z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def heading_to_yaw(heading_deg):
    """BNO055 heading (degrees, clockwise from start, 0..360) -> REP 103 yaw (rad, CCW, -pi..pi)."""
    yaw = -math.radians(heading_deg)
    return math.atan2(math.sin(yaw), math.cos(yaw))


class Bno055:
    def __init__(self, bus, addr, mode, remap_config, remap_sign):
        from smbus2 import SMBus
        self.bus, self.addr = SMBus(bus), addr
        chip = self._read(CHIP_ID, 1)[0]
        if chip != 0xA0:
            raise RuntimeError(f'BNO055 not found on i2c-{bus} 0x{addr:02x} (chip id 0x{chip:02x})')
        self.bus.write_byte_data(addr, OPR_MODE, MODE_CONFIG)
        time.sleep(0.03)
        self.bus.write_byte_data(addr, SYS_TRIGGER, 0x00)
        time.sleep(0.01)
        self.bus.write_byte_data(addr, AXIS_MAP_CONFIG, remap_config)
        self.bus.write_byte_data(addr, AXIS_MAP_SIGN, remap_sign)
        time.sleep(0.01)
        self.bus.write_byte_data(addr, OPR_MODE, mode)
        time.sleep(0.03)

    def _read(self, reg, n):
        for attempt in range(3):   # the BNO055 sometimes NAKs while stretching the clock
            try:
                return self.bus.read_i2c_block_data(self.addr, reg, n)
            except OSError:
                if attempt == 2:
                    raise
                time.sleep(0.002)

    def _vec(self, reg, scale):
        return tuple(v / scale for v in struct.unpack('<hhh', bytes(self._read(reg, 6))))

    def read(self):
        heading, _roll, _pitch = self._vec(EULER, 16.0)
        gyro = self._vec(GYRO, 16.0)          # deg/s
        acc = self._vec(ACC, 100.0)           # m/s^2
        return heading, gyro, acc

    def calibration(self):
        c = self._read(CALIB_STAT, 1)[0]
        return (c >> 6) & 3, (c >> 4) & 3, (c >> 2) & 3, c & 3


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    rclpy.init()
    node = Node('bno055')
    p = lambda name, default: node.declare_parameter(name, default).value  # noqa: E731
    frame, rate = p('frame_id', 'bno055'), float(p('rate', 50.0))
    bus = int(p('i2c_bus', 5))
    p_mode = int(p('operation_mode', 0x08))
    imu = Bno055(bus, int(p('i2c_addr', 0x29)), p_mode,
                 int(p('axis_map_config', 0x06)), int(p('axis_map_sign', 0x04)))
    pub = node.create_publisher(Imu, p('topic', '/bno055/imu'), qos_profile_sensor_data)
    yaw_var = math.radians(float(p('yaw_stddev_deg', 1.0))) ** 2
    rate_var = math.radians(float(p('gyro_stddev_dps', 0.3))) ** 2
    acc_var = float(p('accel_stddev', 0.1)) ** 2
    errors = {'n': 0}

    def tick():
        try:
            heading, gyro, acc = imu.read()
        except OSError as exc:
            errors['n'] += 1
            node.get_logger().warn(f'BNO055 read failed ({exc}); {errors["n"]} so far',
                                   throttle_duration_sec=2.0)
            return   # no message: the EKF and the gate see a stale IMU and stop
        msg = Imu()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = frame
        q = yaw_quaternion(heading_to_yaw(heading))
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = q
        msg.orientation_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, yaw_var]
        g = [math.radians(v) for v in gyro]
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = g
        msg.angular_velocity_covariance = [rate_var, 0.0, 0.0, 0.0, rate_var, 0.0, 0.0, 0.0, rate_var]
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = acc
        msg.linear_acceleration_covariance = [acc_var, 0.0, 0.0, 0.0, acc_var, 0.0, 0.0, 0.0, acc_var]
        pub.publish(msg)

    status = node.create_publisher(String, p('status_topic', '/bno055/status'), 10)

    def report():
        """Once a second, for the browser view: calibration (0-3 each) and read errors so far."""
        try:
            sys_, gyro, accel, mag = imu.calibration()
        except OSError:
            return
        status.publish(String(data=json.dumps(dict(
            calibration=dict(system=sys_, gyro=gyro, accel=accel, mag=mag),
            mode=int(p_mode), read_errors=errors['n']))))

    node.create_timer(1.0 / rate, tick)
    node.create_timer(1.0, report)
    node.get_logger().info(f'BNO055 on i2c-{bus} publishing at {rate:.0f} Hz')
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
