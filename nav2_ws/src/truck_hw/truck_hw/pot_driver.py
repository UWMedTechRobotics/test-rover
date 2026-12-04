"""/cmd_vel (after the arming gate) -> DAC voltages that replace the remote's two potentiometers.

Outputs neutral throttle unless ALL of these are fresh: the command, the measured speed
(/odometry/filtered) and an ARMED gate (/nav/safety_status). Overspeed and stall latch until the
gate is disarmed. Timers run on the steady clock. Neutral is written on Ctrl+C, SIGTERM, a dropped
SSH session (SIGHUP), SIGQUIT and when the launch process dies. A frozen Pi or kill -9 cannot do
that, which is what the external watchdog is for.

Publishes /truck_hw/status (JSON) and /truck_hw/positions ([steering, throttle], 0..1).
"""
import json
import math
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32MultiArray, String

from .actuator import SpeedControl, Steering, Throttle, steering_angle
from .dac import open_dac
from .exit_guard import ignore_signals, stop_on_signals


class Heartbeat:
    """GPIO square wave while the loop is healthy (python gpiod 2.x). No-op without a chip."""

    def __init__(self, chip, line):
        self.request = None
        if chip:
            import gpiod
            from gpiod.line import Direction, Value
            self.values, self.line, self.state = (Value.INACTIVE, Value.ACTIVE), int(line), 0
            self.request = gpiod.request_lines(chip, consumer='truck_hw', config={
                self.line: gpiod.LineSettings(direction=Direction.OUTPUT)})

    def beat(self):
        if self.request:
            self.state ^= 1
            self.request.set_value(self.line, self.values[self.state])


class PotDriver(Node):
    def __init__(self):
        super().__init__('truck_pot_driver')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        with open(p('config', '')) as stream:
            cfg = yaml.safe_load(stream)
        backend = p('backend', '')
        if backend:
            cfg['dac']['backend'] = backend
        self.wheelbase = float(p('wheelbase', 0.19))
        self.max_angle = math.radians(float(p('max_steering_deg', 30.0)))
        self.steering, self.throttle = Steering(cfg['steering']), Throttle(cfg['throttle'])
        self.speed = SpeedControl(cfg['speed_control'])
        self.safety = cfg['safety']
        self.command, self.command_wall = (0.0, 0.0), -math.inf
        self.measured, self.odom_wall = 0.0, -math.inf
        self.armed, self.gate_wall = False, -math.inf
        self.driving, self.last, self.dac_errors = False, time.monotonic(), 0
        self.dac = open_dac(cfg['dac'], bool(cfg.get('calibrated')))
        self.backend = str(cfg['dac']['backend'])
        self.last_reason = None
        self.speed_logged = 0.0
        self.heartbeat = Heartbeat(self.safety['heartbeat_chip'], self.safety['heartbeat_line'])
        self.write_neutral()
        self.status = self.create_publisher(String, '/truck_hw/status', 10)
        self.positions = self.create_publisher(Float32MultiArray, '/truck_hw/positions', 10)
        self.create_subscription(Twist, p('cmd_in', '/cmd_vel'), self.on_command, 10)
        self.create_subscription(Odometry, p('odom_topic', '/odometry/filtered'), self.on_odom, 10)
        self.create_subscription(String, '/nav/safety_status', self.on_gate, 10)
        self.create_timer(1.0 / float(self.safety['rate']), self.tick,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'DAC backend {cfg["dac"]["backend"]}, neutral until the gate is armed')

    def on_command(self, msg):
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.command, self.command_wall = (msg.linear.x, msg.angular.z), time.monotonic()
        else:
            self.command_wall = -math.inf

    def on_odom(self, msg):
        if math.isfinite(msg.twist.twist.linear.x):
            self.measured, self.odom_wall = msg.twist.twist.linear.x, time.monotonic()

    def on_gate(self, msg):
        try:
            self.armed, self.gate_wall = json.loads(msg.data)['armed'] is True, time.monotonic()
        except (ValueError, KeyError, TypeError):
            self.armed = False

    def blocked(self, now):
        if now - self.gate_wall > self.safety['gate_timeout']:
            return 'no gate status'
        if not self.armed:
            return 'gate disarmed'
        if now - self.command_wall > self.safety['command_timeout']:
            return 'no command'
        if now - self.odom_wall > self.safety['odom_timeout']:
            return 'no measured speed'
        return ''

    def write_neutral(self):
        self.dac.write({'steering': self.steering.position, 'throttle': self.throttle.neutral})

    def tick(self):
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.1), now
        reason = self.blocked(now)
        if not self.armed and now - self.gate_wall <= self.safety['gate_timeout']:
            self.speed.clear_fault()  # only an explicit disarm clears overspeed / stall
        v, w = (0.0, 0.0) if reason else self.command
        effort = self.speed.step(v, self.measured, dt, self.driving)
        reason = reason or self.speed.fault
        throttle, self.driving = self.throttle.step(effort, dt)
        steering = self.steering.step(steering_angle(v, w, self.wheelbase, self.max_angle), dt)
        try:
            self.dac.write({'steering': steering, 'throttle': throttle})
            self.dac_errors = 0
            self.heartbeat.beat()  # no beat when the DAC cannot be written
        except OSError as error:
            self.dac_errors += 1
            reason = 'DAC write failed'
            self.get_logger().error(f'DAC write failed ({self.dac_errors}): {error}',
                                    throttle_duration_sec=1.0)
        shown = reason or 'driving'
        if shown != self.last_reason:   # transitions only: a stall or overspeed lands in the journal
            # one call site per severity: rclpy raises "Logger severity cannot be changed between
            # calls" when one line logs at two levels (crashed the driver mid-goal, 2026-12-04)
            text = f'{shown} (target {v:.2f} m/s, measured {self.measured:.2f}, effort {effort:.3f})'
            if shown in ('stalled', 'overspeed'):
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
            self.last_reason = shown
        if not reason and now - self.speed_logged >= 1.0:   # driving: 1 line/s to tune speed from
            self.speed_logged = now
            self.get_logger().info(f'speed: target {v:.2f}, measured {self.measured:.2f}, '
                                   f'effort {effort:.3f}, integral {self.speed.integral:.3f}')
        self.positions.publish(Float32MultiArray(data=[steering, throttle]))
        self.status.publish(String(data=json.dumps(dict(
            reason=reason or 'driving', target=round(v, 3), measured=round(self.measured, 3),
            effort=round(effort, 3), steering=round(steering, 4), throttle=round(throttle, 4),
            integral=round(self.speed.integral, 3), dac_errors=self.dac_errors,
            backend=self.backend))))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_on_signals()
    node = PotDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        ignore_signals()
        for _ in range(3):
            try:
                node.write_neutral()
                break
            except OSError:
                time.sleep(0.02)
        node.dac.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
