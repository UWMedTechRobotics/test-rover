"""SIMULATION ONLY: stands in for the remote, radio, ESC and servo. /truck_hw/positions -> /cmd_vel.

Lets the pot driver (mock DAC) drive the Gazebo truck, with the things that make the real one hard:
the true speed per throttle is unknown to the driver (gain), the motor starts late (start_error),
responds slowly (lag) and the radio adds delay. Uses the same table as truck_hw.yaml for steering.
"""
import math
from collections import deque


class RemoteModel:
    def __init__(self, cfg, wheelbase=0.19, gain=5.5, start_error=0.02, lag=0.3, delay=0.05):
        """gain: m/s at full throttle (the D12 does ~20 km/h). start_error: extra dead zone (position)."""
        self.t = cfg['throttle']
        self.table = sorted((float(p), float(a)) for a, p in cfg['steering']['table'])
        self.wheelbase, self.gain, self.start_error, self.lag = wheelbase, gain, start_error, lag
        self.delay, self.queue, self.speed, self.clock = delay, deque(), 0.0, 0.0

    def target_speed(self, position):
        for start, full, sign in ((self.t['forward_start'], self.t['forward_full'], 1.0),
                                  (self.t['reverse_start'], self.t['reverse_full'], -1.0)):
            d = math.copysign(1.0, full - start)
            begin = start + d * self.start_error
            if (position - begin) * d > 0:
                return sign * self.gain * min((position - begin) / (full - begin), 1.0)
        return 0.0

    def angle(self, position):
        t = self.table
        position = min(max(position, t[0][0]), t[-1][0])
        for (p0, a0), (p1, a1) in zip(t, t[1:]):
            if position <= p1:
                return math.radians(a0 + (a1 - a0) * (position - p0) / (p1 - p0))
        return math.radians(t[-1][1])

    def step(self, steering, throttle, dt):
        """Returns (v, w)."""
        self.clock += dt
        self.queue.append((self.clock + self.delay, steering, throttle))
        while len(self.queue) > 1 and self.queue[1][0] <= self.clock:
            self.queue.popleft()
        _, steering, throttle = self.queue[0]
        if self.queue[0][0] > self.clock:
            return self.speed, 0.0
        self.speed += (self.target_speed(throttle) - self.speed) * min(dt / self.lag, 1.0)
        return self.speed, self.speed * math.tan(self.angle(steering)) / self.wheelbase


def main():
    import rclpy
    import yaml
    from geometry_msgs.msg import Twist
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import Float32MultiArray

    rclpy.init()
    node = Node('truck_remote_sim')
    p = lambda name, default: node.declare_parameter(name, default).value  # noqa: E731
    with open(p('config', '')) as stream:
        cfg = yaml.safe_load(stream)
    model = RemoteModel(cfg, **{k: float(p(k, v)) for k, v in dict(
        gain=5.5, start_error=0.02, lag=0.3, delay=0.05).items()})
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    last = [None]

    def on_positions(msg):
        now = node.get_clock().now().nanoseconds * 1e-9
        dt, last[0] = (0.02 if last[0] is None else min(max(now - last[0], 0.0), 0.1)), now
        out = Twist()
        out.linear.x, out.angular.z = model.step(msg.data[0], msg.data[1], dt)
        pub.publish(out)

    node.create_subscription(Float32MultiArray, '/truck_hw/positions', on_positions, 10)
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
