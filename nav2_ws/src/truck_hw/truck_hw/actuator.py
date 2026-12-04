"""Command -> potentiometer positions. Pure Python (no ROS, no hardware), unit-tested.

Positions are DAC output as a fraction of its supply (0..1). Throttle "effort" is signed:
0 = stopped, +1 = full forward, -1 = full reverse, before mapping to positions.
"""
import math


def clamp(value, low, high):
    return max(low, min(high, value))


def steering_angle(v, w, wheelbase, max_angle):
    """Ackermann wheel angle (rad, + = left) for body speed v and yaw rate w. None when stopped."""
    if abs(v) < 1e-3:
        return None
    return clamp(math.atan(wheelbase * w / v), -max_angle, max_angle)


class Steering:
    def __init__(self, cfg):
        self.table = sorted((float(a), float(p)) for a, p in cfg['table'])
        positions = [p for _, p in self.table]
        self.low, self.high = (float(x) for x in cfg['limits'])
        self.max_rate = float(cfg['max_rate'])
        if len(self.table) < 2 or self.table[0][0] >= 0 or self.table[-1][0] <= 0:
            raise ValueError('steering.table needs angles on both sides of 0')
        rising = positions[-1] > positions[0]
        if any((b > a) != rising or a == b for a, b in zip(positions, positions[1:])):
            raise ValueError('steering.table positions must keep rising or keep falling')
        check_range('steering', positions, self.low, self.high)
        self.position = self.target(0.0)

    def target(self, angle_deg):
        t = self.table
        angle_deg = clamp(angle_deg, t[0][0], t[-1][0])
        for (a0, p0), (a1, p1) in zip(t, t[1:]):
            if angle_deg <= a1:
                return clamp(p0 + (p1 - p0) * (angle_deg - a0) / (a1 - a0), self.low, self.high)
        return clamp(t[-1][1], self.low, self.high)

    def step(self, angle, dt):
        """angle in rad, or None = hold the current position."""
        if angle is not None:
            change = self.max_rate * dt
            self.position += clamp(self.target(math.degrees(angle)) - self.position, -change, change)
        return self.position


def check_range(name, positions, low, high):
    if not 0.0 <= low < high <= 1.0:
        raise ValueError(f'{name}.limits must be 0 <= low < high <= 1')
    if any(not low <= p <= high for p in positions):
        raise ValueError(f'{name} positions {positions} are outside limits [{low}, {high}]')


class Throttle:
    """Effort -> position, including the neutral dwell / brake tap when changing direction."""

    def __init__(self, cfg):
        self.neutral = float(cfg['neutral'])
        self.forward = (float(cfg['forward_start']), float(cfg['forward_full']))
        self.reverse = (float(cfg['reverse_start']), float(cfg['reverse_full']))
        self.low, self.high = (float(x) for x in cfg['limits'])
        self.mode = cfg['reverse_mode']
        self.dwell, self.tap = float(cfg['neutral_dwell']), float(cfg['brake_tap'])
        if self.mode not in ('direct', 'brake_first'):
            raise ValueError('throttle.reverse_mode must be direct or brake_first')
        check_range('throttle', [self.neutral, *self.forward, *self.reverse], self.low, self.high)
        for sign in (1, -1):  # either wiring direction, but forward and reverse on opposite sides
            f, r = self.forward, self.reverse
            if all(sign * d > 0 for d in (f[0] - self.neutral, f[1] - f[0],
                                          self.neutral - r[0], r[0] - r[1])):
                break
        else:
            raise ValueError('throttle positions must run reverse_full, reverse_start, neutral, '
                             'forward_start, forward_full (rising or falling)')
        self.direction = 0      # last driven direction
        self.sequence = []      # [(seconds left, effort)] before the new direction is allowed

    def position(self, effort):
        if effort == 0.0 or not math.isfinite(effort):
            return self.neutral
        start, full = self.forward if effort > 0 else self.reverse
        return clamp(start + (full - start) * min(abs(effort), 1.0), self.low, self.high)

    def step(self, effort, dt):
        """Returns (position, driving): driving is False while neutral or changing direction."""
        wanted = (effort > 0) - (effort < 0)
        if wanted == 0:
            # A stop abandons a half-done change; the full sequence restarts on the next command.
            self.sequence = []
            return self.neutral, False
        if wanted != self.direction and self.direction != 0 and not self.sequence:
            self.sequence = [[self.dwell, 0.0]]
            if wanted < 0 and self.mode == 'brake_first':
                self.sequence += [[self.tap, -0.5], [self.dwell, 0.0]]
            self.pending = wanted
        if self.sequence:
            if wanted != self.pending:  # back to the old direction
                self.sequence = []
            else:
                step = self.sequence[0]
                step[0] -= dt
                value = step[1]
                if step[0] <= 1e-9:
                    self.sequence.pop(0)
                    if not self.sequence:
                        self.direction = wanted
                return self.position(value), False
        self.direction = wanted
        return self.position(effort), True


class SpeedControl:
    """Feedforward + PI on measured speed -> effort, with overspeed and stall latches."""

    def __init__(self, cfg):
        for key in ('feedforward', 'kp', 'ki', 'integral_limit', 'max_forward', 'max_reverse',
                    'rise_rate', 'overspeed', 'stall_time', 'stall_speed'):
            setattr(self, key, float(cfg[key]))
        # Optional: least effort while asked to move but not yet moving (static friction). The real
        # truck sat still for seconds on 16-18 % throttle with the integral building slowly.
        self.breakaway = float(cfg.get('breakaway_effort', 0.0))
        # Optional: while still standing, raise that floor by this much per second (up to the cap).
        # A fixed floor was too little in tight turns (wheels at lock) and the integral too slow:
        # Nav2 asked 0.1 m/s, the truck never moved and Nav2 aborted after 15 s (2026-12-04).
        self.breakaway_ramp = float(cfg.get('breakaway_ramp', 0.0))
        if not (0 < self.max_forward <= 1 and 0 < self.max_reverse <= 1):
            raise ValueError('speed_control.max_forward / max_reverse must be in (0, 1]')
        self.fault = ''
        self.reset()

    def reset(self):
        """Back to standstill. Does not clear a latched fault."""
        self.integral, self.effort, self.stalled, self.standing = 0.0, 0.0, 0.0, 0.0

    def clear_fault(self):
        self.fault = ''
        self.reset()

    def step(self, target, measured, dt, driving=True):
        """target, measured: signed m/s. driving: False freezes integral and stall timer."""
        if not self.fault and abs(measured) > self.overspeed:
            self.fault = 'overspeed'
        if self.fault or not math.isfinite(target) or abs(target) < 0.01:
            self.reset()
            return 0.0
        sign = 1.0 if target > 0 else -1.0
        if self.effort * sign < 0:
            self.reset()
        cap = self.max_forward if sign > 0 else self.max_reverse
        error = abs(target) - measured * sign
        raw = self.feedforward * abs(target) + self.kp * error + self.integral
        # Anti-windup: integrate only if driving, and not further into the cap. While standing the
        # breakaway floor does the starting: an integral built then overshot to 0.51 m/s for a
        # 0.40 target (overspeed latch, 2026-12-04). Above the target it drains 5x faster: at
        # ki 0.05 it took ~20 s to give back 0.1 of effort, so the cap was the only limit.
        standing = self.breakaway > 0 and abs(measured) < self.stall_speed
        if driving and not standing and not (raw >= cap and error > 0):
            rate = self.ki * (5.0 if error < 0 else 1.0)
            self.integral = clamp(self.integral + rate * error * dt, -self.integral_limit,
                                  self.integral_limit)
        wanted = clamp(raw, 0.0, cap)
        if self.breakaway > 0 and abs(measured) < self.stall_speed:
            if driving:
                self.standing += dt
            wanted = max(wanted, min(self.breakaway + self.breakaway_ramp * self.standing, cap))
        else:
            self.standing = 0.0
        magnitude = min(wanted, abs(self.effort) + self.rise_rate * dt)
        if driving:
            # Pushing as hard as it ever will: at the cap, or the integral cannot grow further.
            pushing = magnitude >= cap - 1e-6 or self.integral >= self.integral_limit - 1e-9
            stuck = pushing and abs(measured) < self.stall_speed
            self.stalled = self.stalled + dt if stuck else 0.0
            if self.stalled > self.stall_time:
                self.fault = 'stalled'
                self.reset()
                return 0.0
        self.effort = sign * magnitude
        return self.effort
