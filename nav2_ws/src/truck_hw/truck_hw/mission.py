"""Mission control behind the browser page: one goal at a time, always back to a known state.

    idle -> planning -> preview -> arming -> driving -> result -> idle
                 \\-> idle (no path)      \\-> result (stopped / aborted / lost contact / ...)

Rules (the page only asks; everything is decided here, in the ROS thread):
  * Setting goals and Go only from a driving network (the rover's hotspot): someone who can see it.
  * The device that pressed Go holds the drive. It must beat every ~150 ms; after `deadman_s`
    without one (tab closed, Wi-Fi gone, laptop asleep) the goal is cancelled and the gate disarmed.
  * Stop works for everyone, from anywhere, in any state, and always disarms.
  * Every goal ends with the gate disarmed (as go_to.py), whatever ended it.
  * Simulated LiDAR: only a dry run (mock DAC) may arm.
  * One origin per drive session: map (0, 0), where the drive stack started. Goals are map points,
    so they chain; "return to start" drives there. set_home moves it.
  * A tapped person is a goal `standoff` m short of where the tracker has them now (not where the
    page drew them), on the line from the truck, facing them. Only the preview reads the track:
    Go drives to that fixed point, never after a moving person.

ROS is reached through `ros` (see RosLink in truck_viz): clear_costmaps(), compute_path(goal, cb),
arm(value, cb), send_goal(goal, on_feedback, on_result, on_accept), cancel(handle). Tests use a fake.
"""
import ipaddress
import math
import threading
import time
from collections import deque

# Driver latches (pot_driver / actuator.SpeedControl) that hold neutral until a disarm: the gate
# stays armed and Nav2 would wait 15 s for progress, so the goal ends at once, saying why.
DRIVER_FAULTS = {
    'stalled': 'The driver stalled: full allowed throttle and the truck did not move',
    'overspeed': 'The driver cut the throttle: measured speed above the overspeed limit',
    'DAC write failed': 'The DAC could not be written',
}

OUTCOME_TEXT = {
    'arrived': 'Arrived', 'aborted': 'Nav2 gave up', 'stopped': 'Stopped', 'timeout': 'Time limit',
    'rejected': 'Goal rejected', 'canceled': 'Canceled', 'arm_failed': 'Could not arm',
}


def on_network(ip, networks):
    try:
        addr = ipaddress.ip_address(ip)
    except ValueError:
        return False
    return any(addr in ipaddress.ip_network(n, strict=False) for n in networks)


LETHAL, INSCRIBED = 100, 99   # nav2 OccupancyGrid: on an obstacle / the footprint would touch one


def explain_no_path(cost_at, goal, pose, turning_radius, step=0.05):
    """Why the planner found no path, in words, from the global costmap.

    cost_at(x, y): the cell's cost (0-100) in the map frame, or None outside the costmap.
    Checks the likely causes in order; the last message is the honest catch-all.
    """
    gx, gy, x, y = goal['x'], goal['y'], pose['x'], pose['y']
    here, there = cost_at(x, y), cost_at(gx, gy)
    if there is None:
        return "That point is outside the area the rover has mapped around itself"
    if there >= LETHAL:
        return 'That point is on an obstacle'
    if there >= INSCRIBED:
        return "That point is too close to an obstacle: the truck wouldn't fit there"
    if here is not None and here >= INSCRIBED:
        return ('The rover thinks it is touching an obstacle, so it cannot start a path. '
                'Move what is near it, or wait a second for the LiDAR to clear it')
    # inside a full-lock turning circle: forward-only, the truck must loop out and back round
    c, s, R = math.cos(pose['yaw']), math.sin(pose['yaw']), float(turning_radius)
    ahead, left = (gx - x) * c + (gy - y) * s, -(gx - x) * s + (gy - y) * c
    if R > 0 and min(math.hypot(ahead, left - R), math.hypot(ahead, left + R)) < R:
        return (f'Too tight a turn: the truck turns no tighter than {R:.2f} m, so it would have to '
                'loop around to reach that point, and there is no room. Pick a point further out')
    d = math.hypot(gx - x, gy - y)
    n = max(1, int(d / step))
    if any((cost_at(x + (gx - x) * i / n, y + (gy - y) * i / n) or 0) >= INSCRIBED for i in range(1, n)):
        return ('Obstacles are in the way, and the truck cannot turn tightly enough '
                f'({R:.2f} m) to get round them. Try a point with more room')
    return (f'No route the truck can turn through ({R:.2f} m turns). '
            'Try a point with more room around it')


class Mission:
    def __init__(self, ros, drive_networks=('10.42.0.0/24',), deadman_s=1.0, look_s=1.5,
                 time_limit_s=120.0, trail_step=0.05, plan_range=0.0, explain=None,
                 person=lambda pid: None, standoff=1.05):
        """plan_range: half-size (m) of the square around the truck the planner can reach (rolling
        global costmap, map-frame axes); 0 = no check. explain(goal, pose): why a plan failed, in
        words, or None for the generic message. person(id): that person's live track {'x', 'y'}
        in the map frame, or None. standoff: base_link goal distance from a person's centre (m)."""
        self.ros = ros
        self.person, self.standoff = person, float(standoff)
        self.plan_range, self.explain = float(plan_range), explain
        self.networks = list(drive_networks)
        self.deadman_s, self.look_s, self.time_limit_s = deadman_s, look_s, time_limit_s
        self.trail_step = trail_step
        self.lock = threading.RLock()   # ROS callbacks may run inside a locked call
        self.queue = deque()
        self.phase = 'idle'
        self.goal = None            # {'x', 'y', 'yaw'}
        self.seq = 0                # bumps per goal: late callbacks of an old goal are ignored
        self.preview = []           # [[x, y], ...] planned before Go (dashed)
        self.look_until = None
        self.path_asked = False
        self.handle = None
        self.holder = None          # {'client', 'name', 'beat'}
        self.started = None
        self.armed_at = None
        self.feedback = {}
        self.result = None
        self.notice = None          # one-line message for the page, e.g. "No path to that point"
        self.notice_at = 0.0        # shown for a few seconds only
        self.home = [0.0, 0.0]
        self.trail = []
        self.past = []              # [{'x', 'y', 'outcome'}] this session
        self.pose = None
        self.session = 0

    # ---------- from the HTTP threads ----------
    def may_drive(self, ip):
        return on_network(ip, self.networks)

    def command(self, action, args, client, name, ip):
        """Validate who may do it, then queue it for tick(). Returns (accepted, message)."""
        if action not in ('stop', 'beat', 'preview', 'go', 'cancel', 'dismiss', 'home'):
            return False, 'unknown action'
        if action not in ('stop', 'beat') and not self.may_drive(ip):
            return False, "Join the rover's hotspot to set goals and drive"
        with self.lock:
            if action == 'beat':        # cheap and frequent: handled here, not queued
                if self.holder and self.holder['client'] == client:
                    self.holder['beat'] = time.monotonic()
                    return True, ''
                return False, 'not holding the drive'
            self.queue.append((action, dict(args or {}), client, name))
        return True, 'ok'

    def snapshot(self, client=None, ip=None):
        with self.lock:
            fb = self.feedback
            return {
                'phase': self.phase, 'goal': self.goal, 'preview': self.preview,
                'result': self.result, 'home': self.home,
                'notice': self.notice if time.monotonic() - self.notice_at < self._notice_s() else None,
                'trail': self.trail[-2000:], 'past': self.past[-50:],
                'elapsed': (round(time.monotonic() - self.started, 1)
                            if self.started and self.phase == 'driving' else None),
                'remaining': fb.get('distance_remaining'), 'recoveries': fb.get('recoveries', 0),
                'holder': self.holder['name'] if self.holder else None,
                'you_hold': bool(self.holder and client and self.holder['client'] == client),
                'you_may_drive': self.may_drive(ip) if ip else False,
            }

    # ---------- ROS thread ----------
    def new_session(self):
        """Drive stack (re)started: odometry starts again at (0, 0)."""
        with self.lock:
            self.session += 1
            self.home, self.trail, self.past = [0.0, 0.0], [], []
            self._reset_goal('idle')

    def tick(self, now, pose, gate, stack_up, simulated=False, dry_run=False, driver=None):
        """Run queued commands and watch the drive. gate / driver: latest /nav/safety_status and
        /truck_hw/status dicts when fresh, else None."""
        with self.lock:
            self.pose = pose
            if pose and (not self.trail or math.hypot(pose['x'] - self.trail[-1][0],
                                                      pose['y'] - self.trail[-1][1]) >= self.trail_step):
                self.trail.append([round(pose['x'], 3), round(pose['y'], 3)])
                del self.trail[:-5000]
            while self.queue:
                self._run(*self.queue.popleft(), now=now, pose=pose, stack_up=stack_up,
                          simulated=simulated, dry_run=dry_run)
            if self.phase == 'planning' and not self.path_asked and now >= self.look_until:
                self.path_asked = True
                seq = self.seq
                self.ros.compute_path(dict(self.goal), lambda path, planner: self._on_path(seq, path))
            if self.phase in ('arming', 'driving'):
                if not stack_up:
                    self._finish('stopped', 'The drive stack stopped')
                elif self.holder and now - self.holder['beat'] > self.deadman_s:
                    # 0.6 s tripped on every drive from a Windows laptop over the 2.4 GHz hotspot
                    # (2026-12-04): Wi-Fi stalls + 100 KB polls. 1.0 s = ~16 cm more at 0.4 m/s.
                    gap = now - self.holder['beat']
                    self._finish('stopped', f"Lost contact with {self.holder['name']} "
                                            f"(no heartbeat for {gap:.1f} s)")
                elif (self.phase == 'driving' and gate is not None and not gate.get('armed')
                      and self.armed_at is not None and now - self.armed_at > 1.0):
                    self._finish('stopped', 'Safety gate: ' + str(gate.get('reason') or 'disarmed'))
                elif self.phase == 'driving' and driver and driver.get('reason') in DRIVER_FAULTS:
                    self._finish('stopped', DRIVER_FAULTS[driver['reason']])
                elif self.phase == 'driving' and now - self.started > self.time_limit_s:
                    self._finish('timeout', f'No arrival within {self.time_limit_s:.0f} s')
            if self.phase in ('planning', 'preview') and not stack_up:
                self._reset_goal('idle')

    def _run(self, action, args, client, name, now, pose, stack_up, simulated, dry_run):
        self.notice = None
        if action == 'stop':
            if self.phase in ('arming', 'driving'):
                self._finish('stopped', f'Stopped from {name}')
            else:
                self.ros.arm(False, lambda ok, msg: None)   # also covers go_to.py / a terminal arm
                if self.phase in ('planning', 'preview'):
                    self._reset_goal('idle')
            return
        if action == 'home':
            if pose:
                self.home = [round(pose['x'], 3), round(pose['y'], 3)]
            return
        if action == 'dismiss':
            if self.phase == 'result':
                self._reset_goal('idle')
            return
        if action == 'cancel':
            if self.phase in ('planning', 'preview'):
                self._reset_goal('idle')
            return
        if action == 'preview':
            if not stack_up or pose is None:
                self.notice, self.notice_at = 'Start the driving stack first', time.monotonic()
                return
            if self.phase not in ('idle', 'preview', 'result', 'planning'):
                self.notice, self.notice_at = 'Stop the current goal first', time.monotonic()
                return
            x, y = self._goal_point(args, pose)
            if x is None:
                self.notice, self.notice_at = ('That person is no longer tracked' if 'person' in args
                                               else 'Bad goal'), time.monotonic()
                return
            if x == 'near':
                self.notice, self.notice_at = 'Already in front of that person', time.monotonic()
                return
            r = self.plan_range
            if r and max(abs(x - pose['x']), abs(y - pose['y'])) > r:
                far = math.hypot(x - pose['x'], y - pose['y'])
                what = 'The start is' if args.get('home') else 'That point is'
                self.notice = (f'{what} {far:.1f} m away: the rover plans within {r:.1f} m of itself. '
                               'Set a goal on the way first.')
                self.notice_at = time.monotonic()
                return
            self._reset_goal('planning')
            self.seq += 1
            self.goal = {'x': round(x, 3), 'y': round(y, 3),
                         'yaw': math.atan2(y - pose['y'], x - pose['x'])}   # = facing a tapped person
            if 'person' in args:
                self.goal['person'] = args['person']
            self.ros.clear_costmaps()      # forget trails of people setting up (go_to.py default)
            self.look_until, self.path_asked = now + self.look_s, False
            return
        if action == 'go':
            if self.phase != 'preview':
                self.notice, self.notice_at = 'Set a goal and wait for its path first', time.monotonic()
                return
            if simulated and not dry_run:
                self.notice, self.notice_at = 'The LiDAR is simulated: only a dry run may drive', time.monotonic()
                return
            self.phase = 'arming'
            self.holder = {'client': client, 'name': name, 'beat': now}
            seq = self.seq
            self.ros.arm(True, lambda ok, msg: self._on_armed(seq, ok, msg))

    def _notice_s(self):
        return 4.0 + len(self.notice or '') / 25    # long explanations stay up long enough to read

    def _goal_point(self, args, pose):
        try:
            if args.get('home'):
                return self.home
            if 'person' in args:
                p = self.person(args['person'])
                if p is None:
                    return None, None
                dx, dy = p['x'] - pose['x'], p['y'] - pose['y']
                d = math.hypot(dx, dy)
                if d <= self.standoff + 0.1:
                    return 'near', None
                k = (d - self.standoff) / d
                return pose['x'] + k * dx, pose['y'] + k * dy
            if 'ahead' in args:
                a, left = float(args['ahead']), float(args.get('left', 0.0))
                c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
                return pose['x'] + a * c - left * s, pose['y'] + a * s + left * c
            x, y = float(args['x']), float(args['y'])
            return (x, y) if math.isfinite(x) and math.isfinite(y) else (None, None)
        except (KeyError, TypeError, ValueError):
            return None, None

    # ---------- callbacks (ROS thread) ----------
    def _on_path(self, seq, path):
        with self.lock:
            if seq != self.seq or self.phase != 'planning':
                return
            if path:
                self.phase, self.preview = 'preview', path
            else:
                why = None
                if self.explain and self.goal and self.pose:
                    try:
                        why = self.explain(dict(self.goal), dict(self.pose))
                    except Exception:   # an explanation must never break the mission
                        why = None
                self._reset_goal('idle')
                self.notice, self.notice_at = why or 'No path to that point', time.monotonic()

    def _on_armed(self, seq, ok, msg):
        with self.lock:
            if seq != self.seq or self.phase != 'arming':
                if ok:
                    self.ros.arm(False, lambda *_: None)
                return
            if not ok:
                self._finish('arm_failed', msg or 'The gate refused')
                return
            self.armed_at = self.started = time.monotonic()
            self.phase = 'driving'
            self.ros.send_goal(dict(self.goal),
                               on_feedback=lambda fb: self._on_feedback(seq, fb),
                               on_result=lambda outcome: self._on_result(seq, outcome),
                               on_accept=lambda handle: self._on_accept(seq, handle))

    def _on_accept(self, seq, handle):
        with self.lock:
            if seq != self.seq or self.phase != 'driving':
                if handle is not None:
                    self.ros.cancel(handle)
                return
            if handle is None:
                self._finish('rejected', 'Nav2 rejected the goal')
            else:
                self.handle = handle

    def _on_feedback(self, seq, fb):
        with self.lock:
            if seq == self.seq:
                self.feedback = fb

    def _on_result(self, seq, outcome):
        with self.lock:
            if seq == self.seq and self.phase == 'driving':
                self.handle = None      # finished on its own: nothing to cancel
                self._finish(outcome, '')

    # ---------- internals (lock held) ----------
    def _finish(self, outcome, detail):
        if self.handle is not None:
            self.ros.cancel(self.handle)
        self.ros.arm(False, lambda ok, msg: None)
        off = None
        if self.goal and self.pose:
            off = round(math.hypot(self.goal['x'] - self.pose['x'], self.goal['y'] - self.pose['y']), 2)
        took = round(time.monotonic() - self.started, 1) if self.started else None
        self.result = {'outcome': outcome, 'title': OUTCOME_TEXT.get(outcome, outcome), 'detail': detail,
                       'off_m': off, 'seconds': took, 'recoveries': self.feedback.get('recoveries', 0),
                       'by': self.holder['name'] if self.holder else None}
        if self.goal:
            self.past.append({'x': self.goal['x'], 'y': self.goal['y'], 'outcome': outcome})
        goal, result = self.goal, self.result
        self._reset_goal('result')
        self.goal, self.result = goal, result
        self.seq += 1           # late callbacks of this goal are ignored

    def _reset_goal(self, phase):
        self.phase = phase
        self.goal, self.preview, self.handle, self.holder = None, [], None, None
        self.started = self.armed_at = self.look_until = None
        self.feedback, self.result = {}, None
