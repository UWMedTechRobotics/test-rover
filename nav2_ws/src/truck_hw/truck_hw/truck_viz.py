"""Live "what the truck sees and thinks" view in a browser, served from the Pi.

    ros2 run truck_hw truck_viz          (started by real.launch.py; port 8090)
    open http://<pi-ip>:8090

Drive view, around the truck (heading up): LiDAR floor points (dim) and obstacle points (bright,
from ground_filter), the global costmap (red = blocked, orange = too close for the footprint,
amber = cost), the planned path, the controller's lookahead point and collision-check arc, the
truck's outline, and the gate / driver / odometry state.

LiDAR view: every return coloured by what the filters decided about it: truck body (self-filter
crop box), floor, too high, isolated noise, obstacle (ground_filter's /lidar/classified). These
two clouds are only subscribed while a browser has the LiDAR view open: they are the biggest
messages on the Pi.

Status panel: how fresh each part of the stack is (age of its last message, rate) plus IMU
calibration, floor-fit state and the DAC backend.

People: tracked people from /people/tracks (people_tracker; std_msgs/String JSON
{"stamp", "frame", "people": [{"id", "x", "y", "vx", "vy", "conf", "r"}]}), drawn as tappable
markers. Tapping one previews a goal `person_standoff` m from them (truck's front to their centre).

Mission control (POST /api/stack, /api/mission): start / stop the drive layer, preview a goal,
Go, Stop. The rules (hotspot-only driving, dead-man beat, always disarm at the end) live in
mission.Mission; starting and stopping the drive layer in stack.StackControl.
"""
import json
import math
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

PAGE = None  # web/index.html (three.js 3D view), loaded at start-up


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def cost_cells(grid, data, cx, cy, radius, pool=2, min_cost=20):
    """OccupancyGrid -> [[x, y, max cost], ...] near (cx, cy), max-pooled by `pool` cells."""
    info = grid.info
    w, h, res = info.width, info.height, info.resolution
    a = np.asarray(data, dtype=np.int16).reshape(h, w)
    i0 = max(0, int((cx - radius - info.origin.position.x) / res))
    i1 = min(w, int((cx + radius - info.origin.position.x) / res) + 1)
    j0 = max(0, int((cy - radius - info.origin.position.y) / res))
    j1 = min(h, int((cy + radius - info.origin.position.y) / res) + 1)
    if i1 <= i0 or j1 <= j0:
        return [], res * pool
    sub = a[j0:j1, i0:i1]
    hh, ww = (sub.shape[0] // pool) * pool, (sub.shape[1] // pool) * pool
    sub = sub[:hh, :ww].reshape(hh // pool, pool, ww // pool, pool).max(axis=(1, 3))
    js, is_ = np.nonzero(sub >= min_cost)
    xs = info.origin.position.x + (i0 + (is_ + 0.5) * pool) * res
    ys = info.origin.position.y + (j0 + (js + 0.5) * pool) * res
    return [[round(float(x), 2), round(float(y), 2), int(v)]
            for x, y, v in zip(xs, ys, sub[js, is_])], res * pool


def device_name(user_agent, ip):
    """'iPhone · .23' from the browser's User-Agent and the last part of its address."""
    ua = user_agent or ''
    kinds = (('iPhone', 'iPhone'), ('iPad', 'iPad'), ('Android', 'Android'), ('Macintosh', 'Mac'),
             ('Windows', 'Windows PC'), ('CrOS', 'Chromebook'), ('Linux', 'Linux'))
    kind = next((name for key, name in kinds if key in ua), 'Browser')
    return f"{kind} · .{ip.rsplit('.', 1)[-1]}" if ip.count('.') == 3 else kind


class Health:
    """Arrival times per source -> {name: {'age': s or None, 'hz': rate over the last 2 s}}."""

    def __init__(self, window=2.0):
        self.window, self.seen = window, {}

    def mark(self, name, now=None):
        now = time.monotonic() if now is None else now
        q = self.seen.setdefault(name, deque())
        q.append(now)
        while q and now - q[0] > self.window:
            q.popleft()

    def snapshot(self, names, now=None):
        now = time.monotonic() if now is None else now
        out = {}
        for name in names:
            q = self.seen.get(name)
            if not q:
                out[name] = {'age': None, 'hz': 0.0}
                continue
            recent = sum(1 for t in q if now - t <= self.window)
            out[name] = {'age': round(now - q[-1], 2), 'hz': round(recent / self.window, 1)}
        return out


class RosLink:
    """The ROS calls mission.Mission makes, all non-blocking (results arrive as callbacks in the
    ROS thread). Planner order as plan_preview.py: GridBased, then GridBasedReverse."""

    def __init__(self, node):
        from nav2_msgs.action import ComputePathToPose, NavigateToPose
        from nav2_msgs.srv import ClearEntireCostmap
        from rclpy.action import ActionClient
        from std_srvs.srv import SetBool
        self.ComputePathToPose, self.NavigateToPose, self.SetBool = ComputePathToPose, NavigateToPose, SetBool
        self.ClearEntireCostmap = ClearEntireCostmap
        self.arm_cli = node.create_client(SetBool, '/nav/arm')
        self.plan = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
        self.nav = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.clear_clis = [node.create_client(ClearEntireCostmap, name) for name in (
            '/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap')]
        self.planners = ('GridBased', 'GridBasedReverse')

    def nav_ready(self):
        return self.nav.server_is_ready()

    def clear_costmaps(self):
        for cli in self.clear_clis:
            if cli.service_is_ready():
                cli.call_async(self.ClearEntireCostmap.Request())

    @staticmethod
    def _pose(msg_pose, goal):
        msg_pose.header.frame_id = 'map'
        msg_pose.pose.position.x, msg_pose.pose.position.y = float(goal['x']), float(goal['y'])
        yaw = float(goal.get('yaw', 0.0))
        msg_pose.pose.orientation.z, msg_pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)

    def compute_path(self, goal, cb, i=0):
        if i >= len(self.planners) or not self.plan.server_is_ready():
            return cb([], None)
        g = self.ComputePathToPose.Goal()
        self._pose(g.goal, goal)
        g.use_start, g.planner_id = False, self.planners[i]     # start = the truck's pose

        def on_result(fut):
            res = fut.result()
            poses = res.result.path.poses if res is not None else []
            if poses:
                cb([[round(ps.pose.position.x, 3), round(ps.pose.position.y, 3)] for ps in poses], self.planners[i])
            else:
                self.compute_path(goal, cb, i + 1)

        def on_goal(fut):
            handle = fut.result()
            if handle is None or not handle.accepted:
                return self.compute_path(goal, cb, i + 1)
            handle.get_result_async().add_done_callback(on_result)

        self.plan.send_goal_async(g).add_done_callback(on_goal)

    def arm(self, value, cb):
        if not self.arm_cli.service_is_ready():
            return cb(False, 'the safety gate is not running')

        def done(fut):
            r = fut.result()
            cb(bool(r and r.success), r.message if r else 'no answer from the gate')
        self.arm_cli.call_async(self.SetBool.Request(data=bool(value))).add_done_callback(done)

    def send_goal(self, goal, on_feedback, on_result, on_accept):
        from action_msgs.msg import GoalStatus
        if not self.nav.server_is_ready():
            return on_accept(None)
        g = self.NavigateToPose.Goal()
        self._pose(g.pose, goal)
        outcome = {GoalStatus.STATUS_SUCCEEDED: 'arrived', GoalStatus.STATUS_ABORTED: 'aborted',
                   GoalStatus.STATUS_CANCELED: 'canceled'}

        def feedback(msg):
            f = msg.feedback
            on_feedback({'distance_remaining': round(float(f.distance_remaining), 2),
                         'recoveries': int(f.number_of_recoveries)})

        def on_goal(fut):
            handle = fut.result()
            if handle is None or not handle.accepted:
                return on_accept(None)
            on_accept(handle)
            handle.get_result_async().add_done_callback(
                lambda rf: on_result(outcome.get(rf.result().status if rf.result() else -1, 'aborted')))

        self.nav.send_goal_async(g, feedback_callback=feedback).add_done_callback(on_goal)

    @staticmethod
    def cancel(handle):
        handle.cancel_goal_async()


def people_in_map(msg, to_map):
    """/people/tracks JSON -> [{'id', 'x', 'y', 'vx', 'vy', 'conf', 'r'}] in the map frame.
    The tracker says "lidar_link" while it has no map TF: those go through the viewer's own pose."""
    people = [p for p in msg.get('people', []) if 'id' in p and 'x' in p and 'y' in p]
    if not people:
        return []
    xy = np.array([[p['x'], p['y']] for p in people], dtype=float)
    v = np.array([[p.get('vx', 0.0), p.get('vy', 0.0)] for p in people], dtype=float)
    if msg.get('frame', 'map') not in ('map', 'odom'):
        o = to_map(np.zeros((1, 3)))[1][0, :2]
        xy = to_map(np.c_[xy, np.zeros(len(xy))])[1][:, :2]
        v = to_map(np.c_[v, np.zeros(len(v))])[1][:, :2] - o     # rotate only
    return [{'id': p['id'], 'x': round(float(a), 2), 'y': round(float(b), 2),
             'vx': round(float(c), 2), 'vy': round(float(d), 2),
             'conf': round(float(p.get('conf', 1.0)), 2), 'r': float(p.get('r', 0.25))}
            for p, (a, b), (c, d) in zip(people, xy, v)]


def sample(xyz, limit):
    """Evenly spaced subset of at most `limit` rows."""
    if len(xyz) <= limit:
        return xyz
    return xyz[np.linspace(0, len(xyz) - 1, limit).astype(int)]


# LiDAR view: most points kept per class (noise and obstacles are what the view is about)
CLASS_LIMITS = {'floor': 3500, 'high': 2000, 'noise': 1500, 'obstacle': 4000, 'self': 800}
SOURCES = ('lidar', 'ground', 'imu', 'lidar_odom', 'ekf', 'gate', 'driver', 'plan', 'people')
PEOPLE_MAX_AGE = 1.5   # s: a track not refreshed for this long is no longer drawn or tappable


def main():
    import rclpy
    from map_msgs.msg import OccupancyGridUpdate
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from geometry_msgs.msg import PointStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Imu, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Bool, String
    from truck_sim.config_tools import keep_mask, rotation_from_rpy

    from .ground_filter import LABELS
    from .mission import Mission, explain_no_path
    from .stack import StackControl

    rclpy.init()
    node = Node('truck_viz')
    p = lambda name, default: node.declare_parameter(name, default).value  # noqa: E731
    port = int(p('port', 8090))
    mount_xyz = np.array(p('mount_xyz', [0.19, 0.0, 0.192]), dtype=float)
    r, pi, y = p('mount_rpy', [0.0, 0.07, 0.0])
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(pi), math.sin(pi), math.cos(y), math.sin(y)
    R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                  [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                  [-sp, cp * sr, cp * cr]])
    outline = [float(v) for v in p('outline', [-0.075, 0.25, 0.0725])]
    box_min = np.array(p('box_min', [-0.12, -0.1, -0.01]), dtype=float)
    box_max = np.array(p('box_max', [0.36, 0.1, 0.25]), dtype=float)
    raw_topic = p('raw_topic', '/lidar/points_raw')
    R_self = rotation_from_rpy(r, pi, y)   # exactly the self-filter's rotation
    drive_networks = list(p('drive_networks', ['10.42.0.0/24']))   # the rover's hotspot
    max_speed = float(p('max_speed', 0.3))
    lock = threading.Lock()
    health = Health()
    st = {'pose': None, 'speed': 0.0, 'floor': [], 'obst': [], 'cost': [], 'cost_res': 0.1,
          'path': [], 'arc': [], 'lookahead': None, 'gate': {}, 'driver': {}, 'tracking': False,
          'nearest': None, 'togo': None, 'outline': outline, 'ground': {}, 'imu': {}, 'lidar_source': None,
          'stack_state': 'off', 'people': []}
    # LiDAR view: filled only while a browser asks for it (see want_lidar / lidar_subs)
    lv = {'classes': {k: [] for k in CLASS_LIMITS}, 'self_count': 0, 'until': 0.0}
    grid = {'msg': None, 'data': None}

    def to_map(xyz_lidar):
        """LiDAR-frame points -> base_link -> map (2D pose), as an (N, 3) array (z = base height)."""
        b = xyz_lidar @ R.T + mount_xyz
        pose = st['pose']
        if pose is None:
            return b, b
        c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
        m = np.c_[pose['x'] + c * b[:, 0] - s * b[:, 1], pose['y'] + s * b[:, 0] + c * b[:, 1], b[:, 2]]
        return b, m

    def read_xyz(msg, limit):
        raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.column_stack([raw['x'], raw['y'], raw['z']]).astype(np.float64)
        if len(xyz) > limit:
            xyz = xyz[np.linspace(0, len(xyz) - 1, limit).astype(int)]
        return xyz

    def on_odom(msg):
        health.mark('ekf')
        q = msg.pose.pose
        with lock:
            st['pose'] = {'x': q.position.x, 'y': q.position.y, 'yaw': yaw_of(q.orientation)}
            st['speed'] = msg.twist.twist.linear.x

    def on_floor(msg):
        health.mark('lidar')
        _, m = to_map(read_xyz(msg, 700))     # the page polls 5x/s over the hotspot: keep it light
        with lock:
            st['floor'] = np.round(m, 2).tolist()

    def on_obst(msg):
        b, m = to_map(read_xyz(msg, 2500))
        ahead = b[(b[:, 0] > outline[1]) & (np.abs(b[:, 1]) < outline[2] + 0.1)]
        with lock:
            st['obst'] = np.round(m[::2], 2).tolist()   # nearest-ahead uses all 2500; the page half
            st['nearest'] = round(float(ahead[:, 0].min() - outline[1]), 2) if len(ahead) >= 5 else None

    def on_grid(msg):
        grid['msg'], grid['data'] = msg, np.asarray(msg.data, dtype=np.int16).copy()

    def on_update(u):
        if grid['msg'] is None:
            return
        info = grid['msg'].info
        a = grid['data'].reshape(info.height, info.width)
        patch = np.asarray(u.data, dtype=np.int16).reshape(u.height, u.width)
        a[u.y:u.y + u.height, u.x:u.x + u.width] = patch

    def on_classified(msg):
        raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z', 'label'), skip_nans=True)
        xyz = np.column_stack([raw['x'], raw['y'], raw['z']]).astype(np.float64)
        labels = raw['label'].astype(np.int64)
        out = {}
        for code, name in LABELS.items():
            _, m = to_map(sample(xyz[labels == code], CLASS_LIMITS[name]))
            out[name] = np.round(m, 3).tolist()
        with lock:
            lv['classes'].update(out)

    def on_raw(msg):
        """Self-filter hits: raw returns inside the truck's crop box (what /lidar/points lacks)."""
        raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.column_stack([raw['x'], raw['y'], raw['z']]).astype(np.float64)
        body = xyz[~keep_mask(xyz, mount_xyz, R_self, box_min, box_max)]
        _, m = to_map(sample(body, CLASS_LIMITS['self']))
        with lock:
            lv['classes']['self'], lv['self_count'] = np.round(m, 3).tolist(), len(body)

    def on_people(msg):
        try:
            people = people_in_map(json.loads(msg.data), to_map)
        except (ValueError, TypeError, AttributeError):
            return
        health.mark('people')
        with lock:
            st['people'] = people

    def live_people():
        return st['people'] if fresh('people', PEOPLE_MAX_AGE) else []

    def person(pid):
        return next((p for p in live_people() if p['id'] == pid), None)

    lidar_subs = []

    def lidar_view_subscriptions():
        """Subscribe to the two big clouds only while the LiDAR view is open (checked in the ROS
        thread: rclpy subscriptions are not created from the HTTP threads)."""
        wanted = time.monotonic() < lv['until']
        if wanted and not lidar_subs:
            lidar_subs.append(node.create_subscription(PointCloud2, '/lidar/classified', on_classified,
                                                       qos_profile_sensor_data))
            lidar_subs.append(node.create_subscription(PointCloud2, raw_topic, on_raw,
                                                       qos_profile_sensor_data))
        elif not wanted and lidar_subs:
            while lidar_subs:
                node.destroy_subscription(lidar_subs.pop())
            with lock:
                lv['classes'] = {k: [] for k in CLASS_LIMITS}

    def on_json(name, key):
        def cb(msg):
            health.mark(name)
            try:
                st[key] = json.loads(msg.data)
            except ValueError:
                pass
        return cb

    def marked(name, fn):
        def cb(msg):
            health.mark(name)
            fn(msg)
        return cb

    def path_xy(msg, step=1):
        return [[round(ps.pose.position.x, 3), round(ps.pose.position.y, 3)] for ps in msg.poses[::step]]

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Odometry, '/odometry/filtered', on_odom, 10)
    node.create_subscription(PointCloud2, '/lidar/points', on_floor, qos_profile_sensor_data)
    node.create_subscription(PointCloud2, p('obstacle_topic', '/lidar/obstacles'), on_obst,
                             qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, '/global_costmap/costmap', on_grid, latched)
    node.create_subscription(OccupancyGridUpdate, '/global_costmap/costmap_updates', on_update, 10)
    node.create_subscription(Path, '/plan', marked('plan', lambda m: st.__setitem__('path', path_xy(m, 2))), 10)
    node.create_subscription(Path, '/lookahead_collision_arc', lambda m: st.__setitem__('arc', path_xy(m)), 10)
    node.create_subscription(PointStamped, '/lookahead_point',
                             lambda m: st.__setitem__('lookahead', [m.point.x, m.point.y]), 10)
    node.create_subscription(String, '/nav/safety_status', on_json('gate', 'gate'), 10)
    node.create_subscription(String, '/truck_hw/status', on_json('driver', 'driver'), 10)
    node.create_subscription(String, '/lidar/ground_status', on_json('ground', 'ground'), 10)
    node.create_subscription(String, p('imu_status_topic', '/bno055/status'),
                             lambda m: st.__setitem__('imu', json.loads(m.data)), 10)
    node.create_subscription(Imu, p('imu_topic', '/bno055/imu'), lambda m: health.mark('imu'),
                             qos_profile_sensor_data)
    node.create_subscription(Bool, '/lidar_odom/tracking',
                             marked('lidar_odom', lambda m: st.__setitem__('tracking', m.data)), 10)
    # only fake_lidar (sensors.launch.py) publishes this; silence = the real driver
    node.create_subscription(String, '/lidar/source', on_json('source', 'lidar_source'), 10)
    node.create_subscription(String, p('people_topic', '/people/tracks'), on_people, 10)
    node.create_timer(0.5, lidar_view_subscriptions)

    # ---------- mission control ----------
    link = RosLink(node)
    turn_r = float(p('turning_radius', 0.58))

    def cost_at(x, y):
        msg = grid['msg']
        if msg is None:
            return None
        info = msg.info
        i = int(math.floor((x - info.origin.position.x) / info.resolution))
        j = int(math.floor((y - info.origin.position.y) / info.resolution))
        if not (0 <= i < info.width and 0 <= j < info.height):
            return None
        return int(grid['data'][j * info.width + i])

    mission = Mission(link, drive_networks=drive_networks, plan_range=float(p('plan_range', 0.0)),
                      explain=lambda goal, pose: explain_no_path(cost_at, goal, pose, turn_r),
                      person=person, standoff=float(p('person_standoff', 0.8)) + outline[1])
    stack = StackControl()
    was = {'up': False}

    def fresh(name, max_age):
        h = health.snapshot([name])[name]
        return h['age'] is not None and h['age'] <= max_age

    def simulated():
        return fresh('source', 3.0) and (st['lidar_source'] or {}).get('source') == 'simulated'

    def stack_status():
        """off / starting / up / stopping / external (drive layer started outside the page)."""
        ours, state = stack.running(), stack.state()
        alive = fresh('gate', 1.2) and fresh('ekf', 1.0) and link.nav_ready()
        if state == 'stopping':
            return 'stopping'
        if alive:
            return 'up' if ours else 'external'
        return 'starting' if ours or state == 'starting' else 'off'

    def mission_tick():
        status = st['stack_state'] = stack_status()     # cached: the HTTP threads only read it
        up = status in ('up', 'external')
        if up and not was['up']:
            mission.new_session()       # odometry restarted at (0, 0)
        was['up'] = up
        pose = st['pose'] if fresh('ekf', 1.0) else None
        gate = st['gate'] if fresh('gate', 1.2) else None
        mission.tick(time.monotonic(), pose, gate, up, simulated(),
                     dry_run=(st['driver'] or {}).get('backend') == 'mock',
                     driver=st['driver'] if fresh('driver', 1.0) else None)
        r = mission.result
        if r is not None and r is not was.get('result'):      # one journal line per ended goal
            text = f"Goal ended: {r['outcome']}: {r.get('detail') or ''}"
            if r['outcome'] == 'arrived':      # one call site per severity (rclpy rule)
                node.get_logger().info(text)
            else:
                node.get_logger().warn(text)
        was['result'] = r
        if mission.phase != 'driving':  # Nav2's last path / arc stay published: not live any more
            st['path'], st['arc'], st['lookahead'] = [], [], None

    node.create_timer(0.05, mission_tick)

    def refresh_cost():
        if grid['msg'] is not None and st['pose'] is not None:
            cells, res = cost_cells(grid['msg'], grid['data'], st['pose']['x'], st['pose']['y'], 7.0)
            with lock:
                st['cost'], st['cost_res'] = cells, res

    node.create_timer(0.3, refresh_cost)

    class Handler(BaseHTTPRequestHandler):
        def who(self):
            ip = self.client_address[0]
            return (self.headers.get('X-Client', '')[:64], device_name(self.headers.get('User-Agent'), ip), ip)

        def reply(self, code, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            try:
                n = min(int(self.headers.get('Content-Length') or 0), 4096)
                args = json.loads(self.rfile.read(n) or b'{}')
                if not isinstance(args, dict):
                    raise ValueError
            except ValueError:
                return self.reply(400, {'ok': False, 'message': 'bad request'})
            client, name, ip = self.who()
            if self.path == '/api/mission':
                ok, msg = mission.command(str(args.get('action')), args, client, name, ip)
            elif self.path == '/api/stack':
                ok, msg = stack_command(args, ip)
            else:
                return self.reply(404, {'ok': False, 'message': 'not found'})
            self.reply(200, {'ok': ok, 'message': msg})

        def do_GET(self):
            if self.path.startswith('/state'):
                lidar_view = 'lidar=1' in self.path
                if lidar_view:
                    lv['until'] = time.monotonic() + 3.0
                client, _, ip = self.who()
                with lock:
                    out = dict(st, health=health.snapshot(SOURCES), people=live_people())
                    out['simulated'] = simulated()
                    out['mission'] = mission.snapshot(client, ip)
                    out['stack'] = {'state': st['stack_state'], 'error': stack.error, 'max_speed': max_speed,
                                    'dry_run': (st['driver'] or {}).get('backend') == 'mock',
                                    'service': stack.systemd}
                    out['togo'] = out['mission']['remaining']
                    if lidar_view:
                        out['lidar_view'] = {'classes': lv['classes'], 'self_count': lv['self_count'],
                                             'live': bool(lidar_subs)}
                    body = json.dumps(out).encode()
                ctype = 'application/json'
            elif self.path in self.files:
                path, ctype = self.files[self.path]
                with open(path, 'rb') as f:
                    body = f.read()
            else:
                self.send_response(404)
                self.end_headers()
                return
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    def stack_command(args, ip):
        if args.get('action') == 'stop':
            mission.command('stop', {}, '', 'the page', ip)       # disarm first
            return stack.stop()
        if args.get('action') != 'start':
            return False, 'unknown action'
        dry = bool(args.get('dry_run')) or simulated()
        if not dry and not mission.may_drive(ip):
            return False, "Join the rover's hotspot to start with the real DAC (a dry run works from anywhere)"
        if st['stack_state'] in ('up', 'external'):
            return False, 'The driving stack is already running'
        return stack.start(dry)

    import os
    from ament_index_python.packages import get_package_share_directory
    web = os.path.join(get_package_share_directory('truck_hw'), 'web')
    files = {'/': ('index.html', 'text/html; charset=utf-8'),
             '/index.html': ('index.html', 'text/html; charset=utf-8'),
             '/three.module.min.js': ('three.module.min.js', 'text/javascript')}
    # read on every request: edits to web/ show up on a browser reload (symlink install)
    Handler.files = {k: (os.path.join(web, f), t) for k, (f, t) in files.items()}
    server = ThreadingHTTPServer(('0.0.0.0', port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'Truck view on http://<this-pi>:{port}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
