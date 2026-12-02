"""Live "what the truck sees and thinks" view in a browser, served from the Pi.

    ros2 run truck_hw truck_viz          (started by real.launch.py; port 8090)
    open http://<pi-ip>:8090

Shows, around the truck (heading up): LiDAR floor points (dim) and obstacle points (bright,
from ground_filter), the global costmap (red = blocked, orange = too close for the footprint,
amber = cost), the planned path, the controller's lookahead point and collision-check arc, the
truck's outline, and the gate / driver / odometry state. Read-only: it never commands the truck.
"""
import json
import math
import threading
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


def main():
    import rclpy
    from map_msgs.msg import OccupancyGridUpdate
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from geometry_msgs.msg import PointStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Bool, String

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
    lock = threading.Lock()
    st = {'pose': None, 'speed': 0.0, 'floor': [], 'obst': [], 'cost': [], 'cost_res': 0.1,
          'path': [], 'arc': [], 'lookahead': None, 'gate': {}, 'driver': {}, 'tracking': False,
          'nearest': None, 'togo': None, 'outline': outline}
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
        q = msg.pose.pose
        with lock:
            st['pose'] = {'x': q.position.x, 'y': q.position.y, 'yaw': yaw_of(q.orientation)}
            st['speed'] = msg.twist.twist.linear.x
            if st['path']:
                gx, gy = st['path'][-1]
                st['togo'] = round(math.hypot(gx - q.position.x, gy - q.position.y), 2)

    def on_floor(msg):
        _, m = to_map(read_xyz(msg, 1500))
        with lock:
            st['floor'] = np.round(m, 2).tolist()

    def on_obst(msg):
        b, m = to_map(read_xyz(msg, 2500))
        ahead = b[(b[:, 0] > outline[1]) & (np.abs(b[:, 1]) < outline[2] + 0.1)]
        with lock:
            st['obst'] = np.round(m, 2).tolist()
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
    node.create_subscription(Path, '/plan', lambda m: st.__setitem__('path', path_xy(m, 2)), 10)
    node.create_subscription(Path, '/lookahead_collision_arc', lambda m: st.__setitem__('arc', path_xy(m)), 10)
    node.create_subscription(PointStamped, '/lookahead_point',
                             lambda m: st.__setitem__('lookahead', [m.point.x, m.point.y]), 10)
    node.create_subscription(String, '/nav/safety_status',
                             lambda m: st.__setitem__('gate', json.loads(m.data)), 10)
    node.create_subscription(String, '/truck_hw/status',
                             lambda m: st.__setitem__('driver', json.loads(m.data)), 10)
    node.create_subscription(Bool, '/lidar_odom/tracking', lambda m: st.__setitem__('tracking', m.data), 10)

    def refresh_cost():
        if grid['msg'] is not None and st['pose'] is not None:
            cells, res = cost_cells(grid['msg'], grid['data'], st['pose']['x'], st['pose']['y'], 7.0)
            with lock:
                st['cost'], st['cost_res'] = cells, res

    node.create_timer(0.3, refresh_cost)

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.startswith('/state'):
                with lock:
                    body = json.dumps(st).encode()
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
