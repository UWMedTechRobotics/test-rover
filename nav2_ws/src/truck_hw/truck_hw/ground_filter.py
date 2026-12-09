"""Per-scan floor removal: /lidar/points -> /lidar/obstacles (points truly above the floor).

Why (measured 2026-12-01 on the real truck): the chassis pitches a degree or two on its suspension
when it accelerates or brakes. With the floor assumed at the parked (calibrated) tilt, a 2 deg dip
makes the floor 2 m ahead look ~7 cm high: Nav2 marked a wall-to-wall "obstacle" band and cells
next to the truck, the controller reported "collision ahead" and the planner "start in lethal
space". Here the floor plane is fitted in every scan instead, starting from the calibrated mount,
and only points between min_height and max_height above THAT plane are published.

Falls back to the calibrated plane when too little floor is visible or the fit disagrees with the
calibration by more than max_tilt_deg / max_offset (e.g. a ramp or a big object filling the view).
Publishes one cloud per input cloud (possibly empty), same stamp and frame (lidar_link), so the
gate's LiDAR freshness check keeps working.

For the browser view (truck_viz) it also publishes, per scan, a small JSON status (fit used or
fallen back, its tilt, points per class) and, only while someone subscribes, every point with the
class this filter gave it (/lidar/classified, field `label`: see LABELS).

With obstacle_memory set, it also feeds each scan to obstacle_memory, which publishes the
remembered obstacles for both Nav2 costmaps (/lidar/obstacle_memory), reusing this cloud.
"""
import json
import math

import numpy as np


FLOOR, HIGH, NOISE, OBSTACLE = 0, 1, 2, 3
LABELS = {FLOOR: 'floor', HIGH: 'high', NOISE: 'noise', OBSTACLE: 'obstacle'}


def calibrated_plane(mount_xyz, mount_rpy):
    """Floor (base_link z = 0) in the LiDAR frame as z = a*x + b*y + c."""
    roll, pitch, yaw = mount_rpy
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    # third row of R = Rz(yaw) Ry(pitch) Rx(roll): base z of a LiDAR-frame point (plus mount z)
    r3 = np.array([-sp, cp * sr, cp * cr])
    tz = float(mount_xyz[2])
    # r3 . p + tz = 0  ->  z = -(r3x x + r3y y + tz) / r3z
    return np.array([-r3[0] / r3[2], -r3[1] / r3[2], -tz / r3[2]])


def fit_floor(xyz, guess, x_range=(0.3, 4.0), half_width=1.5, min_points=300):
    """Refine plane z = a x + b y + c from points near `guess`. Returns (plane, n_inliers)."""
    p = xyz[(xyz[:, 0] > x_range[0]) & (xyz[:, 0] < x_range[1]) & (np.abs(xyz[:, 1]) < half_width)]
    plane = np.asarray(guess, dtype=float)
    inliers = 0
    for tol in (0.08, 0.04, 0.02):
        r = p[:, 2] - (plane[0] * p[:, 0] + plane[1] * p[:, 1] + plane[2])
        q = p[np.abs(r) < tol]
        inliers = len(q)
        if inliers < min_points:
            return np.asarray(guess, dtype=float), inliers
        plane, *_ = np.linalg.lstsq(np.c_[q[:, 0], q[:, 1], np.ones(len(q))], q[:, 2], rcond=None)
    return plane, inliers


def plausible(plane, guess, max_tilt_deg, max_offset):
    tilt = max(abs(math.degrees(math.atan(plane[0]) - math.atan(guess[0]))),
               abs(math.degrees(math.atan(plane[1]) - math.atan(guess[1]))))
    return tilt <= max_tilt_deg and abs(plane[2] - guess[2]) <= max_offset


def height_above(xyz, plane):
    a, b, c = plane
    return (xyz[:, 2] - (a * xyz[:, 0] + b * xyz[:, 1] + c)) / math.sqrt(1 + a * a + b * b)


def obstacles(xyz, plane, min_height, max_height):
    h = height_above(xyz, plane)
    return xyz[(h > min_height) & (h < max_height)]


def isolated_mask(xyz, cell=0.05, min_points=3):
    """True for points with at least `min_points` points (itself included) in the surrounding
    3 x 3 x 3 block of `cell`-sized voxels. Real objects are dense clusters; the D1R also returns
    ~10 lone points per scan above the floor (measured 2026-12-01), some in the truck's path,
    each enough for a "collision ahead" and a needless back-up.
    """
    if len(xyz) == 0:
        return np.zeros(0, dtype=bool)
    v = np.floor(xyz / cell).astype(np.int64) + (1 << 20)          # non-negative voxel indices
    enc = lambda a: (a[:, 0] << 42) | (a[:, 1] << 21) | a[:, 2]     # noqa: E731
    keys, inverse, counts = np.unique(enc(v), return_inverse=True, return_counts=True)
    uniq = np.stack([(keys >> 42) & 0x1FFFFF, (keys >> 21) & 0x1FFFFF, keys & 0x1FFFFF], axis=1)
    total = np.zeros(len(keys), dtype=np.int64)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                nb = enc(uniq + np.array([dx, dy, dz]))
                i = np.clip(np.searchsorted(keys, nb), 0, len(keys) - 1)
                total += np.where(keys[i] == nb, counts[i], 0)
    return total[inverse.ravel()] >= min_points


def remove_isolated(xyz, cell=0.05, min_points=3):
    """Drop isolated points (see isolated_mask)."""
    return xyz[isolated_mask(xyz, cell, min_points)]


def classify(xyz, plane, min_height, max_height, min_cluster=3, passes=2):
    """One label per point (FLOOR, HIGH, NOISE, OBSTACLE). xyz[labels == OBSTACLE] is exactly the
    published obstacle cloud: in the height band, and kept by `passes` rounds of isolated-point
    removal (a 2nd pass removes noise points that only had other noise points as neighbours:
    live scans, 134 -> 6 (1 pass) -> 2 (2 passes) small clumps, 95 % of points kept)."""
    h = height_above(xyz, plane)
    labels = np.full(len(xyz), FLOOR, dtype=np.uint8)
    labels[h >= max_height] = HIGH
    keep = np.nonzero((h > min_height) & (h < max_height))[0]
    labels[keep] = NOISE
    for _ in range(passes if min_cluster > 1 else 0):
        keep = keep[isolated_mask(xyz[keep], 0.05, min_cluster)]
    labels[keep] = OBSTACLE
    return labels


def tilt_deg(plane, guess):
    """Fitted floor vs the calibrated one: (pitch, roll) difference in degrees."""
    return (round(math.degrees(math.atan(plane[0]) - math.atan(guess[0])), 2),
            round(math.degrees(math.atan(plane[1]) - math.atan(guess[1])), 2))


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, PointField
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import String

    rclpy.init()
    node = Node('ground_filter')
    p = lambda name, default: node.declare_parameter(name, default).value  # noqa: E731
    guess = calibrated_plane(p('mount_xyz', [0.19, 0.0, 0.192]), p('mount_rpy', [0.0, 0.07, 0.0]))
    min_h, max_h = float(p('min_height', 0.07)), float(p('max_height', 0.6))
    max_tilt, max_offset = float(p('max_tilt_deg', 6.0)), float(p('max_offset', 0.06))
    min_cluster = int(p('min_cluster_points', 3))   # 1 = keep isolated points
    cluster_passes = int(p('cluster_passes', 2))
    pub = node.create_publisher(PointCloud2, p('output_topic', '/lidar/obstacles'),
                                qos_profile_sensor_data)
    labelled = node.create_publisher(PointCloud2, '/lidar/classified', qos_profile_sensor_data)
    status = node.create_publisher(String, '/lidar/ground_status', 10)
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate(('x', 'y', 'z', 'label'))]
    stats = {'fallback': 0, 'n': 0}
    memory_size = float(p('obstacle_memory_size', 0.0))   # m; 0 = off
    if memory_size > 0:
        from truck_hw.obstacle_memory import attach
        remember = attach(node, memory_size)

    def on_cloud(msg):
        raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.column_stack([raw['x'], raw['y'], raw['z']]).astype(np.float64)
        plane, n = fit_floor(xyz, guess)
        stats['n'] += 1
        fitted = n >= 300 and plausible(plane, guess, max_tilt, max_offset)
        tilt = tilt_deg(plane, guess)
        if not fitted:
            plane = guess
            stats['fallback'] += 1
            node.get_logger().warn(f'Floor fit not used ({n} floor points): calibrated plane '
                                   f'({stats["fallback"]}/{stats["n"]} scans)', throttle_duration_sec=5.0)
        labels = classify(xyz, plane, min_h, max_h, min_cluster, cluster_passes)
        out = xyz[labels == OBSTACLE].astype(np.float32)
        pub.publish(point_cloud2.create_cloud_xyz32(msg.header, out))
        if memory_size > 0:
            remember(msg.header, xyz, out)
        counts = np.bincount(labels, minlength=len(LABELS))
        status.publish(String(data=json.dumps(dict(
            fitted=bool(fitted), floor_points=int(n), tilt_deg=tilt,
            offset_cm=round(float(plane[2] - guess[2]) * 100, 1) if fitted else 0.0,
            min_height=min_h, max_height=max_h,
            counts={LABELS[k]: int(c) for k, c in enumerate(counts)},
            fallback=stats['fallback'], scans=stats['n']))))
        if labelled.get_subscription_count():
            pts = np.column_stack([xyz, labels]).astype(np.float32)
            labelled.publish(point_cloud2.create_cloud(msg.header, fields, pts))

    node.create_subscription(PointCloud2, p('input_topic', '/lidar/points'), on_cloud,
                             qos_profile_sensor_data)
    node.get_logger().info(f'Floor fitted per scan; obstacles {min_h:.2f}-{max_h:.2f} m above it')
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
