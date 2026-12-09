"""people_tracker: LiDAR blobs + YOLO person boxes -> tracked people for the web view (#4).

    in   /lidar/obstacles      sensor_msgs/PointCloud2 (ground_filter, lidar_link), one per scan
         /camera/detections    vision_msgs/Detection2DArray (yolo_node), stamped with the image time
         /camera/camera_info   sensor_msgs/CameraInfo, if anything publishes it; else the
                               camera_info_file YAML (camera.intrinsics), else camera_matrix
         TF                    lidar_link -> the detections' frame (camera_optical_frame, from
                               calibration), and `frame` (map) -> lidar_link at the scan time
    out  /people/tracks        std_msgs/String, JSON, once per scan, even when empty:
         {"stamp": s, "frame": "map", "people": [{"id", "x", "y", "vx", "vy", "conf", "r"}]}
         x, y: ground-plane centre in `frame` (m); vx, vy: m/s; conf: 0-1; r: footprint radius (m).
         "frame" is the LiDAR's own frame while `frame` has no TF (drive layer not running).

Not in any safety path: the gate and the costmaps keep reading the LiDAR directly. If the camera,
YOLO, calibration or this node fails, the truck drives exactly as before; there are just no people.
Cheap by design: with no person box in the last `max_sync` s and no live track, a scan costs a
timestamp check and an empty message. The algorithm lives in people.py (tested without ROS).
"""
import json

import numpy as np

from truck_hw.people import Box, Tracker, camera_info_yaml, observations


def to_rt(tf):
    """geometry_msgs/TransformStamped -> (R 3x3, t 3)."""
    q, v = tf.transform.rotation, tf.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return r, np.array([v.x, v.y, v.z])


def main():
    import rclpy
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import String
    import tf2_ros
    from vision_msgs.msg import Detection2DArray

    rclpy.init()
    node = Node('people_tracker')
    p = lambda name, default: node.declare_parameter(name, default).value  # noqa: E731
    frame = str(p('frame', 'map'))
    person_labels = {str(v) for v in p('person_labels', ['person', '0'])}
    min_score = float(p('min_score', 0.4))
    max_sync = float(p('max_sync', 0.2))           # s between image and scan to pair them
    cell = float(p('cluster_cell', 0.2))
    max_size = float(p('max_person_size', 1.0))
    k = [float(v) for v in p('camera_matrix', [0.0])]          # [fx, fy, cx, cy]; [0] = from CameraInfo
    dist = [float(v) for v in p('distortion', [0.0])]          # plumb_bob k1 k2 p1 p2 k3
    state = dict(k=tuple(k) if len(k) == 4 else None, dist=tuple(dist), det=None, cam=None,
                 frame=None)
    info_file = str(p('camera_info_file', ''))
    if info_file:
        with open(info_file) as f:
            state['k'], state['dist'] = camera_info_yaml(f.read())
    tracker = Tracker(gate=float(p('gate', 0.7)), max_age=float(p('max_age', 1.0)))
    pub = node.create_publisher(String, p('output_topic', '/people/tracks'), 10)
    buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(buffer, node)
    log = node.get_logger()

    def on_info(msg):
        if msg.k[0] > 0:
            state['k'] = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])
            state['dist'] = tuple(msg.d[:5])

    def on_detections(msg):
        boxes = [Box(d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x,
                     d.bbox.size_y, h.hypothesis.score)
                 for d in msg.detections for h in d.results[:1]
                 if h.hypothesis.class_id in person_labels and h.hypothesis.score >= min_score]
        state['det'] = (Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, msg.header.frame_id, boxes)

    def lookup(target, source, stamp):
        try:
            return to_rt(buffer.lookup_transform(target, source, stamp, Duration(seconds=0.05)))
        except tf2_ros.TransformException:
            return None

    def publish(t, used_frame, tracks):
        pub.publish(String(data=json.dumps(dict(stamp=round(t, 3), frame=used_frame,
                                                people=[tr.as_dict() for tr in tracks]))))

    def on_scan(msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        det = state['det']
        boxes = det[2] if det and det[2] and abs(det[0] - t) <= max_sync else None
        if not boxes and not tracker.tracks:
            publish(t, state['frame'] or frame, [])
            return
        sensor = msg.header.frame_id
        world = lookup(frame, sensor, msg.header.stamp)
        used_frame = frame if world is not None else sensor
        if used_frame != state['frame']:          # positions are not comparable across frames
            tracker.tracks.clear()
            state['frame'] = used_frame
            if world is None:
                log.warn(f'No TF {frame} <- {sensor}: tracking in {sensor}', throttle_duration_sec=10.0)
        world = world or (np.eye(3), np.zeros(3))
        if boxes and state['cam'] is None:        # camera mount is static: look it up once
            state['cam'] = lookup(det[1], sensor, Time())
            if state['cam'] is None:
                log.warn(f'No TF {det[1]} <- {sensor} (camera calibration): LiDAR-only tracking',
                         throttle_duration_sec=10.0)
        if boxes and state['k'] is None:
            log.warn('No camera intrinsics (camera_info or camera_matrix)', throttle_duration_sec=10.0)
        raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.column_stack([raw['x'], raw['y'], raw['z']]).astype(np.float64)
        people, others = observations(xyz, state['cam'], world, state['k'], state['dist'], boxes,
                                      cell, max_size)
        publish(t, used_frame, tracker.update(t, people, others))

    node.create_subscription(CameraInfo, p('camera_info_topic', '/camera/camera_info'), on_info, 1)
    node.create_subscription(Detection2DArray, p('detections_topic', '/camera/detections'),
                             on_detections, 10)
    node.create_subscription(PointCloud2, p('obstacle_topic', '/lidar/obstacles'), on_scan,
                             qos_profile_sensor_data)
    log.info(f'People tracker: obstacles + person boxes -> /people/tracks in {frame}')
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
