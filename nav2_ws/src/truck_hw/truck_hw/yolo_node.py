"""YOLO person detection on the truck's camera (issue #4, step "YOLO on the Orange Pi").

    ros2 run truck_hw yolo_node --ros-args -p model:=/home/uwmtr/models/yolo26n.pt
    ros2 launch truck_hw real.launch.py start_camera:=true start_yolo:=true

Listens to /camera/image_raw (camera_node), runs YOLO on the newest frame only (it never builds
up a backlog), and publishes:
  /camera/detections   vision_msgs/Detection2DArray, stamped with the IMAGE's time, so the later
                       LiDAR fusion can match each detection to the scan taken at the same moment
  http://<pi>:8082     live view with the boxes drawn (camera_node's plain view stays on 8081);
                       5 fps by default to spare the hotspot, ?fps=N for up to 15

The model is an INT8 RKNN export folder (yolo26n_rknn_model: the RK3588's NPU, numpy decode, no
torch on the Pi) or a normal Ultralytics model (yolo26n.pt: the CPU, for laptops and first tests);
see truck_hw/detectors.py and docs/ORANGE_PI.md. The node starts even if the model fails to load:
it logs the reason and publishes nothing, and nothing else depends on it.
"""
from __future__ import annotations

import json
import os
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import urlsplit

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from truck_hw.detections import Detection, RateMeter, image_to_bgr, stream_fps_limit
from truck_hw.detectors import NPU_CORES, make_detector

VIEW_HTML = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Truck YOLO</title>
<style>
  html, body { margin: 0; height: 100%; background: #05080b; color: #eef7ff;
               font: 14px/1.4 system-ui, sans-serif; }
  img { width: 100vw; height: 100vh; object-fit: contain; display: block; }
  #status { position: fixed; top: 12px; left: 12px; padding: 8px 11px; border-radius: 8px;
            background: #081018cc; border: 1px solid #ffffff24; }
</style></head>
<body>
  <img src="/stream.mjpg?fps=5" alt="Camera with YOLO boxes">
  <div id="status">Connecting...</div>
  <script>
    const status = document.getElementById("status");
    async function refresh() {
      try {
        const s = await fetch("/health", {cache: "no-store"}).then(r => r.json());
        status.textContent = s.model_error ? `Model not loaded: ${s.model_error}`
          : `${s.fps.toFixed(1)} FPS · ${s.last_count} found · ${s.inference_ms.toFixed(0)} ms per frame`;
      } catch (_) { status.textContent = "YOLO viewer unavailable"; }
    }
    setInterval(refresh, 1000); refresh();
  </script>
</body></html>
"""


class _ViewServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address: tuple[str, int], node: 'YoloNode') -> None:
        self.yolo_node = node
        super().__init__(address, _ViewHandler)


class _ViewHandler(BaseHTTPRequestHandler):
    server: _ViewServer

    def do_GET(self) -> None:
        path = urlsplit(self.path).path
        node = self.server.yolo_node
        if path == '/':
            self._send(VIEW_HTML.encode('utf-8'), 'text/html; charset=utf-8')
        elif path == '/health':
            self._send(json.dumps(node.status()).encode('utf-8'), 'application/json')
        elif path == '/stream.mjpg':
            max_fps = stream_fps_limit(urlsplit(self.path).query)   # 5 fps unless ?fps=N (max 15)
            self.send_response(HTTPStatus.OK)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            sequence = -1
            sent = 0.0
            node.add_viewer(+1)                # JPEGs are only drawn and encoded while someone watches
            try:
                while not node.stopping:
                    item = node.wait_for_jpeg(sequence, timeout=2.0)
                    if item is None:
                        continue
                    sequence, jpeg = item
                    now = time.monotonic()
                    if now - sent < 1.0 / max_fps - 0.016:   # same small slack as camera_node
                        continue
                    sent = now
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                     + f'Content-Length: {len(jpeg)}\r\n\r\n'.encode('ascii'))
                    self.wfile.write(jpeg)
                    self.wfile.write(b'\r\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                pass
            finally:
                node.add_viewer(-1)
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def _send(self, payload: bytes, content_type: str) -> None:
        self.send_response(HTTPStatus.OK)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(payload)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(payload)

    def log_message(self, _format: str, *_args: Any) -> None:
        return


def draw_boxes(frame: Any, detections: list[Detection]) -> Any:
    """A copy of the frame with a box and 'label score' over each detection."""
    out = frame.copy()
    for d in detections:
        x1, y1, x2, y2 = d.corners
        cv2.rectangle(out, (x1, y1), (x2, y2), (255, 160, 40), 2)
        text = f'{d.label} {d.score:.2f}'
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
        top = max(0, y1 - th - 8)
        cv2.rectangle(out, (x1, top), (x1 + tw + 8, top + th + 8), (255, 160, 40), -1)
        cv2.putText(out, text, (x1 + 4, top + th + 3), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 2, cv2.LINE_AA)
    return out


class YoloNode(Node):
    """Run YOLO on the newest camera frame and publish the boxes."""

    def __init__(self) -> None:
        super().__init__('yolo_node')
        self.declare_parameter('model', 'yolo26n.pt')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('detections_topic', '/camera/detections')
        self.declare_parameter('imgsz', 640)            # CPU models only; an RKNN export fixes its size
        self.declare_parameter('npu_core', '0')         # RK3588 NPU core: 0, 1, 2, auto, 0_1, 0_1_2
        self.declare_parameter('conf', 0.25)
        self.declare_parameter('classes', [0])          # COCO 0 = person; [-1] = every class
        self.declare_parameter('max_rate', 15.0)        # Hz cap, so YOLO never takes the whole CPU
        self.declare_parameter('enable_web', True)
        self.declare_parameter('web_bind', '0.0.0.0')
        self.declare_parameter('web_port', 8082)

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.model_path = os.path.expanduser(str(p('model')))
        self.imgsz = int(p('imgsz'))
        self.conf = float(p('conf'))
        # ROS parameters cannot be an empty list, so a negative id (or no ids) means "every class"
        classes = [int(c) for c in (p('classes') or [])]
        self.classes = None if not classes or any(c < 0 for c in classes) else classes
        self.max_rate = float(p('max_rate'))
        self.npu_core = str(p('npu_core'))
        if self.npu_core not in NPU_CORES:
            self.get_logger().warn(f'npu_core {self.npu_core!r} unknown, using core 0')
            self.npu_core = '0'

        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._latest: Image | None = None
        self._latest_seq = 0
        self._jpeg: bytes | None = None
        self._jpeg_seq = 0
        self._meter = RateMeter()
        self._inference_ms = 0.0
        self._last_count = 0
        self._model_error: str | None = None
        self._frames_done = 0
        self.viewers = 0

        self.publisher = self.create_publisher(Detection2DArray, str(p('detections_topic')), 10)
        self.create_subscription(Image, str(p('image_topic')), self._on_image, qos_profile_sensor_data)

        self._http = None
        if bool(p('enable_web')):
            try:
                self._http = _ViewServer((str(p('web_bind')), int(p('web_port'))), self)
                threading.Thread(target=self._http.serve_forever, daemon=True).start()
            except OSError as exc:
                self.get_logger().error(f'YOLO viewer disabled, port {p("web_port")} unavailable: {exc}')

        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()
        self.create_timer(10.0, self._log_rate)
        self.get_logger().info(f'YOLO node: model {self.model_path}, imgsz {self.imgsz}, conf {self.conf}, '
                               f'classes {self.classes or "all"}, listening on {p("image_topic")}')

    # --- input: keep only the newest frame
    def _on_image(self, msg: Image) -> None:
        with self._condition:
            self._latest = msg
            self._latest_seq += 1
            self._condition.notify_all()

    @property
    def stopping(self) -> bool:
        return self._stop.is_set()

    # --- worker: load the model once, then detect on each new frame
    def _load_model(self) -> Any:
        try:
            detector = make_detector(self.model_path, self.classes, self.conf, imgsz=self.imgsz,
                                     npu_core=self.npu_core)
            self.get_logger().info(f'YOLO running with {type(detector).__name__}')
            return detector
        except Exception as exc:  # noqa: BLE001 - any failure here must not take the node down
            self._model_error = f'{type(exc).__name__}: {exc}'
            self.get_logger().error(f'Cannot load YOLO model {self.model_path}: {self._model_error}')
            return None

    def _run(self) -> None:
        detect = self._load_model()
        if detect is None:
            return
        done_seq = 0
        min_period = 1.0 / self.max_rate if self.max_rate > 0 else 0.0
        while not self.stopping:
            with self._condition:
                self._condition.wait_for(lambda: self._latest_seq != done_seq or self.stopping, timeout=1.0)
                if self.stopping or self._latest_seq == done_seq or self._latest is None:
                    continue
                msg, done_seq = self._latest, self._latest_seq
            started = time.monotonic()
            try:
                frame = image_to_bgr(msg.height, msg.width, msg.encoding, msg.step, msg.data)
                detections = detect(frame)
            except Exception as exc:  # noqa: BLE001 - one bad frame must not stop detection
                self.get_logger().warn(f'YOLO failed on a frame: {exc}', throttle_duration_sec=5.0)
                continue
            elapsed = time.monotonic() - started
            self.publisher.publish(self._to_message(msg, detections))
            self._publish_view(frame, detections)
            with self._condition:
                self._inference_ms = elapsed * 1000.0
                self._last_count = len(detections)
                self._frames_done += 1
                self._meter.tick()
            if elapsed < min_period:
                self._stop.wait(min_period - elapsed)
        detect.close()

    def _to_message(self, image: Image, detections: list[Detection]) -> Detection2DArray:
        out = Detection2DArray()
        out.header = image.header          # the camera's capture time and frame, not "now"
        for d in detections:
            det = Detection2D()
            det.header = image.header
            det.bbox.center.position.x = d.cx
            det.bbox.center.position.y = d.cy
            det.bbox.size_x = d.w
            det.bbox.size_y = d.h
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = d.label
            hyp.hypothesis.score = d.score
            det.results.append(hyp)
            out.detections.append(det)
        return out

    def _publish_view(self, frame: Any, detections: list[Detection]) -> None:
        if self._http is None or self.viewers <= 0:
            return
        ok, jpeg = cv2.imencode('.jpg', draw_boxes(frame, detections), [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            with self._condition:
                self._jpeg = jpeg.tobytes()
                self._jpeg_seq += 1
                self._condition.notify_all()

    # --- viewer support
    def add_viewer(self, change: int) -> None:
        with self._condition:
            self.viewers += change

    def wait_for_jpeg(self, after: int, *, timeout: float) -> tuple[int, bytes] | None:
        with self._condition:
            self._condition.wait_for(lambda: (self._jpeg_seq != after and self._jpeg is not None)
                                     or self.stopping, timeout=timeout)
            if self._jpeg_seq == after or self._jpeg is None:
                return None
            return self._jpeg_seq, self._jpeg

    def status(self) -> dict[str, Any]:
        with self._condition:
            return {'model': self.model_path, 'model_error': self._model_error,
                    'fps': self._meter.rate, 'inference_ms': self._inference_ms,
                    'last_count': self._last_count, 'frames': self._frames_done}

    def _log_rate(self) -> None:
        s = self.status()
        if s['model_error'] is None:
            self.get_logger().info(f'YOLO {s["fps"]:.1f} FPS, {s["inference_ms"]:.0f} ms per frame, '
                                   f'{s["frames"]} frames, last frame: {s["last_count"]} found')

    def destroy_node(self) -> bool:
        self._stop.set()
        with self._condition:
            self._condition.notify_all()
        if self._http is not None:
            self._http.shutdown()
            self._http.server_close()
        self._worker.join(timeout=3.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = YoloNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
