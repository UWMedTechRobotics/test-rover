"""YOLO detection helpers with no ROS or OpenCV imports, so CI can test them.

yolo_node.py uses these to turn a ROS image into a numpy frame, a YOLO result into a list of
detections, and to measure how many frames per second it manages.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any, Iterable

import numpy as np

# Channels per pixel for the encodings the camera node can publish
_CHANNELS = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4, 'mono8': 1}


def image_to_bgr(height: int, width: int, encoding: str, step: int, data: Any) -> np.ndarray:
    """A sensor_msgs/Image's fields -> an HxWx3 BGR uint8 array (what YOLO expects).

    `data` can be bytes, array('B') or a list. Rows may be padded (step > width * channels).
    """
    if encoding not in _CHANNELS:
        raise ValueError(f'unsupported image encoding {encoding!r}')
    channels = _CHANNELS[encoding]
    raw = np.frombuffer(bytes(data) if isinstance(data, list) else data, dtype=np.uint8)
    if raw.size < height * step:
        raise ValueError(f'image data too short: {raw.size} bytes for {height} rows of {step}')
    rows = raw[:height * step].reshape(height, step)[:, :width * channels]
    pixels = rows.reshape(height, width, channels)
    if encoding == 'bgr8':
        return pixels
    if encoding == 'rgb8':
        return pixels[:, :, ::-1]
    if encoding == 'bgra8':
        return pixels[:, :, :3]
    if encoding == 'rgba8':
        return pixels[:, :, 2::-1]
    return np.repeat(pixels, 3, axis=2)  # mono8


@dataclass
class Detection:
    """One box, in pixels of the image it came from."""
    class_id: int
    label: str
    score: float
    cx: float
    cy: float
    w: float
    h: float

    @property
    def corners(self) -> tuple[int, int, int, int]:
        """(x1, y1, x2, y2) rounded to whole pixels, for drawing."""
        return (int(round(self.cx - self.w / 2)), int(round(self.cy - self.h / 2)),
                int(round(self.cx + self.w / 2)), int(round(self.cy + self.h / 2)))


def _as_numpy(value: Any) -> np.ndarray:
    """Ultralytics gives torch tensors (or numpy for some backends); both -> numpy."""
    if hasattr(value, 'cpu'):
        value = value.cpu()
    if hasattr(value, 'numpy'):
        value = value.numpy()
    return np.asarray(value, dtype=float)


def from_ultralytics(result: Any, classes: Iterable[int] | None = None,
                     min_score: float = 0.0) -> list[Detection]:
    """One Ultralytics `Results` object -> detections, keeping only `classes` (all if None)
    with a score of at least `min_score`, highest score first."""
    boxes = result.boxes
    if boxes is None or len(boxes) == 0:
        return []
    xywh = _as_numpy(boxes.xywh).reshape(-1, 4)
    scores = _as_numpy(boxes.conf).reshape(-1)
    ids = _as_numpy(boxes.cls).reshape(-1).astype(int)
    names = getattr(result, 'names', None) or {}
    wanted = None if classes is None else {int(c) for c in classes}
    found = []
    for (cx, cy, w, h), score, class_id in zip(xywh, scores, ids):
        if wanted is not None and class_id not in wanted:
            continue
        if score < min_score:
            continue
        found.append(Detection(int(class_id), str(names.get(int(class_id), class_id)), float(score),
                               float(cx), float(cy), float(w), float(h)))
    return sorted(found, key=lambda d: d.score, reverse=True)


class RateMeter:
    """Frames per second over a sliding window (default 2 s)."""

    def __init__(self, window_s: float = 2.0, clock=time.monotonic) -> None:
        self.window_s = window_s
        self._clock = clock
        self._times: list[float] = []

    def tick(self) -> None:
        now = self._clock()
        self._times.append(now)
        cutoff = now - self.window_s
        while self._times and self._times[0] < cutoff:
            self._times.pop(0)

    @property
    def rate(self) -> float:
        if len(self._times) < 2:
            return 0.0
        span = self._times[-1] - self._times[0]
        return (len(self._times) - 1) / span if span > 0 else 0.0


def stream_fps_limit(query: str, default: float = 5.0, maximum: float = 15.0) -> float:
    """The ?fps= cap of a viewer stream request, clamped to 1..maximum; `default` when absent.

    The truck's 2.4 GHz hotspot cannot carry full-rate 720p JPEGs next to the drive page's
    heartbeat (camera_node caps its stream the same way), so the YOLO view is capped by default.
    """
    from urllib.parse import parse_qs
    values = parse_qs(query).get('fps')
    if not values:
        return default
    try:
        fps = float(values[0])
    except ValueError:
        return default
    return min(max(fps, 1.0), maximum)


# --- NPU (RKNN) decode: plain numpy, so the Pi needs neither torch nor Ultralytics at run time.
#
# An INT8 RKNN export (`yolo export format=rknn quantize=8`, see scripts/export_yolo_rknn.sh) stops
# the NPU graph at the detect head's per-level convolutions, because one INT8 scale cannot hold
# both pixel coordinates and 0..1 scores. For each stride (8, 16, 32) the NPU returns
#   box (1, 4, H, W): distances left, top, right, bottom from the cell centre, in strides
#   cls (1, nc, H, W): class logits
# This is the decode Ultralytics writes to tail.onnx for YOLO26 (no DFL), done here only for the
# wanted classes and only for cells above the score threshold.

def letterbox_geometry(src_hw: tuple[int, int], dst_hw: tuple[int, int]) -> tuple[float, int, int]:
    """Scale and (left, top) padding that fit an image of `src_hw` into `dst_hw`, aspect kept."""
    scale = min(dst_hw[0] / src_hw[0], dst_hw[1] / src_hw[1])
    new_h, new_w = round(src_hw[0] * scale), round(src_hw[1] * scale)
    return scale, (dst_hw[1] - new_w) // 2, (dst_hw[0] - new_h) // 2


def decode_head(outputs: Iterable[np.ndarray], input_hw: tuple[int, int], classes: Iterable[int] | None,
                conf: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Per-level head outputs -> (boxes Nx4 x1y1x2y2 in input pixels, scores N, class ids N).

    The order of `outputs` does not matter: a 4-channel tensor is a box map, any other is a class
    map, and the grid size gives the stride.
    """
    levels: dict[int, dict[str, np.ndarray]] = {}
    for out in outputs:
        out = np.asarray(out)
        out = out.reshape(out.shape[-3:])                    # drop the batch axis
        kind = 'box' if out.shape[0] == 4 else 'cls'
        levels.setdefault(out.shape[1], {})[kind] = out
    logit = np.log(conf / (1.0 - conf))                       # sigmoid(x) > conf  <=>  x > logit
    boxes, scores, ids = [], [], []
    for h, level in levels.items():
        box, cls = level['box'], level['cls']
        stride = input_hw[0] / h
        wanted = range(cls.shape[0]) if classes is None else [c for c in classes if c < cls.shape[0]]
        for c in wanted:
            ys, xs = np.nonzero(cls[c] > logit)
            if not len(ys):
                continue
            l, t, r, b = (box[:, ys, xs].astype(np.float32))
            cx, cy = xs + 0.5, ys + 0.5
            boxes.append(np.stack([cx - l, cy - t, cx + r, cy + b], axis=1) * stride)
            scores.append(1.0 / (1.0 + np.exp(-cls[c, ys, xs].astype(np.float32))))
            ids.append(np.full(len(ys), c))
    if not boxes:
        return np.zeros((0, 4), np.float32), np.zeros(0, np.float32), np.zeros(0, int)
    return np.concatenate(boxes), np.concatenate(scores), np.concatenate(ids)


def nms(boxes: np.ndarray, scores: np.ndarray, ids: np.ndarray, iou: float = 0.45) -> np.ndarray:
    """Indices of the boxes kept by per-class non-maximum suppression, highest score first."""
    order = np.argsort(-scores)
    keep: list[int] = []
    area = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    while len(order):
        i, rest = order[0], order[1:]
        keep.append(int(i))
        x1 = np.maximum(boxes[i, 0], boxes[rest, 0])
        y1 = np.maximum(boxes[i, 1], boxes[rest, 1])
        x2 = np.minimum(boxes[i, 2], boxes[rest, 2])
        y2 = np.minimum(boxes[i, 3], boxes[rest, 3])
        inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
        overlap = inter / (area[i] + area[rest] - inter + 1e-9)
        order = rest[(overlap <= iou) | (ids[rest] != ids[i])]
    return np.array(keep, dtype=int)


def detections_from_head(outputs: Iterable[np.ndarray], input_hw: tuple[int, int],
                         image_hw: tuple[int, int], names: dict[int, str],
                         classes: Iterable[int] | None, conf: float, iou: float = 0.45,
                         max_det: int = 50) -> list[Detection]:
    """Head outputs of one letterboxed frame -> detections in the ORIGINAL image's pixels."""
    boxes, scores, ids = decode_head(outputs, input_hw, classes, conf)
    keep = nms(boxes, scores, ids, iou)[:max_det]
    scale, pad_x, pad_y = letterbox_geometry(image_hw, input_hw)
    found = []
    for i in keep:
        x1, y1, x2, y2 = boxes[i]
        x1, x2 = (np.clip([x1, x2], pad_x, input_hw[1] - pad_x) - pad_x) / scale
        y1, y2 = (np.clip([y1, y2], pad_y, input_hw[0] - pad_y) - pad_y) / scale
        c = int(ids[i])
        found.append(Detection(c, str(names.get(c, c)), float(scores[i]), float(x1 + x2) / 2,
                               float(y1 + y2) / 2, float(x2 - x1), float(y2 - y1)))
    return found
