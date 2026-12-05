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
