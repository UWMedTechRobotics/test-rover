"""The two ways yolo_node can run YOLO, behind one call: `detector(frame_bgr) -> [Detection]`.

  RknnDetector        an INT8 RKNN export on the RK3588's NPU (the truck). Needs only
                      rknn-toolkit-lite2 + NumPy + OpenCV: no torch, no Ultralytics.
  UltralyticsDetector a normal .pt / .onnx model on the CPU (a laptop, or a first test on the Pi).

`make_detector(path, ...)` picks one from the model path: an export folder or .rknn file -> NPU.
"""
from __future__ import annotations

import os
from typing import Any, Iterable

import cv2
import numpy as np
import yaml

from truck_hw.detections import Detection, detections_from_head, from_ultralytics, letterbox_geometry

# rknnlite core masks; one core reaches the frame rate we need and leaves two for later models
NPU_CORES = {'auto': 0, '0': 1, '1': 2, '2': 4, '0_1': 3, '0_1_2': 7}


class RknnDetector:
    """YOLO on the NPU: letterbox on the CPU (~1 ms), head on the NPU, numpy decode + NMS."""

    def __init__(self, path: str, classes: Iterable[int] | None, conf: float, iou: float = 0.45,
                 npu_core: str = '0') -> None:
        folder = path if os.path.isdir(path) else os.path.dirname(path)
        rknn_file = path if path.endswith('.rknn') else next(
            (os.path.join(folder, f) for f in sorted(os.listdir(folder)) if f.endswith('.rknn')), None)
        if rknn_file is None:
            raise FileNotFoundError(f'no .rknn file in {folder}')
        meta_file = os.path.join(folder, 'metadata.yaml')
        meta = yaml.safe_load(open(meta_file)) if os.path.exists(meta_file) else {}
        self.names = {int(k): str(v) for k, v in (meta.get('names') or {0: 'person'}).items()}
        self.input_hw = tuple(int(v) for v in meta.get('imgsz', (640, 640)))
        self.classes = None if classes is None else list(classes)
        self.conf, self.iou = conf, iou

        from rknnlite.api import RKNNLite   # here, so a missing runtime only disables this node
        self.rknn = RKNNLite(verbose=False)
        if self.rknn.load_rknn(rknn_file) != 0:
            raise RuntimeError(f'cannot load {rknn_file}')
        if self.rknn.init_runtime(core_mask=NPU_CORES[str(npu_core)]) != 0:
            raise RuntimeError('cannot start the NPU runtime (is librknnrt.so installed?)')
        self._canvas: np.ndarray | None = None   # letterbox buffer; its grey border never changes
        self._geometry: tuple[float, int, int] | None = None
        self._image_hw: tuple[int, int] | None = None

    def letterbox(self, frame: np.ndarray) -> np.ndarray:
        """BGR frame -> RGB model input (1, H, W, 3) uint8, aspect kept, grey (114) border."""
        if frame.shape[:2] != self._image_hw:
            self._image_hw = frame.shape[:2]
            self._geometry = letterbox_geometry(self._image_hw, self.input_hw)
            self._canvas = np.full((1, *self.input_hw, 3), 114, np.uint8)
        scale, pad_x, pad_y = self._geometry
        w, h = round(frame.shape[1] * scale), round(frame.shape[0] * scale)
        resized = cv2.resize(frame, (w, h), interpolation=cv2.INTER_LINEAR)
        self._canvas[0, pad_y:pad_y + h, pad_x:pad_x + w] = resized[:, :, ::-1]   # BGR -> RGB
        return self._canvas

    def __call__(self, frame: np.ndarray) -> list[Detection]:
        outputs = self.rknn.inference(inputs=[self.letterbox(frame)])
        if outputs is None or len(outputs) < 6:
            raise RuntimeError('expected the 6 per-level head outputs of an INT8 export '
                               '(scripts/export_yolo_rknn.sh); an FP16 export is not supported')
        return detections_from_head(outputs, self.input_hw, frame.shape[:2], self.names,
                                    self.classes, self.conf, self.iou)

    def close(self) -> None:
        self.rknn.release()


class UltralyticsDetector:
    """Any Ultralytics model on the CPU. Simple and slow: for laptops and first tests."""

    def __init__(self, path: str, classes: Iterable[int] | None, conf: float, imgsz: int = 640) -> None:
        from ultralytics import YOLO   # here, so a missing install only disables this node
        self.model = YOLO(path, task='detect')
        self.classes = None if classes is None else list(classes)
        self.conf, self.imgsz = conf, imgsz

    def __call__(self, frame: np.ndarray) -> list[Detection]:
        result = self.model.predict(frame, imgsz=self.imgsz, conf=self.conf, classes=self.classes,
                                    verbose=False)[0]
        return from_ultralytics(result, self.classes, self.conf)

    def close(self) -> None:
        pass


def make_detector(path: str, classes: Iterable[int] | None, conf: float, *, imgsz: int = 640,
                  npu_core: str = '0') -> Any:
    """RKNN export (folder or .rknn) -> NPU; anything else -> Ultralytics on the CPU."""
    if path.endswith('.rknn') or (os.path.isdir(path) and any(f.endswith('.rknn') for f in os.listdir(path))):
        return RknnDetector(path, classes, conf, npu_core=npu_core)
    return UltralyticsDetector(path, classes, conf, imgsz)
