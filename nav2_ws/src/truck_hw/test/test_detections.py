"""YOLO helpers (truck_hw.detections): plain Python + numpy, so these run in CI."""
from array import array
from types import SimpleNamespace

import numpy as np
import pytest

from truck_hw.detections import (Detection, RateMeter, from_ultralytics, image_to_bgr,
                                 stream_fps_limit)


def _image_bytes(pixels, pad=0):
    """Rows of `pixels` with `pad` junk bytes at the end of each row (like a padded ROS image)."""
    rows = [bytes(row.tobytes()) + b'\xee' * pad for row in pixels]
    return b''.join(rows), pixels.shape[1] * pixels.shape[2] + pad


def test_bgr8_comes_back_unchanged():
    pixels = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    data, step = _image_bytes(pixels)
    assert np.array_equal(image_to_bgr(2, 3, 'bgr8', step, array('B', data)), pixels)


def test_padded_rows_are_cropped():
    pixels = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    data, step = _image_bytes(pixels, pad=5)
    assert np.array_equal(image_to_bgr(2, 3, 'bgr8', step, data), pixels)


def test_rgb8_is_turned_into_bgr():
    rgb = np.array([[[10, 20, 30]]], dtype=np.uint8)
    out = image_to_bgr(1, 1, 'rgb8', 3, rgb.tobytes())
    assert out.tolist() == [[[30, 20, 10]]]


def test_mono8_becomes_three_equal_channels():
    out = image_to_bgr(1, 2, 'mono8', 2, bytes([7, 9]))
    assert out.tolist() == [[[7, 7, 7], [9, 9, 9]]]


def test_bad_images_are_refused():
    with pytest.raises(ValueError):
        image_to_bgr(1, 1, 'yuv422', 2, bytes(2))
    with pytest.raises(ValueError):
        image_to_bgr(2, 2, 'bgr8', 6, bytes(6))  # one row of data for two rows


def _result(boxes, names=None):
    """A stand-in for an Ultralytics Results: boxes = [(cx, cy, w, h, score, class_id), ...]."""
    if not boxes:
        return SimpleNamespace(boxes=[], names=names or {})
    arr = np.array(boxes, dtype=float)
    return SimpleNamespace(boxes=_Boxes(arr), names=names or {0: 'person', 56: 'chair'})


class _Boxes:
    def __init__(self, arr):
        self.xywh, self.conf, self.cls = arr[:, :4], arr[:, 4], arr[:, 5]
        self._n = len(arr)

    def __len__(self):
        return self._n


def test_only_wanted_classes_are_kept_highest_score_first():
    result = _result([(100, 50, 20, 40, 0.6, 0), (10, 10, 5, 5, 0.9, 56), (200, 80, 30, 60, 0.95, 0)])
    found = from_ultralytics(result, classes=[0])
    assert [d.label for d in found] == ['person', 'person']
    assert [d.score for d in found] == [0.95, 0.6]
    assert found[0] == Detection(0, 'person', 0.95, 200.0, 80.0, 30.0, 60.0)


def test_all_classes_when_none_given_and_low_scores_dropped():
    result = _result([(100, 50, 20, 40, 0.2, 0), (10, 10, 5, 5, 0.9, 56)])
    found = from_ultralytics(result, classes=None, min_score=0.25)
    assert [(d.label, d.class_id) for d in found] == [('chair', 56)]


def test_no_boxes_gives_an_empty_list():
    assert from_ultralytics(_result([])) == []


def test_corners_are_whole_pixels():
    assert Detection(0, 'person', 0.9, 100.0, 50.0, 20.0, 40.0).corners == (90, 30, 110, 70)


def test_rate_meter_measures_frames_per_second():
    now = [0.0]
    meter = RateMeter(window_s=2.0, clock=lambda: now[0])
    assert meter.rate == 0.0
    for _ in range(11):          # 11 frames, 0.1 s apart -> 10 FPS
        meter.tick()
        now[0] += 0.1
    assert meter.rate == pytest.approx(10.0)
    now[0] += 5.0                # old frames fall out of the window
    meter.tick()
    assert meter.rate == 0.0


def test_viewer_stream_is_capped_to_spare_the_hotspot():
    assert stream_fps_limit('') == 5.0                  # default when no ?fps=
    assert stream_fps_limit('fps=10') == 10.0
    assert stream_fps_limit('fps=60') == 15.0           # never above the YOLO rate cap
    assert stream_fps_limit('fps=0.2') == 1.0
    assert stream_fps_limit('fps=abc') == 5.0


# --- NPU head decode (RknnDetector)

from truck_hw.detections import decode_head, detections_from_head, letterbox_geometry, nms  # noqa: E402


def _head(input_hw=(384, 640), nc=2, cells=()):
    """Per-level head outputs, all scores very low except `cells`: (stride, row, col, class, ltrb)."""
    outs = []
    for stride in (8, 16, 32):
        h, w = input_hw[0] // stride, input_hw[1] // stride
        box, cls = np.ones((1, 4, h, w), np.float16), np.full((1, nc, h, w), -10.0, np.float16)
        for s, row, col, c, ltrb in cells:
            if s == stride:
                cls[0, c, row, col] = 3.0          # sigmoid(3) = 0.95
                box[0, :, row, col] = ltrb
        outs += [cls, box]                         # order must not matter
    return outs


def test_letterbox_geometry_720p_into_384x640():
    assert letterbox_geometry((720, 1280), (384, 640)) == (0.5, 0, 12)
    assert letterbox_geometry((480, 640), (640, 640)) == (1.0, 0, 80)


def test_decode_places_a_box_from_its_cell():
    boxes, scores, ids = decode_head(_head(cells=[(16, 10, 20, 0, (2, 3, 2, 3))]), (384, 640), [0], 0.25)
    # cell centre (20.5, 10.5) strides of 16 -> x 18.5..22.5, y 7.5..13.5
    assert boxes.tolist() == [[296.0, 120.0, 360.0, 216.0]]
    assert scores[0] == pytest.approx(0.9526, abs=1e-3) and ids.tolist() == [0]


def test_decode_keeps_only_wanted_classes():
    head = _head(cells=[(8, 1, 1, 1, (1, 1, 1, 1))])
    assert len(decode_head(head, (384, 640), [0], 0.25)[0]) == 0
    assert len(decode_head(head, (384, 640), None, 0.25)[0]) == 1


def test_nms_drops_overlaps_of_the_same_class_only():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [0, 0, 10, 10], [50, 50, 60, 60]], float)
    keep = nms(boxes, np.array([0.9, 0.8, 0.7, 0.6]), np.array([0, 0, 1, 0]))
    assert keep.tolist() == [0, 2, 3]


def test_detections_come_back_in_camera_pixels():
    head = _head(cells=[(16, 10, 20, 0, (2, 3, 2, 3)), (16, 10, 20, 1, (2, 3, 2, 3))])
    found = detections_from_head(head, (384, 640), (720, 1280), {0: 'person'}, [0], 0.25)
    assert len(found) == 1 and found[0].label == 'person'
    # input box 296..360 x 120..216 -> minus the 12 px top border, times 2
    assert (found[0].cx, found[0].cy, found[0].w, found[0].h) == (656.0, 312.0, 128.0, 192.0)
