"""People from LiDAR + camera, with no ROS imports so CI can test it (people_tracker.py is the node).

    LiDAR obstacle points --cluster--> blobs --project into the image--> inside a YOLO "person" box?
        yes: a person observation (position from the LiDAR, label and score from the camera)
    tracker: a constant-velocity (alpha-beta) filter per person; IDs stay while the LiDAR still
        sees the blob, even when the camera loses the person (turned away, out of view, YOLO miss).

Only the camera can START a track, so walls, chairs and boxes never cost tracker time, and with no
person in view and no track alive the node does nothing per scan but publish an empty list.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

_FORWARD = np.array([(1, 0), (1, 1), (0, 1), (-1, 1)])   # half of the 8 neighbours: each pair once


def cluster_labels(xy: np.ndarray, cell: float = 0.2) -> np.ndarray:
    """One cluster id per point: points in 8-connected `cell` grid cells share an id (0..k-1).

    A 0.2 m cell joins two legs (often 0.1-0.3 m apart) into one blob. Vectorised: label
    propagation over the occupied cells with pointer jumping, a few passes for blobs this small.
    """
    if len(xy) == 0:
        return np.zeros(0, dtype=np.int64)
    c = np.floor(xy / cell).astype(np.int64) + (1 << 20)
    keys, inverse = np.unique((c[:, 0] << 21) | c[:, 1], return_inverse=True)
    inverse = inverse.ravel()
    cells = np.stack([keys >> 21, keys & 0x1FFFFF], axis=1)
    pairs = []
    for d in _FORWARD:
        nb = cells + d
        nk = (nb[:, 0] << 21) | nb[:, 1]
        j = np.clip(np.searchsorted(keys, nk), 0, len(keys) - 1)
        hit = keys[j] == nk
        pairs.append(np.stack([np.nonzero(hit)[0], j[hit]], axis=1))
    a, b = np.concatenate(pairs).T
    label = np.arange(len(keys))
    while True:
        low = np.minimum(label[a], label[b])
        new = label.copy()
        np.minimum.at(new, a, low)
        np.minimum.at(new, b, low)
        new = new[new]                       # pointer jumping: follow each label to its root
        if np.array_equal(new, label):
            break
        label = new
    return np.unique(label, return_inverse=True)[1].ravel()[inverse]


def project(points: np.ndarray, k: tuple, dist=()) -> tuple[np.ndarray, np.ndarray]:
    """Camera-optical-frame points (z forward) -> pixels (N x 2) and a mask of points in front.

    k = (fx, fy, cx, cy); dist = plumb_bob (k1, k2, p1, p2, k3), as in sensor_msgs/CameraInfo.
    Distorting a 3D point is closed-form (no iterations), so the wide-angle lens costs nothing.
    """
    z = points[:, 2]
    front = z > 0.1
    zs = np.where(front, z, 1.0)
    x, y = points[:, 0] / zs, points[:, 1] / zs
    d = tuple(dist) + (0.0,) * (5 - len(dist))
    if any(d):
        k1, k2, p1, p2, k3 = d[:5]
        r2 = x * x + y * y
        radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
        x, y = (x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
                y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y)
    fx, fy, cx, cy = k
    return np.stack([fx * x + cx, fy * y + cy], axis=1), front


def camera_info_yaml(text: str):
    """ROS camera_info YAML (camera_calibration's format) -> ((fx, fy, cx, cy), distortion)."""
    import yaml
    d = yaml.safe_load(text)
    k = d['camera_matrix']['data']
    return (float(k[0]), float(k[4]), float(k[2]), float(k[5])), tuple(
        float(v) for v in (d.get('distortion_coefficients') or {}).get('data', [])[:5])


@dataclass
class Box:
    """A person box in pixels (centre, size) with YOLO's score."""
    cx: float
    cy: float
    w: float
    h: float
    score: float


@dataclass
class Observation:
    xy: np.ndarray                           # ground-plane centre, in the tracking frame
    r: float                                 # rough footprint radius, m
    conf: float = 0.0                        # camera score; 0 = LiDAR-only blob


def blobs(xy: np.ndarray, labels: np.ndarray, max_size: float = 1.0,
          min_points: int = 4) -> list[tuple[np.ndarray, np.ndarray, float]]:
    """Person-sized clusters: (point indices, centre, radius). Walls and cars are too big."""
    out = []
    order = np.argsort(labels, kind='stable')
    starts = np.flatnonzero(np.r_[True, np.diff(labels[order]) != 0])
    for idx in np.split(order, starts[1:]):
        if len(idx) < min_points:
            continue
        p = xy[idx]
        lo, hi = p.min(axis=0), p.max(axis=0)
        if np.max(hi - lo) > max_size:
            continue
        out.append((idx, (lo + hi) / 2, float(max(0.15, np.max(hi - lo) / 2))))
    return out


def fuse(blob_list, uv: np.ndarray, front: np.ndarray, ranges: np.ndarray, boxes: list[Box],
         min_fraction: float = 0.5) -> list[tuple[int, float]]:
    """Pair blobs with person boxes: [(blob index, score)], at most one blob per box.

    A blob belongs to the box holding most of its points (at least `min_fraction`). A box over
    several blobs (the person, and a chair behind them) keeps the nearest one: whatever is nearer
    than the person would hide them from the camera.
    """
    if not boxes or not blob_list:
        return []
    lo = np.array([[b.cx - b.w / 2, b.cy - b.h / 2] for b in boxes])
    hi = np.array([[b.cx + b.w / 2, b.cy + b.h / 2] for b in boxes])
    best = {}
    for i, (idx, _, _) in enumerate(blob_list):
        p, ok = uv[idx], front[idx]
        inside = ok[:, None] & np.all((p[:, None] >= lo) & (p[:, None] <= hi), axis=2)
        frac = inside.mean(axis=0)
        j = int(np.argmax(frac))
        if frac[j] >= min_fraction:
            rng = float(np.median(ranges[idx]))
            if j not in best or rng < best[j][1] - 1e-9:
                best[j] = (i, rng)
    return [(i, boxes[j].score) for j, (i, _) in sorted(best.items())]


def observations(points: np.ndarray, cam, world, k, dist, boxes: list[Box] | None,
                 cell: float = 0.2, max_size: float = 1.0):
    """LiDAR obstacle points (sensor frame, N x 3) -> (people, other blobs) as Observations in
    the tracking frame. cam, world: (R 3x3, t 3) from the sensor frame to the camera's optical
    frame and to the tracking frame. No boxes (or no camera model): every blob is "other"."""
    w = (points @ world[0].T + world[1])[:, :2]
    found = blobs(w, cluster_labels(w, cell), max_size)
    matched = {}
    if boxes and k is not None and cam is not None:
        uv, front = project(points @ cam[0].T + cam[1], k, dist)
        matched = dict(fuse(found, uv, front, np.linalg.norm(points, axis=1), boxes))
    people = [Observation(c, r, matched[i]) for i, (_, c, r) in enumerate(found) if i in matched]
    others = [Observation(c, r) for i, (_, c, r) in enumerate(found) if i not in matched]
    return people, others


@dataclass
class Track:
    id: int
    xy: np.ndarray
    v: np.ndarray = field(default_factory=lambda: np.zeros(2))
    t: float = 0.0                           # last update (s)
    conf: float = 0.0
    r: float = 0.25

    def as_dict(self) -> dict:
        return dict(id=self.id, x=round(float(self.xy[0]), 3), y=round(float(self.xy[1]), 3),
                    vx=round(float(self.v[0]), 3), vy=round(float(self.v[1]), 3),
                    conf=round(self.conf, 2), r=round(self.r, 2))


class Tracker:
    """Alpha-beta filter per person with greedy nearest-neighbour association.

    Camera-confirmed observations are matched first and may start tracks; LiDAR-only blobs only
    keep existing tracks alive, with a confidence that halves every `half_life` seconds.
    """

    def __init__(self, gate=0.7, max_age=1.0, alpha=0.6, beta=0.25, max_speed=2.5,
                 half_life=3.0, min_conf=0.15):
        self.gate, self.max_age, self.alpha, self.beta = gate, max_age, alpha, beta
        self.max_speed, self.half_life, self.min_conf = max_speed, half_life, min_conf
        self.tracks: list[Track] = []
        self._next = 1

    def update(self, t: float, people: list[Observation], others: list[Observation]) -> list[Track]:
        free = list(self.tracks)
        for obs_list, may_start in ((people, True), (others, False)):
            if not free and not may_start:
                break
            pairs = sorted((float(np.linalg.norm(self._predict(tr, t) - o.xy)), ti, oi)
                           for ti, tr in enumerate(free) for oi, o in enumerate(obs_list))
            used_t, used_o = set(), set()
            for d, ti, oi in pairs:
                if d > self.gate or ti in used_t or oi in used_o:
                    continue
                used_t.add(ti)
                used_o.add(oi)
                self._correct(free[ti], obs_list[oi], t)
            if may_start:
                for oi, o in enumerate(obs_list):
                    if oi not in used_o:
                        self.tracks.append(Track(self._next, o.xy.astype(float), t=t, conf=o.conf, r=o.r))
                        self._next += 1
            free = [tr for ti, tr in enumerate(free) if ti not in used_t]
        self.tracks = [tr for tr in self.tracks
                       if t - tr.t <= self.max_age and tr.conf >= self.min_conf]
        return self.tracks

    def _predict(self, tr: Track, t: float) -> np.ndarray:
        return tr.xy + tr.v * (t - tr.t)

    def _correct(self, tr: Track, o: Observation, t: float) -> None:
        dt = t - tr.t
        if dt <= 0:
            return
        pred = self._predict(tr, t)
        res = o.xy - pred
        tr.xy = pred + self.alpha * res
        tr.v = tr.v + (self.beta / dt) * res
        speed = float(np.linalg.norm(tr.v))
        if speed > self.max_speed:
            tr.v *= self.max_speed / speed
        tr.conf = (max(o.conf, 0.5 * tr.conf + 0.5 * o.conf) if o.conf > 0
                   else tr.conf * 0.5 ** (dt / self.half_life))
        tr.r = 0.7 * tr.r + 0.3 * o.r
        tr.t = t
