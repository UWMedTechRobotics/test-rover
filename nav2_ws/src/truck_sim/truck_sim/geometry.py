"""Map file, truck outline and truck-to-obstacle clearance. Pure Python (no ROS).

Clearance is measured from the simulator's ground-truth pose against the obstacle geometry in
the world config, so it is independent of what the LiDAR or costmaps believe.
"""
import math
import os

import numpy as np


def write_arena_map(area, out_dir, name='arena'):
    """Bounded free-space map (P5 PGM + map_server YAML). Returns the YAML path.

    `area` is the operator's planning area (config/planning_area.yaml: x, y, resolution in the
    map frame = the truck's start pose). It is NOT derived from the simulated world: interior
    free, a 1-cell occupied border (a geofence), no obstacles.
    """
    (x0, x1), (y0, y1), res = area['x'], area['y'], float(area['resolution'])
    width, height = int(round((x1 - x0) / res)), int(round((y1 - y0) / res))
    grid = np.full((height, width), 254, dtype=np.uint8)  # free
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 0  # occupied border
    pgm = os.path.join(out_dir, f'{name}.pgm')
    with open(pgm, 'wb') as stream:
        stream.write(f'P5\n{width} {height}\n255\n'.encode())
        stream.write(grid.tobytes())  # PGM rows run top (max y) to bottom; uniform here
    yaml_path = os.path.join(out_dir, f'{name}.yaml')
    with open(yaml_path, 'w') as stream:
        stream.write(f'image: {pgm}\nmode: trinary\nresolution: {res}\n'
                     f'origin: [{x0}, {y0}, 0.0]\nnegate: 0\n'
                     f'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return yaml_path


def inside_arena(area, x, y, margin=0.0):
    (x0, x1), (y0, y1) = area['x'], area['y']
    return x0 + margin <= x <= x1 - margin and y0 + margin <= y <= y1 - margin


def truck_outline(cfg):
    """Truck rectangle in base_link (body + wheels, straight ahead): (x_min, x_max, half_width)."""
    body, wheels = cfg['body'], cfg['wheels']
    r = wheels['radius']
    x_min = min(-body['rear_overhang'], -r)
    x_max = max(-body['rear_overhang'] + body['length'], wheels['wheelbase'] + r)
    half_width = max(body['width'] / 2, wheels['track_width'] / 2 + wheels['width'] / 2)
    return x_min, x_max, half_width


def footprint_polygon(cfg, padding=0.0):
    x_min, x_max, hw = truck_outline(cfg)
    return [[x_min - padding, -hw - padding], [x_max + padding, -hw - padding],
            [x_max + padding, hw + padding], [x_min - padding, hw + padding]]


def _rect(cx, cy, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]
    return np.array([[cx + c * x - s * y, cy + s * x + c * y] for x, y in corners])


def truck_polygon(cfg, x, y, yaw):
    x_min, x_max, hw = truck_outline(cfg)
    centre = (x_min + x_max) / 2
    c, s = math.cos(yaw), math.sin(yaw)
    return _rect(x + c * centre, y + s * centre, yaw, x_max - x_min, 2 * hw)


def obstacle_shapes(world_cfg):
    """[(name, 'poly', Nx2 array) | (name, 'circle', (cx, cy, r))] at ground level."""
    shapes = []
    for ob in world_cfg.get('obstacles', []):
        if ob['type'] == 'box':
            sx, sy, _ = ob['size']
            shapes.append((ob['name'], 'poly',
                           _rect(ob['x'], ob['y'], math.radians(ob.get('yaw_deg', 0.0)), sx, sy)))
        elif ob['type'] == 'cone':
            shapes.append((ob['name'], 'circle', (ob['x'], ob['y'], ob['radius'])))
    return shapes


def _segment_distance(p, a, b):
    ab, ap = b - a, p - a
    t = np.clip(np.dot(ap, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(ap - t * ab))


def _point_in_convex(p, poly):
    sign = None
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(cross) < 1e-12:
            continue
        if sign is None:
            sign = cross > 0
        elif (cross > 0) != sign:
            return False
    return True


def _polygons_overlap(p, q):
    for poly in (p, q):
        for i in range(len(poly)):
            edge = poly[(i + 1) % len(poly)] - poly[i]
            axis = np.array([-edge[1], edge[0]])
            a, b = p @ axis, q @ axis
            if a.max() < b.min() or b.max() < a.min():
                return False
    return True


def polygon_distance(p, q):
    """Distance between convex polygons; 0 when they touch or overlap."""
    if _polygons_overlap(p, q):
        return 0.0
    return min(min(_segment_distance(v, poly[i], poly[(i + 1) % len(poly)])
                   for i in range(len(poly)) for v in other)
               for poly, other in ((p, q), (q, p)))


def circle_distance(poly, cx, cy, r):
    centre = np.array([cx, cy])
    if _point_in_convex(centre, poly):
        return 0.0
    d = min(_segment_distance(centre, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))
    return max(0.0, d - r)


def clearance(cfg, world_cfg, x, y, yaw):
    """(smallest truck-to-obstacle gap in metres, obstacle name). 0 means contact."""
    truck = truck_polygon(cfg, x, y, yaw)
    best = (math.inf, None)
    for name, kind, shape in obstacle_shapes(world_cfg):
        d = polygon_distance(truck, shape) if kind == 'poly' else circle_distance(truck, *shape)
        best = min(best, (d, name), key=lambda item: item[0])
    return best
