"""Load truck.yaml, apply launch overrides and derive values shared by several nodes.

Pure Python (no ROS), so the launch file, the cloud filter and the tests agree on one source.
"""
import copy
import math

import numpy as np
import yaml


def load_config(path, *, full_res=False, payload_mass=None, lidar_pitch_deg=None,
                lidar_imu=None):
    """Return the truck config with launch overrides applied.

    `lidar.samples` is replaced by `lidar.samples_full_res` when full_res is true.
    """
    with open(path) as stream:
        cfg = yaml.safe_load(stream)
    cfg = copy.deepcopy(cfg)
    if full_res:
        cfg['lidar']['samples'] = list(cfg['lidar']['samples_full_res'])
    if payload_mass is not None:
        cfg['payload']['total_mass'] = float(payload_mass)
    if lidar_pitch_deg is not None:
        cfg['lidar']['mount']['pitch_deg'] = float(lidar_pitch_deg)
    if lidar_imu is not None:
        cfg['lidar_imu']['enabled'] = bool(lidar_imu)
    return cfg


def scaled_min_points(full_res_min, cfg):
    """Point-count threshold given for samples_full_res, scaled to the rays actually used."""
    rays = cfg['lidar']['samples'][0] * cfg['lidar']['samples'][1]
    full = cfg['lidar']['samples_full_res'][0] * cfg['lidar']['samples_full_res'][1]
    return max(1, round(full_res_min * rays / full))


def _bridge(ros, gz, ros_type, gz_type):
    return {'ros_topic_name': ros, 'gz_topic_name': gz, 'ros_type_name': ros_type,
            'gz_type_name': gz_type, 'direction': 'GZ_TO_ROS', 'qos_profile': 'SENSOR_DATA'}


LOCALIZATION_MODES = ('ground_truth', 'sensors')
BNO055_SIM_IMU = '/bno055/imu_sim'
BNO055_SIM_MAG = '/bno055/mag_sim'


def bridge_entries(cfg, static_entries):
    """Static bridge entries plus the IMU/magnetometer ones, whose ROS topics come from cfg.

    Gazebo topic names must match urdf/truck.urdf.xacro.
    """
    # The BNO055 goes to internal *_sim topics; bno055_conditioner adds its error model and
    # publishes bno055.imu_topic / mag_topic.
    entries = list(static_entries) + [
        _bridge(BNO055_SIM_IMU, '/truck/bno055/imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
        _bridge(BNO055_SIM_MAG, '/truck/bno055/mag', 'sensor_msgs/msg/MagneticField',
                'gz.msgs.Magnetometer'),
    ]
    if cfg['lidar_imu']['enabled']:
        entries.append(_bridge(cfg['lidar_imu']['topic'], '/truck/lidar_imu',
                               'sensor_msgs/msg/Imu', 'gz.msgs.IMU'))
    return entries


def rotation_from_rpy(roll, pitch, yaw):
    """URDF/REP 103 fixed-axis roll-pitch-yaw (radians) -> 3x3 rotation matrix."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def lidar_mount(cfg):
    """(translation, rotation) of lidar_link in base_link."""
    m = cfg['lidar']['mount']
    translation = np.array([m['x'], m['y'], m['z']], dtype=float)
    rotation = rotation_from_rpy(math.radians(m['roll_deg']), math.radians(m['pitch_deg']),
                                 math.radians(m['yaw_deg']))
    return translation, rotation


def self_filter_box(cfg):
    """Crop box (min, max) in base_link that contains the whole truck.

    Uses self_filter.box_min/box_max when given, otherwise body + wheels (front wheels swept
    through the full steering range) + LiDAR box, grown by margin + 3 x lidar.noise_stddev
    (range noise pushes self-hits outward along the ray).
    """
    sf = cfg['self_filter']
    if sf.get('box_min') is not None and sf.get('box_max') is not None:
        return np.array(sf['box_min'], dtype=float), np.array(sf['box_max'], dtype=float)
    body, wheels = cfg['body'], cfg['wheels']
    x_rear = -body['rear_overhang']
    r = wheels['radius']
    steer = math.radians(cfg['steering']['max_angle_deg'])
    half_wheel_span = wheels['track_width'] / 2 + max(
        wheels['width'] / 2, r * math.sin(steer) + wheels['width'] / 2 * math.cos(steer))
    lo = np.array([min(x_rear, -r), -max(body['width'] / 2, half_wheel_span), 0.0])
    hi = np.array([max(x_rear + body['length'], wheels['wheelbase'] + r),
                   max(body['width'] / 2, half_wheel_span), body['height']])
    # LiDAR box corners (it may be pitched) and the payload mass point.
    translation, rotation = lidar_mount(cfg)
    half = np.array(cfg['lidar']['size'], dtype=float) / 2
    corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * half
    corners = corners @ rotation.T + translation
    points = np.vstack([corners, np.array(cfg['payload']['com'], dtype=float)])
    lo = np.minimum(lo, points.min(axis=0))
    hi = np.maximum(hi, points.max(axis=0))
    margin = float(sf['margin']) + 3 * float(cfg['lidar']['noise_stddev'])
    return lo - margin, hi + margin


def keep_mask(xyz, translation, rotation, box_min, box_max, drop_nonfinite=True):
    """Boolean mask of LiDAR-frame points to keep: outside the base_link crop box.

    xyz: (N, 3) in lidar_link. Nonfinite points (no return) are dropped when drop_nonfinite.
    """
    xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    finite = np.isfinite(xyz).all(axis=1)
    with np.errstate(invalid='ignore'):
        base = xyz @ rotation.T + translation
        inside = np.all((base >= box_min) & (base <= box_max), axis=1)
    keep = ~inside
    if drop_nonfinite:
        keep &= finite
    return keep


def _color(rgb):
    return ' '.join(f'{c:g}' for c in rgb) + ' 1'


def obstacle_sdf(ob):
    """One static obstacle model standing on the ground."""
    color = _color(ob.get('color', [0.8, 0.4, 0.1]))
    if ob['type'] == 'box':
        sx, sy, sz = ob['size']
        geometry = f'<box><size>{sx} {sy} {sz}</size></box>'
        z = sz / 2
    elif ob['type'] == 'cone':
        geometry = f'<cone><radius>{ob["radius"]}</radius><length>{ob["height"]}</length></cone>'
        z = ob['height'] / 2
    else:
        raise ValueError(f'unknown obstacle type {ob["type"]!r} for {ob["name"]}')
    yaw = math.radians(ob.get('yaw_deg', 0.0))
    return f"""
    <model name="{ob['name']}">
      <static>true</static>
      <pose>{ob['x']} {ob['y']} {z} 0 0 {yaw}</pose>
      <link name="link">
        <collision name="collision"><geometry>{geometry}</geometry></collision>
        <visual name="visual">
          <geometry>{geometry}</geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
      </link>
    </model>"""


def world_sdf(template, world_cfg, with_obstacles=True):
    obstacles = world_cfg.get('obstacles', []) if with_obstacles else []
    return template.replace('<!-- @OBSTACLES@ -->', ''.join(obstacle_sdf(o) for o in obstacles))
