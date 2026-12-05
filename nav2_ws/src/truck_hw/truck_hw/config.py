"""Config helpers for the real truck. Pure Python."""
import copy


def without_sim_time(data):
    """Copy of a ROS parameter tree with every use_sim_time set to False (the real truck's clock)."""
    if isinstance(data, dict):
        return {k: False if k == 'use_sim_time' else without_sim_time(v) for k, v in data.items()}
    if isinstance(data, list):
        return [without_sim_time(v) for v in data]
    return data


# Plugin names that Nav2 1.1 (Humble) registers differently from Jazzy (pluginlib lookup names).
HUMBLE_PLUGIN_NAMES = {
    'nav2_smac_planner::SmacPlannerHybrid': 'nav2_smac_planner/SmacPlannerHybrid',
    'nav2_behaviors::BackUp': 'nav2_behaviors/BackUp',
    'nav2_behaviors::Wait': 'nav2_behaviors/Wait',
}


def _rename_plugins(data):
    if isinstance(data, dict):
        return {k: (HUMBLE_PLUGIN_NAMES.get(v, v) if k == 'plugin' else _rename_plugins(v))
                for k, v in data.items()}
    if isinstance(data, list):
        return [_rename_plugins(v) for v in data]
    return data


def with_footprint(nav2, polygon):
    """Set both costmaps' footprint (in place) to `polygon` [[x, y], ...] in base_link."""
    text = '[' + ', '.join(f'[{x:.3f}, {y:.3f}]' for x, y in polygon) + ']'
    for name in ('local_costmap', 'global_costmap'):
        params = nav2.get(name, {}).get(name, {}).get('ros__parameters')
        if params is None:
            raise KeyError(f'nav2 params have no {name}.{name}.ros__parameters')
        params['footprint'] = text
    return nav2


def with_min_obstacle_height(nav2, height):
    """Set the marking sources' min_obstacle_height in both costmaps (in place).

    The simulation uses 0.04 m (1 cm simulated range noise). The real D1R's floor scatters
    ~1.2 cm, and at 0.04 m about 5 floor points per scan were marked near the nose, which boxed
    the truck in (measured 2026-12-01: 4.8 points/scan above 4 cm, 0.1 above 7 cm, 0 above 8 cm).
    """
    for name in ('local_costmap', 'global_costmap'):
        layer = nav2[name][name]['ros__parameters']['obstacle_layer']
        for source in str(layer['observation_sources']).split():
            if layer[source].get('marking'):
                layer[source]['min_obstacle_height'] = float(height)
    # The gate's own obstacle stop has a separate height band: same floor noise, same threshold.
    nav2['truck_cmd_gate']['ros__parameters']['obstacle_min_height'] = float(height)
    return nav2


def with_inflation_radius(nav2, radius):
    """Set both costmaps' inflation_radius (in place)."""
    for name in ('local_costmap', 'global_costmap'):
        nav2[name][name]['ros__parameters']['inflation_layer']['inflation_radius'] = float(radius)
    return nav2


def with_obstacle_topic(nav2, topic):
    """Mark obstacles (costmaps) and stop for them (gate) from `topic`, in place.

    `topic` is ground_filter's output: points already cut to min..max height above the floor
    fitted in each scan, so the base_link height band is opened up here (the fixed-tilt band
    marked the floor whenever the chassis pitched). Clearing keeps using the full /lidar/points.
    """
    for name in ('local_costmap', 'global_costmap'):
        layer = nav2[name][name]['ros__parameters']['obstacle_layer']
        for source in str(layer['observation_sources']).split():
            if layer[source].get('marking'):
                layer[source].update(topic=topic, min_obstacle_height=-0.5, max_obstacle_height=1.0)
        layer['max_obstacle_height'] = max(float(layer.get('max_obstacle_height', 0.6)), 1.0)
    gate = nav2['truck_cmd_gate']['ros__parameters']
    gate.update(lidar_topic=topic, obstacle_min_height=-0.5, obstacle_max_height=1.0)
    return nav2


def with_decaying_obstacles(nav2, decay, mark_topic, clear_topic, h_fov_deg, v_fov_deg,
                            max_range=4.0, clear_range=5.0):
    """Replace both costmaps' obstacle layer with the Spatio-Temporal Voxel Layer (in place).

    decay: {'local_costmap': s, 'global_costmap': s}. Voxels the LiDAR no longer sees fade after
    that long; inside its view they are cleared at once (decay_acceleration 0, as for a LiDAR) and
    re-marked every scan while still there. The old layers never forgot obstacles outside the
    forward view (a person walking past left a permanent trail, 2026-12-01).
    Clearing frustum: model_type 1 (3D LiDAR) around the sensor's +X axis, h_fov x v_fov degrees.
    """
    import math
    for name in ('local_costmap', 'global_costmap'):
        params = nav2[name][name]['ros__parameters']
        params['obstacle_layer'] = {
            'plugin': 'spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer',
            'enabled': True,
            'voxel_decay': float(decay[name]),
            'decay_model': 0,                # linear: gone after voxel_decay seconds
            'voxel_size': 0.05,
            'track_unknown_space': False,    # unseen space is free (as before; planner allow_unknown false)
            'mark_threshold': 0,
            'update_footprint_enabled': True,
            'combination_method': 1,
            'origin_z': 0.0,
            'publish_voxel_map': False,
            'transform_tolerance': 0.3,
            'mapping_mode': False,
            'map_save_duration': 60.0,
            'observation_sources': 'lidar_mark lidar_clear',
            'lidar_mark': {
                'data_type': 'PointCloud2', 'topic': mark_topic, 'marking': True, 'clearing': False,
                'obstacle_range': float(max_range), 'min_obstacle_height': -0.5,
                'max_obstacle_height': 1.0, 'expected_update_rate': 0.0,
                'observation_persistence': 0.0, 'inf_is_valid': False, 'filter': 'none',
                'voxel_min_points': 0, 'clear_after_reading': True},
            'lidar_clear': {
                'data_type': 'PointCloud2', 'topic': clear_topic, 'marking': False, 'clearing': True,
                'min_z': 0.1, 'max_z': float(clear_range),
                'horizontal_fov_angle': math.radians(h_fov_deg),
                'vertical_fov_angle': math.radians(v_fov_deg), 'vertical_fov_padding': 0.05,
                'decay_acceleration': 0.0, 'model_type': 1,
                'expected_update_rate': 0.0, 'observation_persistence': 0.0, 'inf_is_valid': False,
                'filter': 'none', 'voxel_min_points': 0, 'clear_after_reading': True},
        }
    return nav2


def with_obstacle_memory(nav2, topic):
    """Use the shared ray-cleared occupancy snapshot on the rolling costmaps."""
    for name in ('local_costmap', 'global_costmap'):
        parameters = nav2[name][name]['ros__parameters']
        parameters['obstacle_layer'] = {
            'plugin': 'nav2_costmap_2d::StaticLayer',
            'map_topic': topic,
            'map_subscribe_transient_local': True,
            'footprint_clearing_enabled': True,
        }
    return nav2


def with_rolling_global(nav2, size):
    """Global costmap as a size x size m window that moves with the truck, instead of the fixed
    planning-area map (in place). No geofence: goals anywhere inside the window, which is
    axis-aligned in the map frame and centred on the truck.

    Unseen space must count as free (track_unknown_space false): with no static map every cell
    starts unknown and the planners (allow_unknown false) could not plan at all.
    The fixed 8 x 5 m box refused 12 of 17 goals on 2026-12-04 ("Goal pose is out of costmap").
    """
    p = nav2['global_costmap']['global_costmap']['ros__parameters']
    p['rolling_window'] = True
    p['width'] = p['height'] = int(round(float(size)))
    p['track_unknown_space'] = False
    p['plugins'] = [name for name in p['plugins'] if name != 'static_layer']
    p.pop('static_layer', None)
    return nav2


def with_goal_yaw_tolerance(nav2, tolerance):
    """Set the controller's goal checker yaw tolerance (rad), in place. pi = ignore final heading.

    A car-like truck that weaved around an obstacle arrives at an angle and cannot turn on the
    spot: with 0.8 rad it reached 0.12 m from the goal, kept trying to straighten up, and Nav2
    aborted (2026-12-01).
    """
    nav2['controller_server']['ros__parameters']['goal_checker']['yaw_goal_tolerance'] = float(tolerance)
    return nav2


def with_controller(nav2, overrides):
    """Apply real-truck overrides to both path-following controllers (in place), e.g.
    desired_linear_vel. Unknown keys raise, like with_gate."""
    ctl = nav2['controller_server']['ros__parameters']
    for name in ctl['controller_plugins']:
        for key, value in (overrides or {}).items():
            if key not in ctl[name]:
                raise KeyError(f'{name} has no parameter {key!r}')
            ctl[name][key] = value
    return nav2


def with_gate(nav2, overrides):
    """Apply real-truck overrides to the gate's parameters (in place), e.g. stop_reserve."""
    gate = nav2['truck_cmd_gate']['ros__parameters']
    for key, value in (overrides or {}).items():
        if key not in gate:
            raise KeyError(f'truck_cmd_gate has no parameter {key!r}')
        gate[key] = value
    return nav2


def turning_radius(wheelbase, max_angle_deg, margin=1.05):
    """Rear-axle turning radius at full lock (m), times a safety margin: L / tan(angle)."""
    import math
    return margin * float(wheelbase) / math.tan(math.radians(float(max_angle_deg)))


def with_turning_radius(nav2, radius):
    """Set the planners' minimum_turning_radius and the gate's min_turning_radius (in place).

    nav2.yaml carries the simulated truck's 0.40 m (30 deg lock). The real truck steers only
    ~15-20 deg (estimated 2026-12-01), i.e. 0.55-0.75 m: planning 0.40 m turns would run wide.
    """
    planner = nav2['planner_server']['ros__parameters']
    for name in planner['planner_plugins']:
        planner[name]['minimum_turning_radius'] = round(float(radius), 3)
    nav2['truck_cmd_gate']['ros__parameters']['min_turning_radius'] = round(float(radius), 3)
    return nav2


def ekf_for_humble(ekf):
    """Copy of ekf.yaml for robot_localization 3.5 (Humble).

    Jazzy's robot_localization accepts a 15-value diagonal for process_noise_covariance /
    initial_estimate_covariance; Humble's needs the full 15 x 15 matrix (225 values). Given 15,
    Humble's filter output went NaN within milliseconds (measured on the Pi, 2026-12-01).
    """
    out = copy.deepcopy(ekf)
    for node in out.values():
        params = node.get('ros__parameters', {}) if isinstance(node, dict) else {}
        for key in ('process_noise_covariance', 'initial_estimate_covariance'):
            diag = params.get(key)
            if isinstance(diag, list) and len(diag) == 15:
                params[key] = [float(diag[i]) if i == j else 0.0
                               for i in range(15) for j in range(15)]
    return out


def for_humble(nav2):
    """Copy of the Jazzy nav2.yaml parameter tree adapted to Nav2 1.1 on ROS 2 Humble.

    - pluginlib names with '/' where Humble registers them so
    - controller_server: Humble takes a single progress_checker_plugin
    - behavior_server: add Nav2's Wait (BehaviorTree.CPP v3 has no Sleep node; the *_humble.xml
      trees use Wait) and use the odom frame (Humble has global_frame only, no local_frame)
    Unknown Jazzy-only keys (navigators, enable_stamped_cmd_vel, ...) are left: Humble ignores them.
    """
    out = _rename_plugins(copy.deepcopy(nav2))
    ctrl = out.get('controller_server', {}).get('ros__parameters')
    if ctrl is not None and ctrl.get('progress_checker_plugins'):
        ctrl['progress_checker_plugin'] = ctrl['progress_checker_plugins'][0]
    beh = out.get('behavior_server', {}).get('ros__parameters')
    if beh is not None:
        plugins = list(beh.get('behavior_plugins', []))
        if 'wait' not in plugins:
            plugins.append('wait')
        beh['behavior_plugins'] = plugins
        beh['wait'] = {'plugin': 'nav2_behaviors/Wait'}
        beh['global_frame'] = beh.get('local_frame', 'odom')
    return out
