"""Config helpers for the real truck. Pure Python."""


def without_sim_time(data):
    """Copy of a ROS parameter tree with every use_sim_time set to False (the real truck's clock)."""
    if isinstance(data, dict):
        return {k: False if k == 'use_sim_time' else without_sim_time(v) for k, v in data.items()}
    if isinstance(data, list):
        return [without_sim_time(v) for v in data]
    return data
