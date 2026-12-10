"""One clock selection for generated configs and local/edge task workers."""
import os


def use_sim_time(config=None):
    value = (config or {}).get('use_sim_time', os.environ.get('EDGEAI_USE_SIM_TIME', 'true'))
    if isinstance(value, bool):
        return value
    if value not in ('true', 'false'):
        raise ValueError('use_sim_time / EDGEAI_USE_SIM_TIME must be true or false')
    return value == 'true'


def ros_time_argument(config=None):
    return 'use_sim_time:=' + str(use_sim_time(config)).lower()


def configure_time(config, simulated):
    """Set every node parameter block, including nested namespaced costmaps."""
    if not isinstance(config, dict):
        return
    for key, value in config.items():
        if key == 'ros__parameters':
            value['use_sim_time'] = simulated
        else:
            configure_time(value, simulated)
