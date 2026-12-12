"""Compact image-time observations; raw images stay on their source robot."""
import json
import numpy as np


def encode_observation(key, stamp, binding, row):
    # Transport the unanchored image-time estimate. The single registry owns
    # attachment to the shared graph and all subsequent corrections.
    if binding['kind'] != 'map' or not binding.get('robot_id'):
        raise ValueError('Observation requires an image-time map pose and robot identity')
    value = dict(row, id=int(key), stamp_ns=int(stamp), robot_id=binding['robot_id'],
                 binding={k: v.tolist() if isinstance(v, np.ndarray) else v
                          for k, v in binding.items()})
    return json.dumps(value, allow_nan=False)


def decode_observation(text, robots):
    value = json.loads(text)
    robot = value['robot_id']
    if robot not in robots or type(value['id']) is not int or type(value['stamp_ns']) is not int:
        raise ValueError('Invalid observation identity')
    binding = dict(value['binding'])
    if binding.get('kind') != 'map' or binding.get('robot_id') != robot:
        raise ValueError('Invalid image-time binding')
    for name, shape in (('point', (3,)), ('rotation', (3, 3))):
        data = np.asarray(binding[name], dtype=float)
        if data.shape != shape or not np.isfinite(data).all():
            raise ValueError('Invalid observation '+name)
        binding[name] = data
    if binding.get('pending_anchor'):
        pose = np.asarray(binding['robot_map'], dtype=float)
        if pose.shape not in ((2,), (3,)) or not np.isfinite(pose).all():
            raise ValueError('Invalid anchor source pose')
        binding['robot_map'] = pose
    return value['id'], value['stamp_ns'], binding, {k:v for k,v in value.items() if k!='binding'}
