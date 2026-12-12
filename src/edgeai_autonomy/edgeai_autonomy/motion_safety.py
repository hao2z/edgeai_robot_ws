"""Short-horizon swept-footprint filter. Inputs are live laser points, never truth.

Commands are axle velocities; points and the padded chassis are in base_footprint.
Only a shallow (<=5 mm) incursion into the safety margin can be escaped,
and only if every affected point becomes no closer throughout the motion.
"""
import math
import numpy as np

AXLE_X = 0.0875
# Conservative collision envelope (including wheels/casters), not visual mesh.
# Same 0.44 x 0.34 m envelope used by the independent collision evaluator.
FRONT, REAR, HALF_WIDTH = .215, .225, .17
SAFETY_MARGIN = .025


def clearance(points):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    # Euclidean distance creates rounded clearance at corners, unlike enlarging
    # both rectangle axes and accidentally adding sqrt(2) times the corner margin.
    q = np.abs(points - [(FRONT-REAR)/2, 0.]) - [(FRONT+REAR)/2, HALF_WIDTH]
    return np.linalg.norm(np.maximum(q, 0.), axis=1) + np.minimum(np.max(q, axis=1), 0.) - SAFETY_MARGIN


def swept_check(points, v, w, horizon=None):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if not np.all(np.isfinite(points)) or not math.isfinite(v+w):
        return {'safe': False, 'reason': 'invalid_geometry'}
    if not len(points):
        return {'safe': True, 'reason': 'clear', 'clearance_m': None}
    initial = clearance(points)
    intrusion = initial < 0.
    if initial.min() < -.005:
        return {'safe': False, 'reason': 'deep_intrusion', 'clearance_m': float(initial.min())}
    if v==0. and w==0.:
        if intrusion.any():
            return {'safe':False,'reason':'no_escape_progress','clearance_m':float(initial.min())}
        return {'safe':True,'reason':'clear','clearance_m':float(initial.min()),
                'end_clearance_m':float(initial.min())}
    # Includes reaction time and conservative braking times at the speed caps.
    horizon = max(1., abs(v)/.3+.4, abs(w)/.6+.4) if horizon is None else horizon
    steps = max(1, math.ceil(horizon/.025))
    # Evaluate the identical time samples in one NumPy batch instead of forty
    # Python iterations per command (two robots, 40 checks/s each).
    times=np.linspace(horizon/steps,horizon,steps)
    c,s=np.cos(w*times)[:,None],np.sin(w*times)[:,None]
    ax=AXLE_X+(v*s/w if abs(w)>1e-8 else v*times[:,None])
    ay=v*(1-c)/w if abs(w)>1e-8 else 0.
    dx,dy=points[:,0]-ax,points[:,1]-ay
    local=np.stack((c*dx+s*dy+AXLE_X,-s*dx+c*dy),axis=-1)
    distances=clearance(local).reshape(steps,len(points))
    previous_steps=np.vstack((initial,distances[:-1]))
    collisions=np.any(distances[:,~intrusion]<0.,axis=1) | np.any(
        distances[:,intrusion]<previous_steps[:,intrusion]-1e-7,axis=1)
    if collisions.any():
        return {'safe': False, 'reason': 'swept_collision', 'clearance_m': float(initial.min()),
                'collision_time_s': float(times[np.flatnonzero(collisions)[0]])}
    previous=distances[-1]
    if intrusion.any() and np.any(previous[intrusion] < initial[intrusion]+.005):
        return {'safe': False, 'reason': 'no_escape_progress', 'clearance_m': float(initial.min())}
    return {'safe': True, 'reason': 'moving_away' if intrusion.any() else 'clear',
            'clearance_m': float(initial.min()), 'end_clearance_m': float(previous.min())}


def limited_command(points, v, w):
    """Preserve requested direction/curvature; reduce speed before a full stop.

    Never invent a turn or an escape inside the safety layer. Recheck the entire
    conservative one-second sweep at each candidate speed.
    """
    original=swept_check(points,v,w)
    if original['safe']:return [v,w],dict(original,speed_scale=1.)
    for scale in (.75,.5,.25):
        check=swept_check(points,v*scale,w*scale)
        if check['safe']:
            return [v*scale,w*scale],dict(check,speed_scale=scale,limited_by=original)
    return [0.,0.],dict(original,speed_scale=0.)


def escape_command(points):
    """Suggest a bounded translation, not a spontaneous guard command.

    The mission must cancel Nav2 first; every outgoing command is checked again.
    A two-second preview avoids selecting a direction into a nearby opposite wall.
    """
    choices = []
    for v in (.05, -.05):
        check = swept_check(points, v, 0., horizon=2.)
        if check['safe']:
            choices.append((check.get('end_clearance_m', 0.) or 0., v))
    return [max(choices)[1], 0.] if choices else None
