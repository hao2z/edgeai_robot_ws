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
PEER_FRONT, PEER_REAR, PEER_HALF_WIDTH = .295, .305, .25


def axle_goal(x, y, heading, axle_x=AXLE_X):
    return x + axle_x*math.cos(heading), y + axle_x*math.sin(heading)


def base_center_offset_x(front_m, rear_m):
    """Longitudinal offset of geometric base center in base_link/chassis frame."""
    return (float(front_m) - float(rear_m)) / 2.0


def base_center_xy(x, y, heading, center_offset_x=0.0):
    """Map (x, y) of geometric base center given frame pose (x, y, heading)."""
    if not center_offset_x:
        return float(x), float(y)
    return (float(x) + float(center_offset_x) * math.cos(heading),
            float(y) + float(center_offset_x) * math.sin(heading))


def pose_from_base_center(cx, cy, heading, center_offset_x=0.0):
    """Frame pose (x, y, heading) that places geometric base center at (cx, cy)."""
    if not center_offset_x:
        return float(cx), float(cy), float(heading)
    return (float(cx) - float(center_offset_x) * math.cos(heading),
            float(cy) - float(center_offset_x) * math.sin(heading),
            float(heading))


def _clearance_xy(x, y, footprint=None):
    """Signed distance to a padded rectangle, including its rounded corners."""
    bounds = footprint or (FRONT, REAR, HALF_WIDTH, SAFETY_MARGIN)
    front, rear, left = bounds[:3]
    right, margin = bounds[-2:]
    dx = np.abs(x - (front-rear)/2) - (front+rear)/2
    dy = np.maximum(y-left, -y-right)
    return (np.hypot(np.maximum(dx, 0.), np.maximum(dy, 0.))
            + np.minimum(np.maximum(dx, dy), 0.) - margin)


def clearance(points, *, radius=0., footprint=None):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if radius and footprint is None:
        return np.linalg.norm(points, axis=1)-radius
    return _clearance_xy(*points.T, footprint)


def swept_check(points, v, w, horizon=None, *, radius=0., footprint=None):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if not np.all(np.isfinite(points)) or not math.isfinite(v+w):
        return {'safe': False, 'reason': 'invalid_geometry'}
    if not len(points):
        return {'safe': True, 'reason': 'clear', 'clearance_m': None}
    initial = clearance(points, radius=radius, footprint=footprint)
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
    axle_x = 0. if radius or footprint else AXLE_X
    ax=axle_x+(v*s/w if abs(w)>1e-8 else v*times[:,None])
    ay=v*(1-c)/w if abs(w)>1e-8 else 0.
    dx,dy=points[:,0]-ax,points[:,1]-ay
    distances = (np.hypot(dx, dy)-radius if radius and footprint is None
                 else _clearance_xy(c*dx+s*dy+axle_x, -s*dx+c*dy, footprint))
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


def limited_command(points, v, w, *, radius=0., footprint=None):
    """Preserve requested direction/curvature; reduce speed before a full stop.

    Never invent a turn or an escape inside the safety layer. Recheck the entire
    conservative one-second sweep at each candidate speed.
    """
    original=swept_check(points,v,w,radius=radius, footprint=footprint)
    if original['safe']:return [v,w],dict(original,speed_scale=1.)
    if v == w == 0.:
        return [0.,0.],dict(original,speed_scale=0.)
    for scale in (.75,.5,.25):
        check=swept_check(points,v*scale,w*scale,radius=radius, footprint=footprint)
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
