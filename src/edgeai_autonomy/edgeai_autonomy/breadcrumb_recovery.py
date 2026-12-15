"""Plan a bounded reverse traversal of recently observed wheel odometry."""
import math


def angle_between(start, end):
    return math.remainder(end-start, math.tau)


def reverse_route(samples, distance=.30):
    """Return pose targets newest to oldest, preserving turns along the path."""
    if len(samples) < 2:
        return []
    newest = samples[-1]
    anchor = newest[1:]
    targets = []
    remaining = distance
    for later, earlier in zip(reversed(samples[1:]), reversed(samples[:-1])):
        x, y, yaw = later[1:]
        px, py, previous_yaw = earlier[1:]
        leg = math.hypot(x-px, y-py)
        turn = angle_between(yaw, previous_yaw)
        if not 0 < later[0]-earlier[0] <= .5 or leg > .15 or abs(turn) > .40:
            break
        if leg < .002 and abs(turn) < .008:
            continue
        if leg >= remaining:
            fraction = remaining/leg
            targets.append((x+(px-x)*fraction, y+(py-y)*fraction, yaw+turn*fraction))
            return targets
        remaining -= leg
        candidate = earlier[1:]
        if (math.dist(anchor[:2], candidate[:2]) >= .045
                or abs(angle_between(anchor[2], candidate[2])) >= .18):
            targets.append(candidate)
            anchor = candidate
    # Retain short, trustworthy motion when the robot has travelled less than 30 cm.
    return targets if distance-remaining >= .08 else []


def recovery_twist(start, target, pose):
    """Track a short odometry leg with signed translation and heading correction."""
    dx, dy = target[0]-pose[0], target[1]-pose[1]
    remaining = math.hypot(dx, dy)
    yaw_error = angle_between(pose[2], target[2])
    if remaining <= .018 and abs(yaw_error) <= .075:
        return 0., 0., True

    def clip(value, limit):
        return max(-limit, min(limit, value))

    leg = math.dist(start[:2], target[:2])
    if leg < .018 or remaining <= .018:
        return 0., clip(2.0*yaw_error, .32), False
    mid_yaw = start[2] + angle_between(start[2], target[2])/2
    forward = (target[0]-start[0])*math.cos(mid_yaw) + (target[1]-start[1])*math.sin(mid_yaw)
    sign = 1. if forward >= 0. else -1.
    bearing = math.atan2(dy, dx) + (math.pi if sign < 0 else 0.)
    # On a curved leg the chord points midway between the endpoint headings.
    approach_yaw = bearing - yaw_error/2
    steering = angle_between(pose[2], approach_yaw)
    speed = min(.065, max(.023, 1.2*remaining))
    if abs(steering) > .45:
        return 0., 0., False
    return sign*speed, clip(speed*yaw_error/max(remaining, .02)+1.4*steering, .32), False
