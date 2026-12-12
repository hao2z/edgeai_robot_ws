"""Planar transforms shared by localization and task geometry."""
import math

def compose(a,b):
    c,s=math.cos(a[2]),math.sin(a[2])
    return [a[0]+c*b[0]-s*b[1],a[1]+s*b[0]+c*b[1],
            math.atan2(math.sin(a[2]+b[2]),math.cos(a[2]+b[2]))]

def relative(a,b):
    c,s=math.cos(a[2]),math.sin(a[2]);dx,dy=b[0]-a[0],b[1]-a[1]
    return [c*dx+s*dy,-s*dx+c*dy,math.atan2(math.sin(b[2]-a[2]),math.cos(b[2]-a[2]))]


def grid_cell(grid, x, y):
    """Occupancy lookup in a possibly rotated grid; -1 outside its bounds."""
    info = grid.info
    o = info.origin
    q = o.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    p = relative([o.position.x, o.position.y, yaw], [x, y, 0.])
    u, v = math.floor(p[0]/info.resolution), math.floor(p[1]/info.resolution)
    return grid.data[v*info.width+u] if 0 <= u < info.width and 0 <= v < info.height else -1
