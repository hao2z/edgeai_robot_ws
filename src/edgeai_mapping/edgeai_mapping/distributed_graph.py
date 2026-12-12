"""SE(2) alignment of independently optimized graphs using identical scan identities."""
import math


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return [a[0]+c*b[0]-s*b[1], a[1]+s*b[0]+c*b[1],
            math.atan2(math.sin(a[2]+b[2]), math.cos(a[2]+b[2]))]


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return [-c*a[0]-s*a[1], s*a[0]-c*a[1], -a[2]]


def scan_key(node):
    return node['robot_id'], node['sensor_id'], node['stamp_ns']


def align_graph(reference, other):
    """Use the newest shared scan, independent of per-process Karto node numbering."""
    indexed = {scan_key(n): n for n in reference.get('nodes', [])}
    shared = [(indexed[scan_key(n)], n) for n in other.get('nodes', []) if scan_key(n) in indexed]
    if not shared:
        return None
    a, b = max(shared, key=lambda pair: pair[0]['stamp_ns'])
    return compose(a['map'], inverse(b['map']))
