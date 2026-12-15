from edgeai_autonomy.field_profile import field_footprint
from edgeai_autonomy.motion_safety import clearance, swept_check


def test_field_edges_keep_four_cm_margin():
    bounds = field_footprint()
    points = [[.17, 0], [-.29, 0], [0, .21], [0, -.17]]
    assert max(abs(clearance(points, footprint=bounds))) < 1e-8
    assert swept_check([[0, -.19]], 0., 0., footprint=bounds)['safe']
    assert not swept_check([[0, .19]], 0., 0., footprint=bounds)['safe']
    assert not swept_check([[-.30, 0]], -.2, 0., footprint=bounds)['safe']
