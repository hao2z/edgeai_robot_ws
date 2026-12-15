import math

import pytest

from edgeai_autonomy.breadcrumb_recovery import recovery_twist, reverse_route


def test_reverse_route_preserves_turn_and_stops_after_thirty_cm():
    poses = [(i*.05,0.,0.) for i in range(6)]
    poses += [(.25,0.,i*math.pi/20) for i in range(1,11)]
    poses += [(.25,i*.05,math.pi/2) for i in range(1,4)]
    route = reverse_route([(i*.1,*pose) for i,pose in enumerate(poses)])
    assert route[-1] == pytest.approx((.10,0.,0.))
    turn = [p for p in route if math.dist(p[:2],(.25,0.)) < 1e-8]
    assert len(turn) >= 5
    assert turn[0][2] > turn[-1][2]


def test_reverse_route_ignores_stationary_jitter_and_odometry_jump():
    assert not reverse_route([(i*.1,i%2*.001,0.,0.) for i in range(500)])
    assert not reverse_route([(0.,0.,0.,0.),(.1,2.,0.,0.)])


def test_twist_reverses_translation_and_turn():
    v, w, arrived = recovery_twist((.1,0.,0.), (0.,0.,0.), (.1,0.,0.))
    assert v < 0 and w == 0 and not arrived
    v, w, arrived = recovery_twist((0.,0.,.2), (0.,0.,0.), (0.,0.,.2))
    assert v == 0 and w < 0 and not arrived
