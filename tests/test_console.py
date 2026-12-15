"""Exercise the console boundary without launching robots or a model."""
from dataclasses import asdict
import io
import json
from types import SimpleNamespace
from unittest.mock import Mock, patch
from zipfile import ZipFile

import pytest
from builtin_interfaces.msg import Time
from nav_msgs.msg import OccupancyGrid
from edgeai_autonomy.console import Console, FILES
from edgeai_autonomy.console_view import layers, to_samples
from edgeai_autonomy.fleet import robot_markers
from edgeai_autonomy.stage1 import StageOne
from edgeai_autonomy.stage2_rescue import EdgeStage3Rescue
from edgeai_autonomy.stage3 import DynamicStage3Engine, RescueRequest
from edgeai_autonomy.stage_contract import RobotState


def test_preconditions_and_one_stage_at_a_time(tmp_path):
    c = Console(tmp_path)
    assert c.view()['available'] == [1]
    for stage in (2, 3, 0, False, '1'):
        with pytest.raises(ValueError):
            c.start(stage)
    with patch('edgeai_autonomy.console.subprocess.Popen') as popen, patch('threading.Thread.start'):
        c.start(1)
        assert '--fleet' in popen.call_args.args[0]
        with pytest.raises(ValueError):
            c.start(1)
        with patch('edgeai_autonomy.console.os.killpg') as interrupt:
            c.action('stop', {})
            interrupt.assert_called_once()
        with pytest.raises(ValueError):
            c.action('instruct', {'english': 'No active Stage 3.'})


def test_stage3_raw_text_and_completion(tmp_path):
    c = Console(tmp_path)
    c.stage = 3
    c.output = tmp_path
    (tmp_path/'stage3').mkdir()
    c.proc = Mock()
    c.edge = Mock(stage='stage3', lock=c.lock)
    c.edge.stage3.tasks = {'s3-x': dict(status='active')}
    c.edge.stage3.active_runs = {}
    raw = '  Send the closest available robot to S1.\n'
    c.action('instruct', dict(english=raw, robots=['robot_1']))
    c.edge.instruct_stage3.assert_called_once_with(dict(english=raw))
    with pytest.raises(ValueError):
        c.action('finish', {})
    c.edge.stage3.tasks['s3-x']['status'] = 'completed'
    c.action('finish', {})
    assert (tmp_path/'stage3/finish.request').exists()


@pytest.mark.parametrize('stage', [1,2,3])
def test_export_whitelist(tmp_path, stage):
    c = Console(tmp_path)
    c.exports[stage] = tmp_path
    for name in (*FILES[stage], 'ground_truth.json', 'runner.log'):
        (tmp_path/name).write_text('test')
    with ZipFile(io.BytesIO(c.download(stage))) as z:
        assert set(z.namelist()) == set(FILES[stage])


def test_four_poses_in_identity_order_and_grid():
    rs = [asdict(RobotState(f'robot_{i}', 'standby_odom', 'idle', 1., True,
                            float(i), 0., 0., 0., 0.)) for i in (4,2,3,1)]
    samples = to_samples(dict(fresh=True, robots=rs))
    markers = robot_markers(samples, Time()).markers
    assert [m.pose.position.x for m in markers if m.text] == [1.,2.,3.,4.]
    assert all(not v['valid'] for v in to_samples(dict(fresh=False, robots=rs)))
    free, walls = layers(dict(width=3, height=1, origin=[-1., 0.],
                              resolution=.5, data=[-1, 0, 100]), Time())
    assert len(free.cells)==len(walls.cells)==1
    assert free.cells[0].x == -.25 and walls.cells[0].x == .25


def test_only_stationary_peer_returns_are_dynamic():
    grid = OccupancyGrid()
    grid.info.width, grid.info.height, grid.info.resolution = 6, 1, .1
    grid.data = [100, 100, -1, 100, 100, 100]
    peer = RobotState('robot_2','standby_odom','idle', 0., True, .25, .05, 0., 0., 0.)
    stage = SimpleNamespace(peer_starts={'robot2':[0.,0.,0.]}, receiving=lambda:True,
                            fleet=Mock(), clock=Mock())
    stage.fleet.snapshot.return_value = [peer]
    StageOne.exclude_parked_returns(stage, grid)
    assert list(grid.data)==[0,0,-1,0,0,100]
    grid.data = [100]*6
    stage.fleet.snapshot.return_value = [RobotState('robot_2','stale/standby_odom')]
    StageOne.exclude_parked_returns(stage, grid)
    assert list(grid.data)==[100]*6


def test_retry_payload_is_strict_json():
    msg = DynamicStage3Engine._serialize_run(dict(task='s3-a', version=2, assignment='s3-a-v2',
        marker=5, count=2, xy=[1.,2.], assigned=['robot_1','robot_3'], robot_indices=[0,2],
        slots=[], waypoints=[], release_headway_s=float('inf'), assigned_s=12.))
    assert json.loads(json.dumps(msg,allow_nan=False))['release_headway_s'] >= 1e8


def test_in_place_requires_every_robot_and_no_pending_waypoint():
    node = SimpleNamespace(robots=[Mock(),Mock()])
    plan = SimpleNamespace(robots=[0,1], target=RescueRequest('s3-a',1.,2.,2,1))
    for i, robot in enumerate(node.robots):
        robot.sample.return_value = dict(x=.45+1.1*i,y=2.,valid=True,stationary=True,position_sigma_m=.02)
    assert EdgeStage3Rescue.already_in_region(node,plan,[])
    assert not EdgeStage3Rescue.already_in_region(node,plan,[[0.,0.]])
    node.robots[1].sample.return_value['stationary'] = False
    assert not EdgeStage3Rescue.already_in_region(node,plan,[])
    node.robots[1].sample.return_value.update(x=1.72,stationary=True)
    assert not EdgeStage3Rescue.already_in_region(node,plan,[])
