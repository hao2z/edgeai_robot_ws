"""Host boundaries and transport contracts; no robot drivers or motion."""
import base64
import copy
import json
from pathlib import Path
import re
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'), str(ROOT/'src/edgeai_mapping'),str(ROOT/'scripts/remote'),
             str(ROOT/'src/edgeai_perception/scripts')]
from edgeai_runtime.deployment import robot_bundle, install_robot_bundle
from mission_routes import HUB_TOPICS, ROBOT_SNAPSHOT, routes
from scripts.deployment.runtime import bootstrap
from session_client import SessionMirror
from observation_transport import encode_observation, decode_observation


def fleet_config(directory):
    return dict(directory=str(directory),project_root=str(ROOT),use_sim_time=False,
        deployment=dict(mode='distributed'),
        fleet=dict(robots={f'robot{i}':dict(namespace=f'robot{i}') for i in range(1,5)},
                   localization_robots=[f'robot{i}' for i in range(1,5)]))


class Boundaries(unittest.TestCase):
    def test_domains_are_per_robot_without_a_host_robot(self):
        from edgeai_runtime.deployment import configure_robot_domains, robot_domain
        config=fleet_config(Path('/tmp/test'))
        config['deployment'].update(application_domain=198)
        domains=configure_robot_domains(config)
        self.assertEqual(domains,dict(robot1=198,robot2=200,robot3=202,robot4=204))
        self.assertEqual(robot_domain(config,'robot4'),204)
        config['deployment']['robot_domains']['robot4']=200
        with self.assertRaises(ValueError):configure_robot_domains(config)

    def test_stale_runtime_is_unavailable_not_a_disable_command(self):
        from edgeai_runtime.robot_runtime_client import RobotRuntimeClient
        from unittest.mock import patch
        client=RobotRuntimeClient.__new__(RobotRuntimeClient)
        client.config=dict(fleet=dict(robots=['alpha','beta']),deployment=dict(status_timeout_s=5.))
        client.rows={'alpha':(1.,dict(enabled=True,phase='ACTIVE',error=''))}
        with patch('edgeai_runtime.robot_runtime_client.time.monotonic',return_value=10.):
            state=client.snapshot()
        self.assertTrue(state['alpha']['enabled'])
        self.assertFalse(state['alpha']['available'])
        self.assertEqual(state['alpha']['phase'],'UNAVAILABLE')
        self.assertFalse(state['beta']['available'])
    def test_mirror_keeps_local_resources_and_transfers_ready(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as temp:
            directory=Path(temp)/'run';directory.mkdir()
            mirror=SessionMirror(directory,'http://r1','token')
            mirror.source.mkdir(parents=True)
            (directory/'mission-runtime.json').write_text('local')
            (mirror.source/'mission-runtime.json').write_text('remote')
            (mirror.source/'ready').touch()
            (mirror.source/'mission.log').write_text('task progress')
            mirror.next_audit=float('inf')
            with patch('session_client.sync_once'):
                mirror.sync()
            self.assertEqual((directory/'mission-runtime.json').read_text(),'local')
            self.assertTrue((directory/'ready').exists())
            self.assertEqual((directory/'mission.log').read_text(),'task progress')

    def test_four_bridges_have_disjoint_exports_and_one_global_import(self):
        config=fleet_config('/sessions/example')
        peers=[routes(config,'local',r,r=='robot1') for r in config['fleet']['robots']]
        remote=routes(config,'remote')
        for category in peers[0]:
            for index,peer in enumerate(peers):
                for pattern in peer[category]:
                    if category == 'subscribers' and (
                            pattern in HUB_TOPICS or pattern.startswith('/cooperative_rescue/peer_pose/')):
                        self.assertTrue(all(pattern in other[category] for other in peers))
                        continue
                    if category == 'service_clients' and pattern == ROBOT_SNAPSHOT:
                        continue
                    if category == 'subscribers' and pattern in ('/targets/estimates','/mapping/runtime/state'):
                        continue
                    self.assertFalse(any(pattern in other[category] for other in peers[index+1:]))
        for robot in config['fleet']['robots']:
            topic='/'+robot+'/telemetry'
            self.assertEqual(sum(any(re.fullmatch(p,topic) for p in v['publishers']) for v in peers),1)
            self.assertTrue(any(re.fullmatch(p,topic) for p in remote['subscribers']))
        self.assertEqual(sum('/mission/state' in v['subscribers'] for v in peers),1)
        exported=' '.join(p for v in peers for patterns in v.values() for p in patterns)
        self.assertNotIn('/tf',exported)
        self.assertNotIn('/scan',exported)
        self.assertNotIn('/camera/image',exported)

    def test_resources_rebase_without_overwriting_host_identity(self):
        with tempfile.TemporaryDirectory() as temp:
            source=Path(temp)/'source'/'session';source.mkdir(parents=True)
            config=fleet_config(source)
            (source/'mission-runtime.json').write_text(json.dumps(config))
            (source/'localization-graph.data').write_bytes(b'graph')
            target=Path(temp)/'robot4'/'session'
            path=bootstrap(config,ROOT,target,'robot4')
            local=json.loads(path.read_text())
            install_robot_bundle(robot_bundle(config),local)
            installed=json.loads(path.read_text())
            self.assertEqual(installed['deployment']['owned_robots'],['robot4'])
            self.assertEqual(installed['directory'],str(target))
            self.assertEqual((target/'localization-graph.data').read_bytes(),b'graph')
            invalid=robot_bundle(config)
            invalid['resources']['../escape']=base64.b64encode(b'bad').decode()
            with self.assertRaises(ValueError):install_robot_bundle(invalid,local)

    def test_observation_maintains_source_and_keyframe_correction(self):
        import numpy as np
        from landmark_anchors import AnchorGraph
        binding=dict(kind='map',point=np.array([2.,0.,0.]),rotation=np.eye(3),
                     robot_id='robot4',pending_anchor=True,robot_map=np.array([1.,0.]))
        wire=encode_observation(3,100,binding,{})
        key,stamp,received,_=decode_observation(wire,['robot1','robot4'])
        graph=AnchorGraph()
        graph.update(dict(graph_id='test',revision=1,frame_id='map',nodes=[
            dict(id=1,robot_id='robot4',stamp_ns=100,odom=[0.,0.,0.],map=[1.,0.,0.])]))
        anchored=graph.bind(stamp,received['point'],received['rotation'],received['robot_map'],
                            frame='map',robot_id=received['robot_id'])
        graph.update(dict(graph_id='test',revision=2,frame_id='map',nodes=[
            dict(id=1,robot_id='robot4',stamp_ns=100,odom=[0.,0.,0.],map=[1.5,0.,0.])]))
        self.assertEqual(key,3)
        np.testing.assert_allclose(graph.project(anchored)[0],[2.5,0,0])
        with self.assertRaises(ValueError):decode_observation(wire,['robot1'])


if __name__=='__main__':unittest.main()
