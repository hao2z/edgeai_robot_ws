"""Standby membership and on-demand runtime ownership, without a simulator."""
import json
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import yaml
from std_srvs.srv import SetBool, Trigger
from lifecycle_msgs.srv import GetState, ChangeState
from nav2_msgs.srv import ManageLifecycleNodes

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/edgeai_mission'))
from edgeai_runtime.mission_fleet import fleet_layout
from edgeai_runtime.robot_runtime import RobotRuntime


class StandbyRuntime(unittest.TestCase):
    def setUp(self):
        temporary=tempfile.TemporaryDirectory();self.addCleanup(temporary.cleanup)
        self.directory=Path(temporary.name)
        fleet=fleet_layout(True,{f'robot{i}':[0.,i*.6,0.] for i in range(1,5)},list({f'robot{i}':[0.,i*.6,0.] for i in range(1,5)})[:2],
                           ['robot1','robot2','robot3'])
        self.config=dict(fleet=fleet,directory=str(self.directory),project_root=str(ROOT))
        self.node=Mock(reservation=threading.Lock())
        self.runtime=Mock()
        self.runtime.localization_state.return_value=dict(ready=False)
        self.runtime.launch.side_effect=lambda *args:Mock(poll=lambda:None)
        self.owner=RobotRuntime(self.node,self.config,self.runtime,Mock())
        self.states={}
        self.owner.call=Mock(side_effect=self.call)
        self.owner.wait_stopped=Mock()
        for robot in fleet['robots']:
            folder=self.directory if robot=='robot1' else self.directory/robot
            folder.mkdir(exist_ok=True)
            (folder/'nav2-runtime.yaml').write_text(yaml.safe_dump(dict(bt_navigator=dict(
                ros__parameters=dict(default_nav_to_pose_bt_xml='tree.xml')))))

    def call(self, kind, name, request, *args, **kwargs):
        if kind is GetState:
            return SimpleNamespace(current_state=SimpleNamespace(id=self.states.get(name,3)))
        if kind is ManageLifecycleNodes:
            robot=name.split('/')[1]
            nodes=({'lifecycle_manager_recovery':['recovery_costmap/recovery_costmap'],
                    'localization_manager':['amcl','slam_localization']}.get(name.split('/')[2])
                   or self.owner.navigation_nodes(robot))
            state={request.PAUSE:2,request.RESUME:3,request.RESET:1,request.STARTUP:3}[request.command]
            for node in nodes:self.states['/'+robot+'/'+node+'/get_state']=state
        if kind is ChangeState:
            self.states[name.replace('/change_state','/get_state')]={4:2,2:1}[request.transition.id]
        return SimpleNamespace(success=True)

    def test_registered_four_but_only_mappers_enabled_during_mapping(self):
        state=self.owner.snapshot()
        self.assertEqual(len(state),4)
        self.assertEqual([r for r,s in state.items() if s['enabled']],['robot1','robot2'])
        self.runtime.launch.assert_not_called()
        self.assertEqual(len(self.owner.services),4)

    def test_resume_localization_before_starting_cold_navigation(self):
        self.states['/robot3/amcl/get_state']=2
        def start_navigation(robot):
            self.assertEqual(robot,'robot3')
            self.assertEqual(self.states['/robot3/amcl/get_state'],3)
            self.assertTrue(any('/localization_scan_filter/set_enabled' in call.args[1]
                                for call in self.owner.call.call_args_list))
        self.node.ensure_navigation.side_effect=start_navigation
        self.owner.set_enabled('robot3',True)
        self.node.ensure_navigation.assert_called_once_with('robot3')

    def test_continuous_mapping_enable_disable_preserves_slam(self):
        self.config['mapping']={'continuous':True}
        self.runtime.localization_state.return_value=dict(ready=True,active_robots=['robot1','robot2'])
        self.owner.snapshot()
        self.owner.set_enabled('robot4',True)
        self.owner.set_enabled('robot4',False)
        calls=[call.args[1] for call in self.owner.call.call_args_list]
        self.assertFalse(any('/localization_manager/' in name or '/localization_scan_filter/' in name for name in calls))
        self.assertIn('/robot4/perception/set_enabled',calls)
        self.assertNotIn('robot4',self.owner.active)

    def test_uninitialized_activation_is_rejected_without_launching(self):
        response=self.owner.request('robot4',SetBool.Request(data=True),SetBool.Response())
        self.assertFalse(response.success)
        self.runtime.launch.assert_not_called()

    def test_explicit_activation_is_idempotent_and_disable_releases_owned_processes(self):
        self.runtime.localization_state.return_value=dict(ready=True,active_robots=self.config["fleet"]["search_robots"])
        self.assertFalse(self.owner.snapshot()['robot4']['enabled'])
        for _ in range(2):
            self.assertTrue(self.owner.request('robot4',SetBool.Request(data=True),SetBool.Response()).success)
        self.assertEqual(self.runtime.launch.call_count,2)
        self.assertTrue(self.owner.snapshot()['robot4']['enabled'])
        calls=[args[1] for args,kwargs in self.owner.call.call_args_list]
        self.assertIn('/robot4/perception/set_enabled',calls)
        self.assertIn('/robot4/amcl/get_state',calls)
        self.assertTrue(self.owner.request('robot4',SetBool.Request(data=False),SetBool.Response()).success)
        self.assertEqual(self.runtime.stop_process.call_count,2)
        self.assertNotIn('robot4',self.owner.processes)
        self.assertFalse(self.owner.snapshot()['robot4']['enabled'])

    def test_busy_stage_does_not_race_robot_activation(self):
        self.node.reservation.acquire()
        try:
            response=self.owner.request('robot4',SetBool.Request(data=True),SetBool.Response())
            self.assertFalse(response.success)
            self.runtime.launch.assert_not_called()
        finally:self.node.reservation.release()

    def test_existing_navigation_pauses_and_resumes_recovery_with_robot(self):
        self.runtime.localization_state.return_value=dict(ready=True,active_robots=self.config["fleet"]["search_robots"])
        self.owner.snapshot()
        self.owner.set_enabled('robot1',False)
        calls=[args[1] for args,kwargs in self.owner.call.call_args_list]
        nav='/robot1/lifecycle_manager_navigation/manage_nodes'
        recovery='/robot1/lifecycle_manager_recovery/manage_nodes'
        self.assertLess(calls.index(nav),calls.index(recovery))
        self.owner.call.reset_mock()
        self.owner.set_enabled('robot1',True)
        calls=[args[1] for args,kwargs in self.owner.call.call_args_list]
        self.assertLess(calls.index(recovery),calls.index(nav))

    def test_disable_publishes_unavailable_before_stop_and_waits_before_pause(self):
        self.runtime.localization_state.return_value=dict(ready=True,active_robots=self.config["fleet"]["search_robots"])
        self.owner.snapshot()
        phases=[]
        self.node.publish.side_effect=lambda:phases.append(self.owner.snapshot()['robot1'])
        def stopped(robot, deadline):
            self.assertEqual(robot,'robot1')
            calls=[args[1] for args,kwargs in self.owner.call.call_args_list]
            self.assertIn('/robot1/navigation_authority/stop',calls)
            self.assertNotIn('/robot1/lifecycle_manager_navigation/manage_nodes',calls)
        self.owner.wait_stopped.side_effect=stopped
        self.owner.set_enabled('robot1',False)
        self.assertEqual(phases[0]['phase'],'DISABLING')
        self.assertFalse(phases[0]['enabled'])
        self.assertEqual(phases[-1]['phase'],'STANDBY')

    def test_failed_activation_stops_owned_navigation_and_reports_error(self):
        self.runtime.localization_state.return_value=dict(ready=True,active_robots=self.config["fleet"]["search_robots"])
        def call(kind, name, request, *args, **kwargs):
            if name.endswith('/controller_server/get_state'):
                raise TimeoutError('controller unavailable')
            return SimpleNamespace(current_state=SimpleNamespace(id=3))
        self.owner.call.side_effect=call
        response=self.owner.request('robot4',SetBool.Request(data=True),SetBool.Response())
        self.assertFalse(response.success)
        self.assertNotIn('robot4',self.owner.processes)
        self.assertEqual(self.runtime.stop_process.call_count,2)
        self.assertFalse(self.owner.snapshot()['robot4']['enabled'])
        self.assertIn('controller unavailable',self.owner.snapshot()['robot4']['error'])


class LifecycleRepair(unittest.TestCase):
    setUp = StandbyRuntime.setUp
    call = StandbyRuntime.call
    def test_slam_backend_is_checked_instead_of_amcl(self):
        self.config['localization']={'backend':'slam'}
        self.runtime.localization_state.return_value=dict(ready=True,active_robots=['robot1'])
        self.owner.set_enabled('robot1',True)
        names=[a[1] for a,k in self.owner.call.call_args_list]
        self.assertIn('/robot1/slam_localization/get_state',names)
        self.assertNotIn('/robot1/amcl/get_state',names)

    def test_enable_repairs_cleaned_navigation_without_relaunch(self):
        self.runtime.localization_state.return_value=dict(ready=True,active_robots=['robot1'])
        for name in self.owner.navigation_nodes('robot1'):
            self.states['/robot1/'+name+'/get_state']=1
        self.owner.request('robot1',SetBool.Request(data=True),SetBool.Response())
        self.assertTrue(self.owner.snapshot()['robot1']['enabled'])
        self.assertEqual(self.states['/robot1/controller_server/get_state'],3)
        self.runtime.launch.assert_not_called()

    def test_restart_preserves_localization_and_marks_unavailable(self):
        self.runtime.localization_state.return_value=dict(ready=True,active_robots=['robot1'])
        snapshots=[]
        self.node.publish.side_effect=lambda:snapshots.append(self.owner.snapshot()['robot1'])
        result=self.owner.restart_request('robot1',Trigger.Response())
        self.assertTrue(result.success,result.message)
        names=[a[1] for a,k in self.owner.call.call_args_list]
        self.assertFalse(any('localization' in name or 'perception' in name for name in names))
        self.assertFalse(snapshots[0]['enabled'])
        self.assertTrue(snapshots[-1]['enabled'])
        self.owner.wait_stopped.assert_called_once()

    def test_failed_restart_keeps_robot_unavailable(self):
        self.runtime.localization_state.return_value=dict(ready=True,active_robots=['robot1'])
        self.owner.navigation_lifecycle=Mock(side_effect=TimeoutError('server missing'))
        result=self.owner.restart_request('robot1',Trigger.Response())
        self.assertFalse(result.success)
        self.assertFalse(self.owner.snapshot()['robot1']['enabled'])
        self.assertEqual(self.owner.snapshot()['robot1']['phase'],'ERROR')

    def test_mixed_states_complete_reset_when_manager_reset_returns_false(self):
        self.states['/robot1/controller_server/get_state']=2
        self.states['/robot1/planner_server/get_state']=1
        original=self.call
        def call(kind,name,request,*args,**kwargs):
            if kind is ManageLifecycleNodes and request.command==request.RESET:
                return SimpleNamespace(success=False)
            return original(kind,name,request,*args,**kwargs)
        self.owner.call.side_effect=call
        self.owner.navigation_lifecycle('robot1',float('inf'),restart=True)
        self.assertTrue(all(self.states['/robot1/'+n+'/get_state']==3 for n in self.owner.navigation_nodes('robot1')))


class RuntimeQueryRetry(unittest.TestCase):
    def test_lost_state_reply_retries_without_replaying_mutations(self):
        from concurrent.futures import Future
        from unittest.mock import patch
        import time
        for kind, expected in ((GetState, 2), (Trigger, 1)):
            with self.subTest(kind=kind):
                first, second = Future(), Future()
                second.set_result(SimpleNamespace(success=True))
                client = Mock()
                client.service_is_ready.return_value = True
                client.call_async.side_effect = [first, second]
                node = SimpleNamespace(create_client=Mock(return_value=client),
                                       destroy_client=Mock(), stopping=threading.Event())
                owner = SimpleNamespace(node=node, group=None, config={
                    'stage_management': {'lifecycle_query_timeout_s': .001}})
                if kind is GetState:
                    RobotRuntime.call(owner, kind, '/state', kind.Request(), time.monotonic()+.2)
                    self.assertTrue(first.cancelled())
                else:
                    with self.assertRaises(TimeoutError):
                        RobotRuntime.call(owner, kind, '/command', kind.Request(), time.monotonic()+.03)
                self.assertEqual(client.call_async.call_count, expected)
                node.destroy_client.assert_called_once_with(client)

    def test_shutdown_interrupts_pending_query(self):
        from concurrent.futures import Future
        import time
        client = Mock()
        client.service_is_ready.return_value = True
        client.call_async.return_value = Future()
        stopping = threading.Event()
        client.call_async.side_effect = lambda _: (stopping.set() or Future())
        node = SimpleNamespace(create_client=Mock(return_value=client),
                               destroy_client=Mock(), stopping=stopping)
        owner = SimpleNamespace(node=node, group=None, config={})
        with self.assertRaisesRegex(RuntimeError, 'runtime stopping'):
            RobotRuntime.call(owner, GetState, '/state', GetState.Request(), time.monotonic()+30)
        node.destroy_client.assert_called_once_with(client)


if __name__=='__main__':unittest.main()
