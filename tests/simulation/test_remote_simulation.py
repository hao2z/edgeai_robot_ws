"""Focused contracts for the remote monitor boundary and source ownership."""
import json
from pathlib import Path
import re
import sys
import tempfile
import unittest
from unittest.mock import patch
from urllib.parse import parse_qs, urlsplit

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'scripts/remote'))
from simulation_routes import routes
from fleet_monitor import prepare_monitor_rviz, open_gui
from simulation_process import alive
from simulation_ctl import run_pipeline, requires_build, wait_for_gui
from types import SimpleNamespace
from mission_commands import Commands
from remote_console import wait_ready


class RemoteSimulationTest(unittest.TestCase):
    def test_shared_monitor_prepares_sim_and_physical_with_explicit_clock(self):
        import yaml
        from scripts.deployment import prepare_monitor
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);(root/'runtime').mkdir()
            (root/'runtime/r1-bridge.key').write_text('test-only')
            for simulated in (True,False):
                directory=root/str(simulated);directory.mkdir()
                (directory/'mission-runtime.json').write_text(json.dumps(dict(
                    use_sim_time=simulated,task2b_interactive=True,fleet=dict(robots=['alpha','beta']))))
                def generate(command,**kwargs):
                    Path(command[3]).write_text(yaml.safe_dump({'Visualization Manager':{'Displays':[
                        {'Topic':{'Value':'/alpha/truth/markers'}},{'Topic':{'Value':'/map'}}]}}))
                with patch.object(prepare_monitor,'ROOT',root),patch.object(prepare_monitor.subprocess,'run',side_effect=generate):
                    prepare_monitor.prepare(directory,physical=not simulated)
                info=json.loads((directory/'monitor-address.json').read_text())['session']
                self.assertEqual(info['robots'],['alpha','beta'])
                self.assertEqual(info['use_sim_time'],simulated)
                self.assertTrue(info['task2b_interactive'])
                displays=yaml.safe_load((directory/'remote-monitor.rviz').read_text())['Visualization Manager']['Displays']
                self.assertEqual(len(displays),2 if simulated else 1)
                if simulated:
                    with self.assertRaisesRegex(ValueError,'use_sim_time=false'):
                        prepare_monitor.prepare(directory,physical=True)

    def test_gui_wait_reports_failed_simulator_before_http_timeout(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory=Path(temporary)
            (directory/'stopping').touch()
            (directory/'sim.log').write_text('[ERROR] No collision-free perturbed start for robot2 after 100 samples\n')
            with self.assertRaisesRegex(RuntimeError,'No collision-free perturbed start for robot2'):
                wait_for_gui(directory,'127.0.0.1',timeout=0.)

    def test_instruction_console_uses_remote_readiness_not_file_sync_timing(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);run=root/'run';run.mkdir()
            owner=Commands(root)
            query=dict(session='run',operation='console_status')
            self.assertEqual(owner.dispatch(query)['state'],'waiting')
            config=run/'mission-runtime.json'
            config.write_text(json.dumps(dict(task2b_interactive=False)))
            self.assertEqual(owner.dispatch(query)['state'],'disabled')
            config.write_text(json.dumps(dict(task2b_interactive=True)))
            self.assertEqual(owner.dispatch(query)['state'],'waiting')
            (run/'task2b-ready').touch();(run/'task2b-round-1').mkdir()
            self.assertEqual(owner.dispatch(query)['state'],'ready')
            (run/'mission-result.json').write_text('{}')
            self.assertEqual(owner.dispatch(query)['state'],'finished')

    def test_waiting_console_does_not_request_inference_before_ready(self):
        from unittest.mock import Mock
        client=Mock()
        client.call.side_effect=[dict(state='waiting',reason='waiting'),dict(state='ready',reason='ready')]
        with patch('remote_console.time.sleep'),patch('builtins.print'):
            self.assertTrue(wait_ready(client))
        self.assertTrue(all(call.args==(dict(operation='console_status'),) for call in client.call.call_args_list))

    def test_launch_batches_privileged_steps_in_one_ssh_invocation(self):
        args=SimpleNamespace(operation='launch',archive=Path('/tmp/source.tar.gz'),session='test',
            arena='rooms',duration=60,domain=198,profile='performance',images=False,costmaps=False,desktop=True)
        with patch('simulation_ctl.command') as command, patch('simulation_ctl.inside',return_value='True'):
            run_pipeline(args)
        calls=[call.args for call in command.call_args_list]
        self.assertEqual([call[2] for call in calls],['sync','install-monitor','build','start','gui'])
        self.assertTrue(all('ssh' not in call and 'sudo' not in call for call in calls))

    def test_existing_parameters_skip_build_but_install_and_cpp_changes_do_not(self):
        self.assertFalse(requires_build('src/edgeai_navigation/config/rpp_controller.yaml'))
        self.assertFalse(requires_build('src/edgeai_perception/scripts/aruco_targets.py'))
        self.assertFalse(requires_build('scripts/llm/task2b-prompt.txt'))
        self.assertTrue(requires_build('src/edgeai_navigation/config/new.yaml',False))
        self.assertTrue(requires_build('src/edgeai_mission/src/mission_coordinator.cpp'))
        self.assertTrue(requires_build('src/edgeai_mission/package.xml'))

    def test_monitor_exports_data_without_reinjecting_authority_or_clock(self):
        remote = routes(['alpha', 'robot4'], 'remote')
        local = routes(['alpha', 'robot4'], 'local')
        self.assertEqual(remote['publishers'], local['subscribers'])
        self.assertEqual(remote['service_servers'],local['service_clients'])
        self.assertEqual(remote['action_servers'],local['action_clients'])
        self.assertEqual(remote['action_clients'],[])
        self.assertEqual(remote['service_clients'],[])
        for endpoint in ('/alpha/bt_navigator/get_state', '/alpha/bt_navigator/change_state',
                         '/alpha/runtime/run_profile'):
            self.assertFalse(any(re.fullmatch(p,endpoint) for p in remote['service_servers']+remote['action_servers']))
        self.assertTrue(any(re.fullmatch(p,'/alpha/navigation_authority/set_goal_heading')
                            for p in remote['service_servers']))
        for topic in ('/clock','/alpha/navigation_authority/state','/alpha/telemetry'):
            self.assertFalse(any(re.fullmatch(p,topic) for p in remote['subscribers']))
        for topic in ('/alpha/goal_pose','/alpha/initialpose','/alpha/cmd_vel'):
            self.assertTrue(any(re.fullmatch(p,topic) for p in remote['subscribers']))
        matches = lambda topic: any(re.fullmatch(r, topic) for r in remote['publishers'])
        self.assertTrue(matches('/robot4/robot_description'))
        self.assertTrue(matches('/alpha/truth/markers'))
        self.assertTrue(matches('/robot1/plan'))
        self.assertTrue(matches('/alpha/camera/image'))
        self.assertTrue(matches('/alpha/cmd_vel'))
        self.assertTrue(any(re.fullmatch(r,'/alpha/camera/image') for r in routes(['alpha'],'remote', images=True)['publishers']))
        with self.assertRaises(ValueError): routes(['../robot'], 'local')

    def test_rviz_keeps_controls_and_rate_panel_without_default_images(self):
        import yaml
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'monitor.rviz'
            path.write_text(yaml.safe_dump({'Panels':[{'Class':'edgeai_navigation_rviz/NavigationPanel'}],
                'Visualization Manager':{'Tools':[{'Class':'rviz_default_plugins/SetGoal'},{'Class':'rviz_default_plugins/MoveCamera'}],
                'Displays':[{'Displays':[{'Topic':{'Value':'/alpha/camera/image'},'Enabled':True}]}]}}))
            prepare_monitor_rviz(path)
            value = yaml.safe_load(path.read_text())
            self.assertEqual(value['Panels'], [{'Class':'edgeai_navigation_rviz/NavigationPanel'}])
            self.assertEqual(len(value['Visualization Manager']['Tools']), 2)
            self.assertFalse(value['Visualization Manager']['Displays'][0]['Displays'][0]['Enabled'])

    def test_pid_reuse_does_not_authorize_stop(self):
        import os
        if not Path('/proc/self/stat').exists(): self.skipTest('Linux process identity')
        ticks = Path('/proc/self/stat').read_text().split()[21]
        self.assertTrue(alive({'pid':os.getpid(),'start_ticks':ticks}))
        self.assertFalse(alive({'pid':os.getpid(),'start_ticks':'invalid'}))

    def test_desktop_passes_token_in_websocket_path(self):
        # noVNC 1.3 forwards the configured path, not a standalone token option.
        with patch('urllib.request.urlopen') as fetch, patch('subprocess.run') as run:
            fetch.return_value.__enter__.return_value.status = 200
            open_gui('127.0.0.1', 'test+credential=')
            command = run.call_args.args[0][-1]
            url = command.removeprefix("Start-Process '").removesuffix("'")
            settings = parse_qs(urlsplit(url).fragment)
            self.assertEqual(parse_qs(urlsplit(settings['path'][0]).query)['token'], ['test+credential='])


if __name__ == '__main__': unittest.main()
