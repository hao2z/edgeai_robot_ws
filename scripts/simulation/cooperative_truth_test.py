#!/usr/bin/env python3
"""Standalone cooperative rescue test using a static truth map and AMCL poses."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml
from ament_index_python.packages import get_package_share_directory

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/ros'))
from language import language
sys.path[:0]=[str(ROOT/'src/edgeai_simulation/launch'),str(ROOT/'src/edgeai_simulation/tools')]
from simulation_support import make_world
from generate_navigation_truth_map import generate


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,required=True)
    parser.add_argument('--params',type=Path,required=True)
    parser.add_argument('--duration',type=float,default=600.)
    parser.add_argument('--domain',type=int,default=86)
    parser.add_argument('--filter-check',action='store_true',help='Compare raw and filtered SLAM in the initial robot arrangement')
    args=parser.parse_args();os.environ['EDGEAI_LANGUAGE']=language();directory=args.directory.resolve();directory.mkdir(parents=True,exist_ok=True)
    if args.duration<=0:parser.error('Invalid time budget')
    nav=yaml.safe_load(args.params.read_text())
    # Use current shared costmap layers when replaying an older controller snapshot.
    shared=yaml.safe_load((ROOT/'src/edgeai_navigation/config/nav2_common.yaml').read_text())
    global_params=nav['global_costmap']['global_costmap']['ros__parameters']
    global_params['plugins']=shared['global_costmap']['global_costmap']['ros__parameters']['plugins']
    global_params['obstacle_layer']=shared['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']
    # Include the recent map/odom recovery-frame fix in older runtime snapshots.
    nav['behavior_server']['ros__parameters']['local_frame']=nav['local_costmap']['local_costmap']['ros__parameters']['global_frame']
    nav['behavior_server']['ros__parameters']['global_frame']=nav['global_costmap']['global_costmap']['ros__parameters']['global_frame']
    if not args.filter_check:
        navigation=ROOT/'src/edgeai_navigation'
        sys.path.insert(0,str(navigation/'scripts'))
        from fleet_config import configure_peer_costmaps
        peer=yaml.safe_load((navigation/'config/peer_costmap.yaml').read_text())
        coop=yaml.safe_load((ROOT/'src/edgeai_mission/config/cooperative_rescue.yaml').read_text())
        localization=yaml.safe_load((ROOT/'src/edgeai_mapping/config/fleet_localization.yaml').read_text())
        localization.update(peer_costmap=peer,backend='amcl',localization_namespaces=['robot1','robot2'],
                            reused_navigation=['robot1'])
        (directory/'fleet-localization-config.yaml').write_text(yaml.safe_dump(localization))
        configure_peer_costmaps(nav,'robot1',peer, ('robot1','robot2'))
    from edgeai_nav.fleet_config import namespaced_config
    src_ns='robot1' if nav['bt_navigator']['ros__parameters'].get('robot_base_frame','').startswith('robot1/') else ''
    nav=namespaced_config(nav,'robot1',source_namespace=src_ns)
    (directory/'nav2-runtime.yaml').write_text(yaml.safe_dump(nav,sort_keys=False))
    share=ROOT/'src/edgeai_simulation';targets=ROOT/'config/arenas/targets_midterm.yaml'
    world=directory/'truth-world.sdf';make_world(share,targets,world,share/'worlds/midterm.sdf')
    generate(world,directory/'cooperative-map')
    data=yaml.safe_load(targets.read_text())
    if not args.filter_check:
        cooperative_target, = [target for target in data['targets'] if target['type']=='cooperative']
        coop['target_id'] = cooperative_target['id']
    (directory/'cooperative-targets.json').write_text(json.dumps(dict(frame_id="map",targets=[
        dict(id=t['id'],type=t['type'],x=t['pose'][0],y=t['pose'][1],yaw=t['pose'][5],
             confirmed=True,spread_m=0.,observations=1,source='specified arena coordinates')
        for t in data['targets']]),indent=2))
    robots=yaml.safe_load((ROOT/'config/arenas/robots_midterm.yaml').read_text())
    # First robot starts near the single-robot rescue position.
    if not args.filter_check:robots['robots'][0]['pose']=[1.,3.65,.01,0.,0.,1.5707963267948966]
    (directory/'robots.yaml').write_text(yaml.safe_dump(robots))
    (directory/'cooperative-test-initial.json').write_text(json.dumps([
        [r['pose'][0],r['pose'][1],r['pose'][5]] for r in robots['robots']]))
    rviz_env=dict(os.environ,EDGEAI_COOPERATIVE_RESCUE='true')
    controller='rpp' if 'RegulatedPurePursuitController' in json.dumps(nav) else 'dwb'
    subprocess.run([sys.executable,str(ROOT/'scripts/ros/prepare_session_rviz.py'),
        str(ROOT/'src/edgeai_exploration/rviz/exploration.rviz'),str(directory/'cooperative.rviz'),
        str(not args.filter_check).lower(),controller,str(directory/'nav2-runtime.yaml')],env=rviz_env,check=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain),GZ_PARTITION=f'edgeai_cooperative_{args.domain}_{os.getpid()}',
        EDGEAI_TRUTH_DIRECTORY=str(directory),PROJECT_ROOT=str(ROOT),
        CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>')
    record=dict(pid=os.getpid(),start_ticks=Path('/proc/self/stat').read_text().split()[21],language=language(),
                directory=str(directory),domain=args.domain,partition=os.environ['GZ_PARTITION'],profile='cooperative-truth-test',params_source=str(args.params))
    registration=ROOT/f'runtime/exploration-{args.domain}.json';registration.write_text(json.dumps(record,indent=2))
    (directory/'session.json').write_text(json.dumps(record,indent=2));(ROOT/'runtime/latest-session.txt').write_text(str(directory)+'\n')
    processes=[];logs=[];stream_process=None
    def launch(name,command,*,console=False):
        log=(directory/(name+'.log')).open('a');logs.append(log)
        if console:
            command=['python3','-u',str(ROOT/'scripts/ros/stream_session_logs.py'),str(directory)]
            child=subprocess.Popen(command,stderr=log,start_new_session=True)
            processes.append(child);return child
        child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);processes.append(child);return child
    signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
    result=1;bootstrap=None;ros_started=False;startup_phase='launch'
    try:
        launch('sim',['ros2','launch','edgeai_simulation','simulation_real.launch.py','robot_count:=2',
            'gui:=true','rviz:=false','slam:='+str(args.filter_check).lower(),'navigation_test:=false',
            'robots_file:='+str(directory/'robots.yaml'),'world_file:='+str(share/'worlds/midterm.sdf'),'targets_file:='+str(targets),'truth:=true'])
        if args.filter_check:
            launch('nav',['ros2','launch','edgeai_navigation','managed_navigation.launch.py','params_file:='+str(directory/'nav2-runtime.yaml')])
            raw_params=yaml.safe_load((Path(get_package_share_directory('edgeai_mapping'))/'config/slam_toolbox.yaml').read_text())['slam_toolbox']['ros__parameters']
            raw_params.update(use_sim_time=True,map_frame='map',odom_frame='robot1/odom',base_frame='robot1/base_footprint',
                              scan_topic='/robot1/scan',transform_publish_period=0.)
            path=directory/'raw-slam.yaml';path.write_text(yaml.safe_dump({'raw_slam':{'ros__parameters':raw_params}}))
            launch('raw-slam',['ros2','run','slam_toolbox','async_slam_toolbox_node','--ros-args','-r','__node:=raw_slam',
                '-r','/map:=/map_raw','-r','/map_metadata:=/map_raw_metadata','--params-file',str(path)])
            launch('raw-manager',['ros2','run','nav2_lifecycle_manager','lifecycle_manager','--ros-args','-r','__node:=raw_slam_manager',
                '-p','use_sim_time:=true','-p','autostart:=true','-p','node_names:=[raw_slam]','-p','bond_timeout:=0.0'])
            launch('rviz',['rviz2','-d',str(directory/'cooperative.rviz'),'--ros-args','-p','use_sim_time:=true'])
            verifier=launch('filter-check',['python3','-u',str(ROOT/'tests/simulation/check_fleet_filter_live.py'),
                '--directory',str(directory),'--ros-args','-p','use_sim_time:=true'])
            # Allow actual GUI initialization before asking the Windows observer.
            time.sleep(8.);(directory/'ready').touch()
            result=verifier.wait(timeout=args.duration)
            print((directory/'filter-result.json').read_text(),flush=True)
            return result
        launch('nav',['ros2','launch','edgeai_navigation','managed_navigation.launch.py','params_file:='+str(directory/'nav2-runtime.yaml')])
        launch('authority',['python3','-u',str(ROOT/'src/edgeai_navigation/scripts/navigation_authority.py'),'--mode','MANUAL',
            '--directory',str(directory),'--tree',nav['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'],
            '--ros-args','-r','__ns:=/robot1','-p','use_sim_time:=true'])
        # Keep the same live log reducer, diagnostics and ROS monitor as the
        # normal mission entry. The test-specific files remain raw evidence.
        for name in ('rosout','alignment','cooperative','cooperative-nav','mission','target-search','rescue','nav','authority','rviz'):
            (directory/(name+'.log')).touch(exist_ok=True)
        launch('rosout',['python3','-u',str(ROOT/'scripts/ros/monitor_ros.py')])
        launch('alignment',['python3','-u',str(ROOT/'scripts/ros/navigation_diagnostics.py'),
            '--ros-args','-p','use_sim_time:=true','-p','static_map:=true',
            '-p','cooperative:=true','-p','log_directory:='+str(directory)])
        launch('rviz',['rviz2','-d',str(directory/'cooperative.rviz'),'--ros-args','-p','use_sim_time:=true'])
        stream_process=launch('stream-errors',[],console=True)
        import rclpy
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        rclpy.init(args=['--ros-args','-p','use_sim_time:=true']);ros_started=True
        coop=dict(coop,execution_timeout_s=min(coop['execution_timeout_s'],args.duration))
        bootstrap=LocalizationRuntime(directory,dict(localization,**coop),node_name='static_navigation_support')
        startup_phase='AMCL activation and coarse initial poses'
        with (directory/'cooperative.log').open('a') as bootstrap_log:
            previous_stderr=os.dup(2)
            try:
                os.dup2(bootstrap_log.fileno(),2)
                poses=json.loads((directory/'cooperative-test-initial.json').read_text())
                bootstrap.deadline=time.monotonic()+args.duration
                bootstrap.start_localization(dict(zip(bootstrap.localization_namespaces,poses)))
                startup_phase='navigation lifecycle readiness'
                bootstrap.wait_navigation_active()
                startup_phase='dual AMCL convergence'
                bootstrap.localize()
                bootstrap.sequences.clear()
                bootstrap.finish_initialization()
            finally:
                os.dup2(previous_stderr,2);os.close(previous_stderr)
        # Exercise the same task Action and behavior tree as the default mission.
        from ament_index_python.packages import get_package_prefix
        import rclpy
        from rclpy.action import ActionClient
        from edgeai_interfaces.action import ExecuteTask
        task_tree=directory/'cooperative_rescue-task.xml'
        task_tree.write_text((ROOT/'src/edgeai_mission/config/tasks/fleet_rescue.xml').read_text())
        normal_profile = ROOT/'src/edgeai_mission/config/single_rescue_midterm.yaml'
        (directory/'rescue-config.yaml').write_text(normal_profile.read_text())
        (directory/'cooperative-rescue-config.yaml').write_text(yaml.safe_dump(coop))
        settings=dict(directory=str(directory),project_root=str(ROOT),cooperative_static_test=True,external_navigation=True,
            required_targets=[dict(id=coop['target_id'],type='cooperative')],
            execution_timeout_s=args.duration,task_timeout_s=dict(cooperative_rescue=args.duration),
            task_trees=dict(cooperative_rescue=str(task_tree)),
            unit_worker_script=str(ROOT/'src/edgeai_mission/scripts/task_units.py'))
        from edgeai_runtime.mission_fleet import fleet_layout
        settings['fleet']=fleet_layout(True,{'robot1':[0.,0.,0.],'robot2':[0.,-.6,0.]},1)
        config=directory/'mission-runtime.json';config.write_text(json.dumps(settings,indent=2))
        binary=Path(get_package_prefix('edgeai_mission'))/'lib/edgeai_mission/task_executor'
        launch('cooperative_rescue-task',[str(binary),'--ros-args','-p','config:='+str(config),'-p','task_name:=cooperative_rescue'])
        time.sleep(8.);(directory/'ready').touch();print('COOPERATIVE TRUTH TEST '+str(directory),flush=True)
        peer=rclpy.create_node('cooperative_test_client')
        try:
            client=ActionClient(peer,ExecuteTask,'/mission/tasks/cooperative_rescue/execute')
            if not client.wait_for_server(timeout_sec=10.):raise RuntimeError('cooperative rescue task server unavailable')
            end=time.monotonic()+args.duration
            def wait(future):
                while not future.done() and time.monotonic()<end:
                    rclpy.spin_once(peer,timeout_sec=.025);rclpy.spin_once(bootstrap,timeout_sec=.025)
                if not future.done():raise subprocess.TimeoutExpired('cooperative rescue task Action',args.duration)
                return future.result()
            handle=wait(client.send_goal_async(ExecuteTask.Goal(
                task_id=directory.name+':cooperative_rescue',target_ids=[coop['target_id']])))
            if not handle.accepted:raise RuntimeError('cooperative rescue task rejected')
            terminal=wait(handle.get_result_async())
            result=0 if terminal.status==4 and terminal.result.success else 1
            (directory/'task-action-result.json').write_text(json.dumps(dict(success=result==0,reason=terminal.result.reason,result_json=terminal.result.result_json)))
            print((directory/'task-action-result.json').read_text(),flush=True)
        finally:peer.destroy_node()
    except subprocess.TimeoutExpired:
        print('Test wall timeout',flush=True)
    except KeyboardInterrupt:
        print('Test interrupted',flush=True)
    except RuntimeError as error:
        print(f'Test failed: {error}',flush=True)
        failure=dict(success=False,phase=startup_phase,reason=str(error))
        if bootstrap is not None:failure['localization']=bootstrap.localization_diagnostics()
        (directory/'startup-failure.json').write_text(json.dumps(failure,indent=2))
    finally:
        # Capture while both robots, shared map and diagnostic displays are alive.
        (directory/'final-capture').touch()
        capture_end=time.monotonic()+(12. if os.environ.get('EDGEAI_CAPTURE_ACK')=='true' else 0.)
        while not (directory/'capture-finished').exists() and time.monotonic()<capture_end:time.sleep(.2)
        (directory/'stopping').touch()
        if bootstrap is not None:
            # A localization cleanup error must not leave the simulator alive.
            try:bootstrap.close()
            except Exception as error:
                print(f'Navigation cleanup: {error}',flush=True)
                if bootstrap.process is not None:processes.append(bootstrap.process)
            bootstrap.destroy_node()
        if ros_started:
            import rclpy
            if rclpy.ok():rclpy.shutdown()
        for child in reversed(processes):
            if child is stream_process:continue
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:child.wait(timeout=12.)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid,signal.SIGTERM)
                    try:child.wait(timeout=5.)
                    except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        if stream_process is not None:
            (directory/'stream.stop').touch()
            try:stream_process.wait(timeout=5.)
            except subprocess.TimeoutExpired:stream_process.terminate()
        for log in logs:log.close()
        registration.unlink(missing_ok=True);(directory/'exit-code.txt').write_text(str(result))
    return result


if __name__=='__main__':raise SystemExit(main())
