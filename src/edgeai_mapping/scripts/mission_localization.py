"""Mission-owned localization: hand over once, remain alive through rescue tasks."""
import argparse
import base64
from edgeai_runtime.clock_config import ros_time_argument
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from tf2_ros import TransformException
import yaml


def write_state(directory, **data):
    path=directory/'localization-state.json';tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data));tmp.replace(path)


def start_localization_budget(node, timeout):
    # A newly created simulated clock is zero until its first /clock callback.
    # Anchor the ROS budget after that callback, including on late-stage retries.
    node.deadline=float('inf')
    node.wait(lambda:node.now()>0,timeout)
    node.deadline=node.now()+timeout


def save_localization_graph(node):
    from slam_toolbox.srv import SerializePoseGraph

    graph = node.directory/'localization-graph'
    ready = graph.with_suffix('.ready')
    files = [graph.with_suffix(ext) for ext in ('.posegraph', '.data')]
    if ready.is_file() and all(path.is_file() and path.stat().st_size for path in files):
        return
    # Distributed SLAM saves the reference graph on its robot, then transfers bytes.
    # A pathname on R1 or another robot is never treated as a local file.
    if getattr(node,'distributed_mapping',False):
        from std_srvs.srv import Trigger
        client=node.create_client(Trigger,'/slam_toolbox/export_graph')
        try:
            response=node.service(client,Trigger.Request(),60.)
            if not response.success:raise RuntimeError(response.message)
            payload=json.loads(response.message)
            if payload.get('encoding')!='base64':raise RuntimeError('Unsupported graph transport encoding')
            for ext in ('.posegraph','.data'):
                data=base64.b64decode(payload[ext],validate=True)
                if not data:raise RuntimeError('Empty reference graph '+ext)
                graph.with_suffix(ext).write_bytes(data)
            ready.touch()
            node.event('LOCALIZATION_GRAPH_SAVED',graph=str(graph),transport='ROS')
            return
        finally:node.destroy_client(client)
    client = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    try:
        result = node.service(client, SerializePoseGraph.Request(filename=str(graph)), 30.)
        if result.result != SerializePoseGraph.Response.RESULT_SUCCESS or not all(
                path.is_file() and path.stat().st_size for path in files):
            raise RuntimeError('Final SLAM pose graph could not be saved')
        ready.touch()
        node.event('LOCALIZATION_GRAPH_SAVED', graph=str(graph))
    finally:
        node.destroy_client(client)


def prepare_localization(node, mission):
    """Preserve the final-map priors across bounded startup retries."""
    from edgeai_runtime.geometry import compose, relative
    from edgeai_mapping.localization_runtime import pose_value
    from edgeai_runtime.mission_fleet import localization_priors
    d=node.directory
    prior=d/'localization-handover.json'
    # On retry both old publishers may already be stopped. The saved map is
    # loaded by the new map_server; requiring a live /map here would deadlock.
    node.wait(lambda:(prior.exists() or node.map is not None) and node.now()>0 and
              all(ns in node.odom for ns in node.localization_namespaces),
              node.c.get('handover_capture_timeout_s',45.))
    if prior.exists():
        saved=json.loads(prior.read_text())
        if saved['namespaces']!=list(node.localization_namespaces):
            raise RuntimeError('Localization retry robot set changed')
        # Localization recovery may have rotated since the saved prior.
        poses=[compose(p,relative(saved['odom'][ns],pose_value(node.odom[ns].pose.pose)))
               for ns,p in zip(node.localization_namespaces,saved['poses'])]
    else:
        node.finalize_targets()
        poses=[]
        def capture():
            try:
                fleet=mission['fleet']
                current={robot:node.tf_pose(fleet['robots'][robot]['base_frame']) for robot in fleet['mapping_robots']}
                odom={robot:pose_value(node.odom[fleet['robots'][robot]['namespace']].pose.pose)
                      for robot in fleet['localization_robots']}
                ref=d/'mission-reference.json'
                selected=localization_priors(fleet,current,odom,json.loads(ref.read_text()) if ref.exists() else None)
                poses[:]=[selected[r] for r in fleet['localization_robots']]
                return True
            except TransformException:return False
        node.wait(capture,node.c.get('handover_capture_timeout_s',45.))
        # Save while SLAM still publishes TF. A failed localization start must not need
        # a now-finalized SLAM service to recreate its priors.
        saved=dict(namespaces=list(node.localization_namespaces),poses=poses,
                   odom={ns:pose_value(node.odom[ns].pose.pose) for ns in node.localization_namespaces})
        tmp=prior.with_suffix('.tmp');tmp.write_text(json.dumps(saved));tmp.replace(prior)
    node.event('HANDOVER',initial_poses=poses,owner='mission')
    # The map file and its target registry share the finalized graph coordinates.
    if not (d/'cooperative-map.yaml').exists():
        result=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',str(d/'cooperative-map'),
            '--ros-args','-p',ros_time_argument(mission)],capture_output=True,text=True,timeout=30.)
        (d/'cooperative-map-save.log').write_text(result.stdout+result.stderr)
        if result.returncode:raise RuntimeError('Final localization map save failed')
    registry=json.loads((d/'targets.json').read_text())
    if not registry.get('map_binding',{}).get('finalized'):
        raise RuntimeError('Localization requires finalized map targets')
    (d/'cooperative-targets.json').write_text(json.dumps(registry,indent=2))
    if getattr(node,'backend','amcl')=='slam':
        save_localization_graph(node)
    node.stop_slam()
    node.start_localization(dict(zip(node.localization_namespaces,poses)))


def run(mission):
    root=Path(mission['project_root']);d=Path(mission['directory'])
    sys.path[:0]=[str(root/'src/edgeai_mission'), str(root/'src/edgeai_runtime'), str(root/'src/edgeai_mapping'),str(root/'src/edgeai_navigation')]
    from edgeai_mapping.localization_runtime import LocalizationRuntime
    from edgeai_runtime.mission_fleet import configured_fleet
    settings_path = d/'fleet-localization-config.yaml'
    if not settings_path.is_file():
        settings_path = root/'src/edgeai_mapping/config/fleet_localization.yaml'
    settings=yaml.safe_load(settings_path.read_text())
    if 'peer_costmap' not in settings:
        settings['peer_costmap']=yaml.safe_load((root/'src/edgeai_navigation/config/peer_costmap.yaml').read_text())
    mission=dict(mission,fleet=configured_fleet(mission))
    fleet=mission['fleet']
    namespaces=[fleet['robots'][r]['namespace'] for r in fleet['localization_robots']]
    required=list(fleet['search_robots'])
    if not required:raise ValueError('Localization handover requires explicitly selected search robots')
    settings.update(required_localization_namespaces=[fleet['robots'][r]['namespace'] for r in required],
                    joint_mapping=mission.get('joint_mapping',False),
                    localization_namespaces=namespaces,
                    navigation_robots=list(dict.fromkeys(fleet['running_navigation_robots']+fleet['search_robots'])),
                    reused_navigation=fleet['running_navigation_robots'])
    rclpy.init(args=['--ros-args','-p',ros_time_argument(mission)])
    node=LocalizationRuntime(d,settings,node_name='mission_localization')
    node.distributed_mapping=mission.get('deployment',{}).get('mode')=='distributed'
    node.mission_localization=True
    node.defer_localization_initialization=True
    def stop(*_):node.stop_requested=True
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    try:
        write_state(d,ready=False,phase='STARTING')
        start_localization_budget(node,mission.get('localization',{}).get('startup_timeout_s',600.))
        for step,operation in (
                ('capture_and_launch',lambda:prepare_localization(node,mission)),
                ('activate_localizers',node.activate_localization),
                ('wait_navigation',node.wait_navigation_active),
                ('acquire_authorities',node.acquire_localization_navigation),
                ('converge',node.localize)):
            write_state(d,ready=False,phase='STARTING',step=step)
            node.event('HANDOVER_PHASE',step=step)
            operation()
        node.sequences.clear()  # Task workers acquire their own control next.
        node.finish_initialization()
        if mission.get('deployment',{}).get('mode')=='distributed':
            # After initialization each robot's telemetry owns its live peer pose.
            node.peer_poses_enabled=False
        # Only selected participants gate handover. Other registered vehicles
        # retain their seeds and are initialized when explicitly enabled.
        from nav2_msgs.srv import ManageLifecycleNodes
        from std_srvs.srv import SetBool
        active=set(fleet['search_robots'])
        for robot in fleet['localization_robots']:
            client=node.create_client(SetBool,'/'+robot+'/perception/set_enabled')
            try:
                result=node.service(client,SetBool.Request(data=robot in active),15.)
                if not result.success:raise RuntimeError('Perception activation failed: '+robot)
            finally:node.destroy_client(client)
            if robot in active:continue
            names=(['/'+robot+'/localization_manager/manage_nodes']
                   if fleet['robots'][robot]['namespace'] in settings['required_localization_namespaces'] else [])
            if robot in settings['navigation_robots']:
                names.append('/'+robot+'/lifecycle_manager_navigation/manage_nodes')
                names.append('/'+robot+'/lifecycle_manager_recovery/manage_nodes')
            for name in names:
                client=node.create_client(ManageLifecycleNodes,name)
                try:
                    response=node.service(client,ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.PAUSE),20.)
                    if not response.success:raise RuntimeError('Could not pause standby robot: '+robot)
                finally:node.destroy_client(client)
            client=node.create_client(SetBool,'/'+robot+'/localization_scan_filter/set_enabled')
            try:
                if client.service_is_ready():node.service(client,SetBool.Request(data=False),10.)
            finally:node.destroy_client(client)
        node.deadline=float('inf')
        write_state(d,ready=True,phase='READY',backend=node.backend,
                    robots=list(node.localization_namespaces),verified_robots=required,
                    active_robots=sorted(active),sim_time=node.now())
        while rclpy.ok() and not getattr(node,'stop_requested',False):
            if node.process.poll() is not None:raise RuntimeError('Shared localization launch exited')
            rclpy.spin_once(node,timeout_sec=.1)
        return 0
    except (Exception,KeyboardInterrupt) as error:
        write_state(d,ready=False,phase='FAILED',reason=str(error) or 'Interrupted')
        node.get_logger().error('MISSION_LOCALIZATION_FAILED: '+str(error))
        return 1
    finally:
        if getattr(node,'stop_requested',False):write_state(d,ready=False,phase='STOPPING')
        node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',type=Path,required=True)
    args=p.parse_args();raise SystemExit(run(json.loads(args.config.read_text())))
