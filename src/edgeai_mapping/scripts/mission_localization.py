"""Mission-owned localization: hand over once, remain alive through rescue tasks."""
import argparse
import base64
from edgeai_runtime.clock_config import ros_time_argument
import json
from pathlib import Path
import signal
import subprocess
import sys
import zlib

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
            encoding=payload.get('encoding')
            if encoding not in ('base64','zlib+base64'):raise RuntimeError('Unsupported graph transport encoding')
            for ext in ('.posegraph','.data'):
                data=base64.b64decode(payload[ext],validate=True)
                if encoding=='zlib+base64':data=zlib.decompress(data)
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


def global_priors(node, mission):
    """Prior-free pose per localization robot from one scan matched against the saved map."""
    import math
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from edgeai_mapping.global_localization import load_map, localize, scan_points
    fleet=mission['fleet']
    occupied,free,resolution,origin=load_map(node.directory/'cooperative-map.yaml')
    # On R1 (remote_execution) the runtime subscribes only to relayed quality, not
    # scans; take one scan per robot through temporary subscriptions.
    scans={}
    subscriptions=[node.create_subscription(LaserScan,'/'+(ns+'/' if ns else '')+'scan',
                                            lambda message,n=ns:scans.__setitem__(n,message),qos_profile_sensor_data)
                   for ns in node.localization_namespaces]
    try:
        node.wait(lambda:all(ns in scans for ns in node.localization_namespaces),
                  node.c.get('handover_capture_timeout_s',45.))
    finally:
        for subscription in subscriptions:node.destroy_subscription(subscription)
    settings=node.c.get('global_localization',{})
    poses=[]
    for robot,ns in zip(fleet['localization_robots'],node.localization_namespaces):
        scan=scans[ns]
        laser=[]
        def mount():
            try:transform=node.buffer.lookup_transform(fleet['robots'][robot]['base_frame'],scan.header.frame_id,Time())
            except Exception:return False
            t,q=transform.transform.translation,transform.transform.rotation
            laser[:]=[t.x,t.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
            return True
        node.wait(mount,10.)
        points=scan_points(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,laser)
        result=localize(occupied,free,resolution,origin,points,laser_xy=laser[:2],**settings)
        node.event('GLOBAL_LOCALIZATION',robot=robot,**result)
        if not result['accepted']:
            raise RuntimeError('Global localization failed for '+robot+': '+result['reason'])
        poses.append(result['pose'])
    return poses


def prepare_localization(node, mission):
    """Preserve the final-map priors across bounded startup retries."""
    from edgeai_runtime.geometry import compose, relative
    from edgeai_mapping.localization_runtime import pose_value
    from edgeai_runtime.mission_fleet import localization_priors
    d=node.directory
    required=set(node.c.get('required_localization_namespaces',node.localization_namespaces))
    prior=d/'localization-handover.json'
    # On retry both old publishers may already be stopped. The saved map is
    # loaded by the new map_server; requiring a live /map here would deadlock.
    # Prior-free resume reads the saved map file itself; /map only starts later.
    fresh=bool(mission.get('resume',{}).get('fresh_localization'))
    node.wait(lambda:(prior.exists() or node.map is not None or fresh) and node.now()>0 and
              all(ns in node.odom for ns in required),
              node.c.get('handover_capture_timeout_s',45.))
    if fresh and not prior.exists():
        # Prior-free: each robot's pose comes from matching its scan against the
        # saved map. Saved with current odometry so retries compose as usual.
        poses=global_priors(node,mission)
        saved=dict(namespaces=list(node.localization_namespaces),poses=poses,
                   odom={ns:pose_value(node.odom[ns].pose.pose) for ns in node.localization_namespaces if ns in node.odom})
        tmp=prior.with_suffix('.tmp');tmp.write_text(json.dumps(saved));tmp.replace(prior)
    if prior.exists():
        saved=json.loads(prior.read_text())
        if saved['namespaces']!=list(node.localization_namespaces):
            raise RuntimeError('Localization retry robot set changed')
        # A saved prior is only valid with this robot's odometry change since the
        # save. Without current odometry it may be stale (resumed session: robot4
        # had moved 0.5 m/154 deg), so wait for every robot that has a saved odom.
        tracked=set(saved['odom'])&set(node.localization_namespaces)
        try:node.wait(lambda:all(ns in node.odom for ns in tracked),
                      node.c.get('handover_capture_timeout_s',45.))
        except RuntimeError as error:
            if str(error)!='Cooperative phase timeout' or not required<=set(node.odom):raise
            node.event('HANDOVER_STALE_PRIOR',robots=sorted(tracked-set(node.odom)))
        # Localization recovery may have rotated since the saved prior.
        poses=[compose(p,relative(saved['odom'][ns],pose_value(node.odom[ns].pose.pose)))
               if ns in saved['odom'] and ns in node.odom else p
               for ns,p in zip(node.localization_namespaces,saved['poses'])]
    else:
        node.finalize_targets()
        poses=[]
        def capture():
            try:
                fleet=mission['fleet']
                current={robot:node.tf_pose(fleet['robots'][robot]['base_frame']) for robot in fleet['mapping_robots']}
                odom={robot:pose_value(node.odom[fleet['robots'][robot]['namespace']].pose.pose)
                      for robot in fleet['localization_robots'] if robot in node.odom}
                ref=d/'mission-reference.json'
                selected=localization_priors(fleet,current,odom,json.loads(ref.read_text()) if ref.exists() else None,
                    allow_unobserved=set(fleet['localization_robots'])-required)
                poses[:]=[selected[r] for r in fleet['localization_robots']]
                return True
            except TransformException:return False
        node.wait(capture,node.c.get('handover_capture_timeout_s',45.))
        # Save while SLAM still publishes TF. A failed localization start must not need
        # a now-finalized SLAM service to recreate its priors.
        saved=dict(namespaces=list(node.localization_namespaces),poses=poses,
                   odom={ns:pose_value(node.odom[ns].pose.pose) for ns in node.localization_namespaces if ns in node.odom})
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
    # A resumed session copied the finalized map/graph and never ran SLAM.
    if not mission.get('resumed_from'):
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
                    manages_localization=True,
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
                if robot not in active and not client.service_is_ready():
                    node.event('STANDBY_UNAVAILABLE',robot=robot,operation='perception disabled')
                    continue
                if robot in active and mission.get('resumed_from'):
                    # Perception starts with mapping, which a resumed session skips;
                    # rescue then uses the copied, frozen target registry. Starting a
                    # fresh detector would overwrite that registry with an empty one.
                    try:node.wait(client.service_is_ready,3.)
                    except RuntimeError:
                        node.event('RESUMED_PERCEPTION_UNAVAILABLE',robot=robot)
                        continue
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
