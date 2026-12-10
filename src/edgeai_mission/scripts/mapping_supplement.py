"""Bounded repositioning through existing authority/Nav2; no rescue target logic."""
import json
import math
import time
from pathlib import Path


def resume_exploration(node, robots, timeout_s=25.):
    """Release the active mapper set to the task scheduler in a confirmed stopped state."""
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    root,*peers=robots
    peer_states={}
    subscriptions=[]
    clients={root:node.stop}
    deadline=time.monotonic()+timeout_s
    def receive(robot,message):
        peer_states[robot]=(json.loads(message.data),time.monotonic())
    def wait(predicate, allowance):
        remaining=deadline-time.monotonic()
        if remaining<=0:raise RuntimeError('Task resume confirmation timeout')
        node.wait(predicate,min(allowance,remaining))
    try:
        for robot in peers:
            subscriptions.append(node.create_subscription(String,f'/{robot}/navigation_authority/state',
                lambda message,r=robot:receive(r,message),
                QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
            clients[robot]=node.create_client(Trigger,f'/{robot}/navigation_authority/stop')
        def snapshots():
            return {root:(node.state or {},node.state_received),
                    **{robot:peer_states.get(robot,({},0.)) for robot in peers}}
        wait(lambda:all(clients[name].service_is_ready() and 'command_sequence' in state
             and time.monotonic()-received<2. for name,(state,received) in snapshots().items()),10.)
        sequences={name:state['command_sequence']+1 for name,(state,_) in snapshots().items()}
        requested=time.monotonic()
        mode='STOPPED'
        futures={name:client.call_async(Trigger.Request()) for name,client in clients.items()}
        for name,future in futures.items():
            wait(future.done,10.)
            if not future.result().success:raise RuntimeError(name+': authority rejected '+mode+' resume')
        def resumed():
            ready=True
            for name,(state,received) in snapshots().items():
                sequence=sequences[name]
                if state.get('command_sequence',-1)>sequence:
                    raise RuntimeError(name+': authority changed during '+mode+' resume')
                phase=state.get('phase')
                valid_phase=phase=='IDLE'
                ready=ready and (state.get('command_sequence')==sequence and state.get('mode')==mode
                    and state.get('explorer_paused') is True and valid_phase
                    and not state.get('cancel_requested',False) and not state.get('fault')
                    and not state.get('explorer_error') and received>=requested
                    and time.monotonic()-received<2.)
            return ready
        wait(resumed,15.)
        return dict(status='ready_for_exploration_task')
    finally:
        for subscription in subscriptions:node.destroy_subscription(subscription)
        for robot in peers:
            if robot in clients:node.destroy_client(clients[robot])


def run(step, c):
    import rclpy
    import yaml
    from edgeai_tasks.normal_rescue import Rescue
    from edgeai_search.search_policy import observation_positions
    from nav2_msgs.action import NavigateToPose
    from tf2_ros import TransformException

    directory=Path(c['directory'])
    settings_path=directory/'target-search-config.yaml'
    if not settings_path.is_file():settings_path=directory/'rescue-config.yaml'
    settings=yaml.safe_load(settings_path.read_text())
    settings['max_data_age_s']=c.get('mapping',{}).get('max_data_age_s',.5)
    settings['execution_timeout_s']=c.get('mapping',{}).get('reposition_timeout_s',60.)+20.
    settings['search_frustum']={'enabled':False}
    settings['search_suspects']={'enabled':False}
    robots=c['fleet']['mapping_robots']
    history_path=directory/'mapping-supplement-positions.json'
    history=json.loads(history_path.read_text()) if history_path.exists() else []
    settings['robot']=robots[0] if step=='resume_exploration' else robots[len(history)%len(robots)]
    rclpy.init(args=['--ros-args','-p',ros_time_argument(c)])
    node=Rescue(settings,directory)
    terminal=sent=None
    try:
        if step=='resume_exploration':
            if c['backend']!='frontier':
                raise RuntimeError('Mapping incomplete: automatic exploration restart requires frontier backend')
            result=resume_exploration(node,robots)
            if len(robots)>1:node.event('MAPPING_READY_FOR_EXPLORATION_TASK',json.dumps(result))
            return result
        node.acquire_control()
        pose=None
        def ready():
            nonlocal pose
            if node.search_map is None:return False
            try:
                _,pose=node.fresh_measurement(node.get_clock().now().nanoseconds/1e9,dict(x=0.,y=0.,yaw=0.))
                return True
            except (ValueError,TransformException):return False
        node.wait(ready,10.,check_owner=True)
        grid=node.search_map;q=grid.info.origin.orientation
        if grid.header.frame_id!='map' or abs(q.x)+abs(q.y)+abs(q.z)>1e-6:
            raise RuntimeError('Mapping supplement requires axis-aligned map')
        positions=observation_positions(grid.data,grid.info.width,grid.info.height,grid.info.resolution,
            (grid.info.origin.position.x,grid.info.origin.position.y),(pose['x'],pose['y']),
            settings['search_clearance_m'],.7,32)
        positions=[p for p in positions if math.dist(p,(pose['x'],pose['y']))>=.6
                   and all(math.dist(p,old)>=.5 for old in history)]
        if not positions:raise RuntimeError('Mapping incomplete: no untried clear repositioning point')
        # Spatially separated viewpoints provide a new lidar angle; Nav2 validates the route.
        x,y=max(positions,key=lambda p:math.dist(p,(pose['x'],pose['y'])))
        history.append([x,y]);history_path.write_text(json.dumps(history))
        yaw=math.atan2(y-pose['y'],x-pose['x'])
        request=NavigateToPose.Goal();request.pose.header.frame_id='map'
        request.pose.header.stamp=node.get_clock().now().to_msg()
        request.pose.pose.position.x=x;request.pose.pose.position.y=y
        request.pose.pose.orientation.z=math.sin(yaw/2);request.pose.pose.orientation.w=math.cos(yaw/2)
        node.event('MAPPING_REPOSITION',json.dumps(dict(robot=settings['robot'],x=x,y=y,attempt=len(history))))
        sent=node.client.send_goal_async(request);node.wait(sent.done,10.,check_owner=True)
        node.goal_handle=sent.result()
        if not node.goal_handle.accepted:raise RuntimeError('Mapping reposition rejected')
        terminal=node.goal_handle.get_result_async()
        allowance=c.get('mapping',{}).get('reposition_timeout_s',60.)
        expires=node.now()+allowance
        node.wait(lambda:terminal.done() or node.now()>=expires,
                  allowance+2.,check_owner=True,ros_time=True)
        intentional_cancel=False
        if not terminal.done():
            intentional_cancel=True
            node.event('MAPPING_REPOSITION_YIELD',json.dumps(dict(reason='reposition_timeout')))
            canceled=node.goal_handle.cancel_goal_async()
            node.wait(lambda:canceled.done() and terminal.done(),8.,check_owner=True)
        result=terminal.result();node.goal_handle=None
        if result.status==5 and not intentional_cancel:raise RuntimeError('Mapping reposition canceled externally')
        if result.status not in (4,5,6):raise RuntimeError('Unknown mapping reposition terminal state')
        # An aborted Nav2 approach still receives one fresh frontier evaluation after recovery.
        node.event('MAPPING_REPOSITION_RESULT',json.dumps(dict(status=result.status,error_code=result.result.error_code)))
        node.wait(lambda:node.state.get('phase')=='IDLE',5.,check_owner=True)
    finally:
        # Await the terminal action result before returning control, including timeout/cancellation.
        node.deadline=node.now()+10.
        node.closing=True
        try:
            if sent is not None and terminal is None:
                node.wait(sent.done,5.)
                node.goal_handle=sent.result()
                if node.goal_handle is not None and node.goal_handle.accepted:
                    terminal=node.goal_handle.get_result_async()
            if terminal is not None and not terminal.done():
                canceled=node.goal_handle.cancel_goal_async()
                node.wait(lambda:canceled.done() and terminal.done(),8.)
                node.goal_handle=None
        finally:
            try:
                node.deadline=node.now()+5.
                node.finish()
            finally:
                node.destroy_node()
                if rclpy.ok():rclpy.shutdown()
