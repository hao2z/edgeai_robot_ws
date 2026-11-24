"""Bounded final rescue corrections through Nav2 behavior actions."""
import json
import math

from action_msgs.msg import GoalStatus
from nav2_msgs.action import BackUp, Spin, DriveOnHeading
from nav2_msgs.srv import GetCostmap
from rclpy.time import Time
from tf2_ros import TransformException
from edgeai_tasks.rescue_policy import rescue_position, RescueAttemptFailed


def correction(config, goal, measurement):
    """Turn toward the goal before translating; finish with the required yaw."""
    distance=measurement['distance_m']
    tolerance=config['position_tolerance_m']
    task_distance,task_limit=rescue_position(config,goal,measurement)
    if task_distance>task_limit:
        bearing=math.atan2(goal['y']-measurement['y'],goal['x']-measurement['x'])
        angle=math.atan2(math.sin(bearing-measurement['yaw']),math.cos(bearing-measurement['yaw']))
        if abs(angle)>.10:
            return 'spin',max(-.6,min(.6,angle))
        return 'forward',min(config.get('alignment_step_m',.03),distance-.8*tolerance)
    if abs(measurement['yaw_error_rad'])>config['yaw_tolerance_rad']:
        return 'spin',max(-.6,min(.6,-measurement['yaw_error_rad']))
    return None


def run_single_action(node, client, request, should_cancel=None):
    node.check_owner()
    node.wait(lambda:client.server_is_ready() and node.state.get('phase')=='IDLE',
              timeout=5.,check_owner=True)
    sent=client.send_goal_async(request)
    node.wait(sent.done,timeout=5.)
    node.goal_handle=sent.result()
    if not node.goal_handle.accepted:
        node.goal_handle=None
        raise RescueAttemptFailed('Rescue final correction rejected','correction')
    handle=node.goal_handle
    result=handle.get_result_async()
    cancel=None
    def ready():
        nonlocal cancel
        if result.done():return True
        if should_cancel and should_cancel():
            cancel=handle.cancel_goal_async()
            return True
        return False
    try:
        node.wait(ready,timeout=12.,check_owner=True)
        if cancel is not None:
            node.wait(lambda:cancel.done() and result.done(),timeout=5.,check_owner=True)
            if not any(bytes(g.goal_id.uuid)==bytes(handle.goal_id.uuid) for g in cancel.result().goals_canceling):
                if result.result().status!=GoalStatus.STATUS_SUCCEEDED:
                    raise RuntimeError('Rescue correction cancellation not acknowledged')
    except BaseException:
        cancel=handle.cancel_goal_async()
        node.wait(lambda:cancel.done() and result.done(),timeout=5.)
        node.goal_handle=None
        raise
    terminal=result.result();node.goal_handle=None
    return terminal,cancel is not None and terminal.status==GoalStatus.STATUS_CANCELED


def save_collision(node, robot, action, amount, error_code):
    """Query one small diagnostic crop on failure; never wait for discovery."""
    stamp=node.get_clock().now().nanoseconds
    key=(robot,action)
    last=getattr(node,'alignment_snapshot_ns',{})
    if 0<=stamp-last.get(key,-10**12)<2_000_000_000:return
    last[key]=stamp
    node.alignment_snapshot_ns=last
    client=node.create_client(GetCostmap,f'/{robot}/local_costmap/get_costmap')
    try:
        if not client.service_is_ready():return
        response=client.call_async(GetCostmap.Request())
        node.wait(response.done,.35)
        grid=response.result().map
        meta=grid.metadata
        if meta.resolution<=0:return
        frame=f'{robot}/base_footprint'
        map_time=Time.from_msg(grid.header.stamp)
        try:tf=node.buffer.lookup_transform(grid.header.frame_id,frame,map_time)
        except TransformException:
            tf=node.buffer.lookup_transform(grid.header.frame_id,frame,Time())
        p,q=tf.transform.translation,tf.transform.rotation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        origin=meta.origin.position
        cx=math.floor((p.x-origin.x)/meta.resolution)
        cy=math.floor((p.y-origin.y)/meta.resolution)
        reach=math.ceil(.6/meta.resolution)
        x0,x1=max(0,cx-reach),min(meta.size_x,cx+reach+1)
        y0,y1=max(0,cy-reach),min(meta.size_y,cy+reach+1)
        if x0>=x1 or y0>=y1:return
        record=dict(robot=robot,action=action,amount=amount,error_code=error_code,
                    failure_stamp_ns=stamp,map_stamp_ns=map_time.nanoseconds,
                    pose_stamp_ns=Time.from_msg(tf.header.stamp).nanoseconds,frame=grid.header.frame_id,
                    pose=[p.x,p.y,yaw],resolution=meta.resolution,origin=[origin.x,origin.y],
                    crop_origin_cell=[x0,y0],size=[x1-x0,y1-y0],
                    costs=[list(grid.data[y*meta.size_x+x0:y*meta.size_x+x1]) for y in range(y0,y1)])
        with (node.directory/'rescue-collision-costmaps.jsonl').open('a',encoding='utf-8') as stream:
            stream.write(json.dumps(record,separators=(',',':'))+'\n')
    except (RuntimeError, TransformException, ValueError, OSError) as error:
        node.get_logger().debug(f'Could not save rescue collision costmap: {error}')
    finally:
        node.destroy_client(client)


def recover_spin(node, robot, record, attempts, run, backup, advance, escape):
    """Relocate once per robot/approach, using the existing checked Nav2 behaviors."""
    if any(a.get('robot')==robot and 'recovery' in a for a in attempts):return False
    record['recovery']=[]
    frame=f'{robot}/base_footprint'
    # Use odom motion so a map localization correction cannot count as progress.
    def position():
        tf=node.buffer.lookup_transform(f'{robot}/odom',frame,Time())
        return tf.transform.translation.x,tf.transform.translation.y
    try:before=position()
    except TransformException:return False
    for kind,client,action,distance in (
            ('backup',backup,BackUp,.05),('forward',advance,DriveOnHeading,.05),
            ('escape',escape,DriveOnHeading,-.05),('escape',escape,DriveOnHeading,.05)):
        node.check_owner()
        if not client.server_is_ready():continue
        request=action.Goal()
        request.target.x=distance
        request.speed=.03
        request.time_allowance.sec=4
        terminal=run(client,request)
        code=terminal.result.error_code
        record['recovery'].append(dict(kind=kind,distance_m=distance,status=terminal.status,error_code=code))
        if terminal.status not in (GoalStatus.STATUS_SUCCEEDED,GoalStatus.STATUS_ABORTED):
            raise RuntimeError('Rescue spin recovery ended unexpectedly')
        if code==action.Result.COLLISION_AHEAD:
            save_collision(node,robot,kind,distance,code)
        try:moved=math.dist(before,position())>=.01
        except TransformException:return False
        if moved:return True
        # OccupiedEscape may succeed before moving when the footprint clears.
        if terminal.status==GoalStatus.STATUS_SUCCEEDED and kind=='escape':return True
    return False


def adjust(node, goal, measurement):
    """One correction, then return to the independent measurement/dwell loop."""
    step=correction(node.c,goal,measurement)
    if step is None:return False
    kind,amount=step
    if kind=='spin':
        client=node.spin_client
        request=Spin.Goal(target_yaw=amount)
    else:
        client=node.advance_client
        request=DriveOnHeading.Goal()
        request.target.x=amount
        request.speed=node.c.get('alignment_speed_mps',.03)
    request.time_allowance.sec=6
    record=dict(robot=node.robot,kind=kind,amount=amount,before=dict(measurement),
                started_sim_s=node.get_clock().now().nanoseconds/1e9)
    node.alignment_attempts.append(record)
    node.event('ALIGN_ACTION',
        f"位置误差={measurement['distance_m']:.3f} m，朝向误差={math.degrees(measurement['yaw_error_rad']):.1f}°；"
        +(f'单独旋转 {math.degrees(amount):.1f}°' if kind=='spin' else f'短距前进 {amount:.3f} m'))
    def should_cancel():
        now=node.get_clock().now().nanoseconds/1e9
        try:sample_time,current=node.fresh_measurement(now,goal)
        except (ValueError, TransformException):return False
        if sample_time<record['started_sim_s']:return False
        next_step=correction(node.c,goal,current)
        before_distance,limit=rescue_position(node.c,goal,measurement)
        current_distance,_=rescue_position(node.c,goal,current)
        drifted=before_distance<=limit<current_distance
        if next_step is None or next_step[0]!=kind or drifted:
            record['recheck_measurement']=current
            record['cancel_reason']='conditions_changed'
            return True
        return False

    terminal,own_cancel=run_single_action(node,client,request,should_cancel)
    record.update(status=terminal.status,error_code=terminal.result.error_code,
                  finished_sim_s=node.get_clock().now().nanoseconds/1e9)
    if not own_cancel and (terminal.status!=GoalStatus.STATUS_SUCCEEDED or terminal.result.error_code!=0):
        code=terminal.result.error_code
        if code==(Spin if kind=='spin' else DriveOnHeading).Result.COLLISION_AHEAD:
            save_collision(node,node.robot,kind,amount,code)
        if kind=='spin' and (terminal.status!=GoalStatus.STATUS_SUCCEEDED or code!=0):
            node.event('ALIGN_RECOVERY',
                       f'末端转向失败，尝试短距脱困后重新检查救援条件；错误码={code}')
            if recover_spin(node,node.robot,record,node.alignment_attempts,
                            lambda c,r:run_single_action(node,c,r)[0],
                            node.backup_client,node.advance_client,node.escape_client):
                node.event('ALIGN_RESULT','脱困动作完成，重新检查救援条件')
                return True
        message=f'Rescue final correction failed: {kind}, status={terminal.status}, error={terminal.result.error_code}'
        if terminal.status==GoalStatus.STATUS_ABORTED:
            raise RescueAttemptFailed(message,'correction',terminal.result.error_code)
        raise RuntimeError(message)
    node.event('ALIGN_RESULT','修正动作完成，重新检查位姿和停车条件')
    return True


def adjust_joint(units):
    """One bounded S1-style correction, then recheck BOTH robots in the tree."""
    from edgeai_tasks.cooperative_policy import rescue_yaw_error
    n=units.node;units.check_owner()
    now=n.now()
    if units.alignment_started is None:units.alignment_started=now
    attempts=getattr(units,'joint_corrections',[])
    if now-units.alignment_started>n.c.get('alignment_timeout_s',60.) or len(attempts)>=n.c.get('alignment_max_actions',40):
        raise RescueAttemptFailed('Joint correction budget exhausted','correction')
    for i,ns in enumerate(('robot1','robot2')):
        stamp=Time.from_msg(n.odom[ns].header.stamp)
        if not 0<=now-stamp.nanoseconds/1e9<=n.c['max_data_age_s']:
            return units.wait_joint_data(now,'Correction waiting for fresh odometry')
        try:pose=n.tf_pose(ns+'/base_footprint',stamp)
        except TransformException as error:return units.wait_joint_data(now,str(error))
        parking=units.selected[i]
        yaw=math.atan2(n.target['y']-parking[1],n.target['x']-parking[0])
        offset=math.dist(parking[:2],[n.target['x'],n.target['y']])
        goal=dict(x=parking[0],y=parking[1],yaw=yaw,approach_distance_m=offset)
        measurement=dict(x=pose[0],y=pose[1],yaw=pose[2],distance_m=math.dist(pose[:2],parking[:2]),
                         yaw_error_rad=rescue_yaw_error(pose,n.target))
        config=dict(n.c,goal_source='detected_target',target_radius_m=n.c['radius_m'],
                    normal_offset_m=offset,position_tolerance_m=n.c.get('alignment_position_tolerance_m',.10))
        step=correction(config,goal,measurement)
        if step is None:continue
        kind,amount=step
        units.reset_dwell()
        n.wait(lambda:n.states.get(ns,{}).get('phase')=='IDLE',5.,True)
        if kind=='spin':client=n.spin[ns];request=Spin.Goal(target_yaw=amount)
        else:
            client=n.advance[ns];request=DriveOnHeading.Goal()
            request.target.x=amount;request.speed=n.c.get('alignment_speed_mps',.03)
        request.time_allowance.sec=6
        record=dict(robot=ns or 'robot1',kind=kind,amount=amount,started_sim_s=now)
        attempts.append(record);units.joint_corrections=attempts
        n.event('ALIGN_ACTION',**record)
        terminal=n.action(client,request,12.)
        code=terminal.result.error_code
        record.update(status=terminal.status,error_code=code)
        if terminal.status!=GoalStatus.STATUS_SUCCEEDED or code:
            if code==(Spin if kind=='spin' else DriveOnHeading).Result.COLLISION_AHEAD:
                save_collision(n,ns,kind,amount,code)
            if kind!='spin' or terminal.status==GoalStatus.STATUS_SUCCEEDED and code==0:
                raise RescueAttemptFailed('Joint correction action failed: '+str(record),'correction',code)
            n.event('ALIGN_RECOVERY',**record)
            if not recover_spin(n,ns,record,attempts,lambda c,r:n.action(c,r,12.),
                                n.backup[ns],n.advance[ns],n.escape[ns]):
                raise RescueAttemptFailed('Joint correction recovery failed: '+str(record),'correction',code)
        units.navigation_after=n.now()
        n.event('ALIGN_RESULT',**record)
        return dict(corrected=True,robot=record['robot'],kind=kind)
    return dict(corrected=False)
