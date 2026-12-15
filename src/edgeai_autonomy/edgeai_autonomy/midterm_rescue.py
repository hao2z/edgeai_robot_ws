"""Independent Part 2: prepared map, given target coordinates, two Nav2 stacks."""
import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from lifecycle_msgs.srv import GetState
from rclpy.action import ActionClient
from std_msgs.msg import Empty, String
from std_srvs.srv import Empty as EmptyService
from tf2_ros import Buffer, TransformListener, TransformException
from .drive_odometry import axle_goal
from .geometry import yaw
from .fleet import fleet_scan, robot_markers
from visualization_msgs.msg import MarkerArray
from .diagnostics import feedback_logger
from sensor_msgs.msg import LaserScan
from .midterm_scene import TARGETS
from .midterm_policy import ContinuousHold, parking_candidates, rescue_arrival, NavigationProgress, footprint_clear, departure_plan, route_available


class RobotState(Node):
    def __init__(self,name):
        super().__init__('rescue_observer',namespace=name,
                         cli_args=['--ros-args','-r',f'/tf:=/{name}/tf','-r',f'/tf_static:=/{name}/tf_static', '-p','use_sim_time:=true'])
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.odom=None;self.amcl=None
        self.costmap=None
        self.guard_detail={};self.guard_at=0.
        self.create_subscription(String,'autonomy/guard_detail',self.on_guard,10)
        self.create_subscription(OccupancyGrid,'global_costmap/costmap',lambda m:setattr(self,'costmap',m),
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry,'odom',lambda m:setattr(self,'odom',m),qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped,'amcl_pose',lambda m:setattr(self,'amcl',m),10)
        self.heartbeat=self.create_publisher(Empty,'autonomy/heartbeat',10)
        self.stop=self.create_publisher(Twist,'cmd_vel_nav',10)
        self.nav=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.clear_costmap=self.create_client(ClearEntireCostmap,'global_costmap/clear_entirely_global_costmap')
        self.relocalize=self.create_client(EmptyService,'request_nomotion_update')
        self.relocalize_at=0.;self.relocalize_pending=None

    def on_guard(self,msg):
        self.guard_detail=json.loads(msg.data);self.guard_at=time.monotonic()

    def sample(self):
        now=self.get_clock().now().nanoseconds/1e9
        try:t=self.tf.lookup_transform('map','base_footprint',Time())
        except TransformException:return None
        if self.odom is None or self.amcl is None:return None
        stamp=self.odom.header.stamp.sec+self.odom.header.stamp.nanosec*1e-9
        tfstamp=t.header.stamp.sec+t.header.stamp.nanosec*1e-9
        covariance=np.asarray(self.amcl.pose.covariance).reshape(6,6)
        xy=covariance[:2,:2];xy=(xy+xy.T)/2
        eigenvalues=np.linalg.eigvalsh(xy) if np.isfinite(xy).all() else np.array([math.inf,math.inf])
        sigma=math.sqrt(max(0.,float(eigenvalues[-1])))
        amcl_age=now-(self.amcl.header.stamp.sec+self.amcl.header.stamp.nanosec*1e-9)
        # /clock is forwarded at 100 Hz; sensor callbacks can precede its next
        # update by a few milliseconds. This is bounded clock skew, not stale data.
        valid=(-.05<=now-stamp<.7 and -.1<=now-tfstamp<1. and -.05<=amcl_age<2.
               and eigenvalues[0]>=-1e-9 and sigma**2<.08
               # A concentrated stationary cloud can yield -1e-13 in yaw
               # from roundoff. Match the XY positive-semidefinite tolerance.
               and -1e-9<=covariance[5,5]<.08)
        velocity=self.odom.twist.twist
        stationary=math.hypot(velocity.linear.x,velocity.linear.y)<.02 and abs(velocity.angular.z)<.03
        x,y,heading=t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation)
        valid=valid and all(math.isfinite(v) for v in (x,y,heading))
        return {'x':x,'y':y,'yaw':heading,
                'valid':bool(valid),'stationary':bool(stationary),'position_sigma_m':sigma,'amcl_age_s':amcl_age,
                'odom_age_s':now-stamp,'tf_age_s':now-tfstamp}


class Rescue(Node):
    def __init__(self, robot_count=2):
        super().__init__('midterm_rescue',cli_args=['--ros-args','-p','use_sim_time:=true'])
        self.declare_parameter('output','');self.output=Path(self.get_parameter('output').value)
        self.robots=[RobotState(f'robot{i+1}') for i in range(robot_count)]
        self.runner=SingleThreadedExecutor();self.runner.add_node(self)
        for robot in self.robots:self.runner.add_node(robot)
        self.grid=None
        self.create_subscription(OccupancyGrid,'/robot1/map',lambda m:setattr(self,'grid',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.handles=[];self.parked=set();self.peer_at=0.;self.heartbeat_at=0.
        self.marker_publisher=self.create_publisher(MarkerArray,'/midterm/robots',10)
        self.event_publisher=self.create_publisher(String,'/midterm/events',10)
        self.peer_publishers=[self.create_publisher(LaserScan,f'/robot{i+1}/peer_scan',10) for i in range(robot_count)]

    def tick(self):
        self.runner.spin_once(timeout_sec=.02)
        if time.monotonic()-self.heartbeat_at>=.1:
            for robot in self.robots:robot.heartbeat.publish(Empty())
            for index in self.parked:self.robots[index].stop.publish(Twist())
            self.heartbeat_at=time.monotonic()
        if time.monotonic()-self.peer_at>=.1:
            samples=[robot.sample() for robot in self.robots]
            self.marker_publisher.publish(robot_markers(samples,self.get_clock().now().to_msg()))
            for robot,sample in zip(self.robots,samples):
                # A stationary AMCL may have published once before the observer joined.
                needs_update = (not sample and robot.odom is not None) or (
                    sample and (not sample['valid'] or sample['amcl_age_s']>1.))
                if (needs_update and time.monotonic()-robot.relocalize_at>.5
                        and robot.relocalize.service_is_ready()
                        and (robot.relocalize_pending is None or robot.relocalize_pending.done())):
                    robot.relocalize_pending=robot.relocalize.call_async(EmptyService.Request())
                    robot.relocalize_at=time.monotonic()
            if all(s and s['valid'] for s in samples):
                self.publish_peers(samples, self.get_clock().now().to_msg())
            self.peer_at=time.monotonic()

    def publish_peers(self, samples, stamp):
        for i, publisher in enumerate(self.peer_publishers):
            publisher.publish(fleet_scan(samples, i, stamp, rays=1080))

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def wait(self,predicate,seconds,label):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            self.tick()
            if predicate():return
        raise RuntimeError('Timed out: '+label)

    def event(self,state,**fields):
        value={'state':state,'sim_time':self.now(),**fields}
        self.event_publisher.publish(String(data=json.dumps(value)))
        with (self.output/'rescue_events.jsonl').open('a') as f:f.write(json.dumps(value)+'\n')

    def drive(self,tasks):
        """Advance concurrent missions with one executor and no competing spin threads."""
        active=dict(enumerate(tasks));results=[False]*len(tasks);next_step=0.
        try:
            while active:
                if self.now()<next_step:
                    self.tick();continue
                next_step=self.now()+.05
                for index,task in list(active.items()):
                    try:next(task)
                    except StopIteration as finished:
                        results[index]=bool(finished.value);del active[index]
                        if not results[index]:return results
                if active:self.tick()
            return results
        finally:
            for task in active.values():task.close()

    def navigate(self,index,pose,target,reserved_pose=None):
        return Rescue.drive(self,[Rescue.navigate_task(self,index,pose,target,reserved_pose)])[0]

    def navigate_task(self,index,pose,target,reserved_pose=None):
        self.parked.discard(index)
        if hasattr(self.robots[index],'costmap'):
            if not (yield from self.wait_route_task(index,pose)):return False
        robot=self.robots[index];goal=NavigateToPose.Goal();goal.pose=PoseStamped()
        goal.pose.header.frame_id='map';goal.pose.header.stamp=self.get_clock().now().to_msg()
        x,y,heading=pose;goal.pose.pose.position.x,goal.pose.pose.position.y=axle_goal(x,y,heading)
        goal.pose.pose.orientation.z=math.sin(heading/2);goal.pose.pose.orientation.w=math.cos(heading/2)
        self.event('navigating',robot=index+1,target=target['name'],goal=list(pose))
        latest_feedback={}
        log_feedback=feedback_logger(self,self.output,f'robot{index+1}/navigate')
        def on_feedback(message):
            latest_feedback.update(stamp=self.now(),distance=float(message.feedback.distance_remaining))
            if log_feedback is not None:log_feedback(message)
        sent=robot.nav.send_goal_async(goal,feedback_callback=on_feedback)
        self.pending_goal = sent
        self.wait(sent.done,10,'goal acceptance')
        self.pending_goal = None
        handle=sent.result()
        if not handle.accepted:
            self.event('navigation_result',robot=index+1,succeeded=False,goal_map=list(pose),reason='goal_rejected')
            return False
        self.handles.append(handle);result=handle.get_result_async()
        progress=NavigationProgress(self.now());wall_deadline=time.monotonic()+180
        ok=False;reason='wall_watchdog';sample=None;peer_wait_start=None;last_tick=self.now()
        try:
            while time.monotonic()<wall_deadline:
                yield
                sample=robot.sample()
                peer=self.robots[1-index].sample() if len(self.robots)==2 else None
                now=self.now()
                peer_wait=(time.monotonic()-getattr(robot,'guard_at',0.)<1.5 and
                           getattr(robot,'guard_detail',{}).get('reason')=='peer_wait')
                if peer_wait:
                    # Do not treat an intentional safety stop as failed motion.
                    elapsed=max(0.,now-last_tick)
                    progress.start+=elapsed;progress.last_progress+=elapsed
                    if peer_wait_start is None:
                        peer_wait_start=now;self.event('peer_wait_started',robot=index+1)
                    if len(self.robots)>2 and now-peer_wait_start>=6.:
                        reason='temporary_peer_block';break
                elif peer_wait_start is not None:
                    self.event('peer_wait_ended',robot=index+1,wait_sim_seconds=now-peer_wait_start)
                    peer_wait_start=None
                last_tick=now
                reached = target.get('accept_position')
                if ((reached(sample) if reached else rescue_arrival(sample,target,pose,peer,reserved_pose))
                        and footprint_clear(self.map_data,self.grid.info.resolution,self.map_origin,
                                            (sample['x'],sample['y'],sample['yaw']))):
                    ok=True;reason='inside_rescue_region';break
                if result.done():
                    reason='goal_finished_outside_safe_region';break
                distance=math.inf
                if sample and sample['valid'] and self.now()-latest_feedback.get('stamp',-math.inf)<2.:
                    # A valid detour can increase straight-line distance to the target.
                    distance=latest_feedback['distance']
                    # Keep raw path distance: adding heading error turns Nav2's
                    # initial zero into a false positive progress baseline.
                    # Cooperative orientation is checked by rescue_arrival above.
                failure=progress.update(self.now(),distance)
                if failure:reason=failure;break
        finally:
            # Do not race Nav2: terminal result acknowledgement precedes stopping/holding.
            if not result.done():
                cancel=handle.cancel_goal_async();self.wait(cancel.done,10,'navigation cancellation')
                self.wait(result.done,10,'cancelled navigation result')
            self.handles.remove(handle);robot.stop.publish(Twist())
        value=result.result()
        if ok:self.parked.add(index)
        self.event('navigation_result',robot=index+1,succeeded=ok,goal_map=list(pose),reason=reason,
                   status=value.status,sample=sample,path_feedback=latest_feedback,
                   error_code=getattr(value.result,'error_code',None),
                   error_msg=getattr(value.result,'error_msg',''))
        return ok

    def wait_route_task(self,index,pose):
        robot=self.robots[index];start=self.now();deadline=time.monotonic()+120
        if hasattr(robot,'clear_costmap') and robot.clear_costmap.service_is_ready():
            robot.clear_costmap.call_async(ClearEntireCostmap.Request())
        next_check=-math.inf;announced=False
        while self.now()-start<(8. if len(self.robots)>2 else 90.) and time.monotonic()<deadline:
            if self.now()>=next_check:
                next_check=self.now()+.5
                g=robot.costmap;p=robot.sample()
                if g is not None and p and p['valid']:
                    stamp=g.header.stamp.sec+g.header.stamp.nanosec*1e-9
                    data=np.asarray(g.data).reshape(g.info.height,g.info.width)
                    origin=(g.info.origin.position.x,g.info.origin.position.y)
                    if (-.05<=self.now()-stamp<2. and route_available(data,g.info.resolution,origin,
                            axle_goal(p['x'],p['y'],p['yaw']),axle_goal(*pose))):
                        if announced:self.event('route_available',robot=index+1,wait_sim_seconds=self.now()-start)
                        return True
                if not announced:
                    self.event('waiting_for_route',robot=index+1,goal=list(pose));announced=True
            robot.stop.publish(Twist())
            yield
        self.event('route_wait_timeout',robot=index+1)
        return False

    def hold(self,target,indices):
        return Rescue.drive(self,[Rescue.hold_task(self,target,indices)])[0]

    def hold_task(self,target,indices):
        rule=ContinuousHold(target['radius']);end=time.monotonic()+35
        started=self.now();last_sample=last_log=-math.inf;last_valid=None
        self.event('holding',target=target['name'],robots=[i+1 for i in indices])
        while time.monotonic()<end and self.now()-started<25.:
            yield
            now=self.now()
            if now-last_sample<.1:continue
            last_sample=now;samples=[self.robots[i].sample() for i in indices]
            valid=all(p and p['valid'] and p['stationary'] for p in samples)
            distances=[math.hypot(p['x']-target['center'][0],p['y']-target['center'][1]) if p else math.inf for p in samples]
            # Arrival keeps the larger staging margin. Once stopped, use the
            # current position uncertainty rather than requiring that margin
            # for the entire hold; independent truth evaluation still applies.
            valid=valid and all(distance<=target['radius']-max(.02,p['position_sigma_m'])
                                for p,distance in zip(samples,distances))
            for i in indices:self.robots[i].stop.publish(Twist())
            if now-last_log>=1. or valid!=last_valid:
                self.event('hold_sample',target=target['name'],robots=[i+1 for i in indices],distances=distances,
                           valid=valid,samples=samples)
                last_log,last_valid=now,valid
            if rule.update(now,distances,valid):
                self.event('rescue_completed',target=target['name'],since=rule.since,distances=distances)
                return True
        self.event('hold_failed',target=target['name'],reason='continuous_hold_timeout')
        return False

    def normal_task(self,plans):
        if not (yield from self.departure_task(1,force=True,distance=.85,speed=.10)):return False
        for plan in plans[:3]:
            if (yield from self.navigate_task(1,plan[0],TARGETS[1])):
                if (yield from self.hold_task(TARGETS[1],[1])):return True
        return False

    def cooperative_prepare_task(self,pair):
        # Five seconds is a minimum, not permission to enter the leader's turn
        # envelope. Blue's preflighted straight exit frees the staging area.
        self.event('waiting_for_departure',robot=1,first_robot=2,delay_sim_seconds=5.)
        start=self.now();wall_deadline=time.monotonic()+90
        first_origin=None;first_moved_at=None
        while self.now()-start<60. and time.monotonic()<wall_deadline:
            samples=[robot.sample() for robot in self.robots]
            if samples[1] and samples[1]['valid'] and self.robots[1].odom is not None:
                odom_position=self.robots[1].odom.pose.pose.position
                position=(odom_position.x,odom_position.y)
                if first_origin is None:first_origin=position
                if first_moved_at is None and math.dist(first_origin,position)>=.03:
                    first_moved_at=self.now()
                    self.event('first_departed',robot=2,displacement_m=.03)
            if (first_moved_at is not None and self.now()-first_moved_at>=5. and
                    all(s and s['valid'] for s in samples) and
                    math.hypot(samples[0]['x']-samples[1]['x'],samples[0]['y']-samples[1]['y'])>=.8):break
            yield
        else:
            self.event('departure_timeout',robot=1);return False
        self.event('second_departure_ready',robot=1,delay_sim_seconds=self.now()-first_moved_at)
        if not (yield from self.departure_task(0,force=True)):return False
        for _ in range(3):
            if (yield from self.navigate_task(0,pair[1],TARGETS[2],pair[0])):return True
        return False

    def departure_task(self,index,force=False,distance=.25,speed=.05):
        """Explicit guarded straight departure before Nav2 owns this robot."""
        robot=self.robots[index];sample=robot.sample()
        if not sample or not sample['valid']:return False
        pose=(sample['x'],sample['y'],sample['yaw'])
        plan=departure_plan(self.map_data,self.grid.info.resolution,self.map_origin,pose,force=force,distance=distance)
        if not plan['needed']:return True
        if not plan['goal']:
            self.event('departure_blocked',robot=index+1,reason='no_known_free_straight_path');return False
        self.parked.discard(index)
        self.event('departing',robot=index+1,goal=list(plan['goal']),speed_mps=speed)
        budget=distance/speed+4.
        start=self.now();deadline=time.monotonic()+max(20.,2*budget);ok=False;invalid_since=None;reason='departure_timeout'
        try:
            while self.now()-start<budget and time.monotonic()<deadline:
                sample=robot.sample()
                if not sample or not sample['valid']:
                    robot.stop.publish(Twist())
                    if invalid_since is None:invalid_since=self.now()
                    if self.now()-invalid_since>=2.:
                        reason='localization_stale';break
                    yield
                    continue
                invalid_since=None
                if math.dist((sample['x'],sample['y']),plan['goal'][:2])<.035:
                    ok=True;reason='completed';break
                # Validate remaining travel against the latest localization, too.
                heading=sample['yaw']
                preview=(sample['x']+.05*math.cos(heading),sample['y']+.05*math.sin(heading),heading)
                if not footprint_clear(self.map_data,self.grid.info.resolution,self.map_origin,preview):
                    reason='preview_not_free';break
                command=Twist();command.linear.x=speed
                robot.stop.publish(command)  # Goes through the same lidar/peer safety filter.
                yield
        finally:robot.stop.publish(Twist())
        self.event('departure_result',robot=index+1,succeeded=ok,reason=reason,
                   sample=sample,elapsed_sim_seconds=self.now()-start)
        return ok

    def run(self):
        result={'status':'failed'}
        try:
            for robot in self.robots:
                for name in ('amcl','map_server','controller_server','planner_server','behavior_server','bt_navigator'):
                    client=robot.create_client(GetState,name+'/get_state')
                    self.wait(client.service_is_ready,90,name+' lifecycle service')
                    deadline=time.monotonic()+90
                    while time.monotonic()<deadline:
                        state=client.call_async(GetState.Request());self.wait(state.done,10,name+' state')
                        if state.result().current_state.id==3:break
                        self.tick()
                    else:raise RuntimeError(name+' did not activate')
                    robot.destroy_client(client)
            self.wait(lambda:self.grid is not None and all(r.nav.server_is_ready() and r.sample() and r.sample()['valid'] for r in self.robots),90,'AMCL and Nav2')
            g=self.grid;data=np.asarray(g.data).reshape(g.info.height,g.info.width)
            origin=(g.info.origin.position.x,g.info.origin.position.y)
            self.map_data,self.map_origin=data,origin
            self.event('ready')
            normal=parking_candidates(data,g.info.resolution,origin,TARGETS[1],1)
            cooperative=parking_candidates(data,g.info.resolution,origin,TARGETS[2],2)
            if not normal or not cooperative:raise RuntimeError('No safe rescue parking plan')
            # Blue robot 2 rescues S1 while red robot 1 prepares the right C1 slot.
            # Keep the chosen pair fixed while either robot is parked there.
            pair=cooperative[0]
            outcomes=self.drive([self.normal_task(normal),self.cooperative_prepare_task(pair)])
            if not all(outcomes):raise RuntimeError('Parallel S1 rescue / C1 preparation failed')
            # Enter the free slot along its axis, instead of curving towards
            # the already parked peer and repeatedly triggering safety stops.
            x,y,heading=pair[0]
            approach=(x-.75*math.cos(heading),y-.75*math.sin(heading),heading)
            if not footprint_clear(data,g.info.resolution,origin,approach,margin=.08):
                raise RuntimeError('C1 approach staging footprint is not free')
            staging={'name':'C1_approach','type':'normal','center':list(approach[:2]),'radius':.22}
            if not self.navigate(1,approach,staging):raise RuntimeError('C1 approach staging failed')
            succeeded=False
            for _ in range(3):
                if self.navigate(1,pair[0],TARGETS[2],pair[1]) and self.hold(TARGETS[2],[0,1]):
                    succeeded=True;break
            if not succeeded:raise RuntimeError('C1 rendezvous or continuous dwell failed')
            result['status']='completed';self.event('completed')
        except (Exception,KeyboardInterrupt) as exc:
            result['error']=str(exc) or 'Interrupted';self.event('failed',reason=result['error'])
        finally:
            for h in self.handles:h.cancel_goal_async()
            for r in self.robots:r.stop.publish(Twist())
            (self.output/'rescue.json').write_text(json.dumps(result,indent=2))
        return result['status']=='completed'


def main():
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node=Rescue()
    try:success=node.run()
    finally:
        for robot in node.robots:robot.destroy_node()
        node.destroy_node();rclpy.shutdown()
    raise SystemExit(0 if success else 1)
