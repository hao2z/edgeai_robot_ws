#!/usr/bin/env python3
"""Shared navigation recovery: ask a confirmed idle peer to release a route.

The navigation tree checks blockage before requesting a yield from the same
diagnosis. Both actions carry the requester's destination. A yield succeeds
when the peer's navigation action succeeds; the requester then tests its actual route.
"""
import json
import math
import os
from pathlib import Path
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from ament_index_python.packages import get_package_share_directory
import yaml

from edgeai_nav.peer_yield import PeerYieldUnit


def topic(robot,name):return '/'+(robot+'/' if robot else '')+name


class RecoveryTransformListener(TransformListener):
    """Keep DDS entities stable; skip dynamic TF insertion while recovery is idle."""
    def __init__(self, buffer, node):
        self.owner = node
        super().__init__(buffer, node)

    def callback(self, data):
        if self.owner.motion_inputs_active:
            super().callback(data)


class PeerYieldServer(Node):
    def __init__(self, settings=None):
        super().__init__('peer_yield')
        self.c=settings or yaml.safe_load((Path(get_package_share_directory('edgeai_navigation'))/'config/peer_yield.yaml').read_text())
        self.group=ReentrantCallbackGroup()
        self.lock=threading.Lock();self.busy=False;self.fault=None
        self.requesters={};self.current=None;self.sequences={};self.epoch=None
        self.diagnoses={}
        self.continuations={}
        self.states={};self.received={};self.odom={};self.map=None
        self.handles=[];self.pending={};self.plan={};self.yielding_peer=None
        self.lightweight = self.c.get('lightweight', False)
        self.buffer = self.listener = None
        self.odom_subscriptions = []
        self.motion_inputs_active = not self.lightweight
        self.unit=PeerYieldUnit(self,self.pending)
        self.events=self.create_publisher(String,'/navigation/peer_yield/state',
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.servers=[]
        default_robots=[f'robot{i+1}' for i in range(int(os.environ.get('EDGEAI_MISSION_ROBOT_COUNT','2')))]
        if os.environ.get('EDGEAI_ROBOT_NAMES'):
            default_robots=os.environ['EDGEAI_ROBOT_NAMES'].split(',')
        self.robots=tuple(self.declare_parameter('robots',default_robots).value)
        owners=tuple(self.declare_parameter('owned_robots',list(self.robots)).value)
        if not owners or not set(owners)<=set(self.robots):
            raise ValueError('Peer-yield owners must belong to the fleet')
        for robot in self.robots:
            self.create_subscription(String,topic(robot,'navigation_authority/state'),
                lambda msg,r=robot:self.receive_state(r,msg),
                QoSProfile(depth=1))
            self.plan[robot]=ActionClient(self,ComputePathToPose,
                topic(robot,'navigation_backend/compute_path_to_pose'),callback_group=self.group)
            for operation in (('check_peer_blockage', 'yield_checked_peer', 'yield_peer') if robot in owners else ()):
                self.servers.append(ActionServer(
                    self, NavigateToPose, topic(robot, 'navigation/'+operation), execute_callback=self.execute,
                    goal_callback=lambda request, r=robot, op=operation:self.admit(r,request,op),
                    cancel_callback=self.cancel_request, callback_group=self.group))
        self.create_subscription(OccupancyGrid,'/map',lambda msg:setattr(self,'map',msg),
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # Created once for the session. Destroying waitables from an action
        # callback races the executor's wait set (rclpy InvalidHandle).
        self.buffer = Buffer()
        self.listener = RecoveryTransformListener(self.buffer, self)
        for robot in self.robots:
            subscription = self.create_subscription(
                Odometry, topic(robot, 'odom'),
                lambda msg, r=robot: self.receive_motion(r, msg), qos_profile_sensor_data)
            self.odom_subscriptions.append(subscription)

    def receive_motion(self, robot, message):
        if self.motion_inputs_active:
            self.odom[robot] = message

    def start_motion_inputs(self):
        self.motion_inputs_active = True

    def stop_motion_inputs(self):
        # Quiesce processing, not the ROS entities. Static TF is retained;
        # fresh dynamic TF and odometry are required by the next request.
        self.motion_inputs_active = False
        self.odom.clear()

    def motion_input_ready(self, robot):
        if robot not in self.odom:
            return False
        stamp = Time.from_msg(self.odom[robot].header.stamp).nanoseconds / 1e9
        if not 0 <= self.now() - stamp <= self.c['max_data_age_s']:
            return False
        try:
            self.unit.pose(robot)
        except (RuntimeError, TransformException):
            return False
        return True

    def wait_motion_inputs(self, peers):
        timeout=self.c.get('input_timeout_s',2.)
        # Give late TF callbacks time to arrive without tying recovery to every vehicle.
        partial_after=time.monotonic()+min(.25,timeout/2.)
        def ready():
            if self.map is None or not self.motion_input_ready(self.requester):
                return False
            available=sum(self.motion_input_ready(peer) for peer in peers)
            return available==len(peers) or (available>0 and time.monotonic()>=partial_after)
        self.wait(ready,timeout,True)

    def receive_state(self,robot,msg):
        try:state=json.loads(msg.data)
        except (TypeError,ValueError):return
        if isinstance(state,dict):self.states[robot]=state;self.received[robot]=time.monotonic()

    def now(self):return self.get_clock().now().nanoseconds/1e9

    def event(self,phase,**data):
        self.events.publish(String(data=json.dumps(dict(phase=phase,sim_time=self.now(),**data))))
        self.get_logger().info('PEER_'+phase+': '+json.dumps(data))

    def admit(self,robot,request,operation):
        p=request.pose.pose.position
        if (request.pose.header.frame_id!='map' or request.behavior_tree or
                not all(math.isfinite(v) for v in (p.x,p.y))):
            self.event('REQUEST_REJECTED', requester=robot, operation=operation, reason='invalid_goal')
            return GoalResponse.REJECT
        with self.lock:
            # Includes recursive calls from the yielding peer's own navigation tree.
            if self.busy or self.fault:
                self.event('REQUEST_REJECTED', requester=robot, operation=operation,
                           reason=self.fault or 'service_busy')
                return GoalResponse.REJECT
            self.busy=True;self.requesters[id(request)]=(robot,operation)
        return GoalResponse.ACCEPT

    def check_owner(self):
        if self.yielding_peer is None and self.current is not None and self.current.is_cancel_requested:
            raise RuntimeError('Peer yielding canceled by requester')
        for robot,sequence in self.sequences.items():
            # Committed peer navigation is owned by that robot. The requester's
            # odometry, task handover and goal changes cannot revoke its motion.
            if self.yielding_peer is not None and robot!=self.yielding_peer:continue
            state=self.states.get(robot,{})
            if (time.monotonic()-self.received.get(robot,0.)>2. or
                    state.get('command_sequence')!=sequence or
                    state.get('mode') != 'MANUAL'):
                raise RuntimeError('Yield ownership changed or state stale: '+(robot or 'robot1'))

    def cancel_request(self,handle):
        with self.lock:
            return CancelResponse.ACCEPT if self.yielding_peer is None else CancelResponse.REJECT

    def begin_yield(self,peer):
        with self.lock:
            if self.current.is_cancel_requested:
                raise RuntimeError('Peer yielding canceled before dispatch')
            self.yielding_peer=peer

    def tf_pose(self,frame):
        tf=self.buffer.lookup_transform('map',frame,Time())
        age=self.now()-Time.from_msg(tf.header.stamp).nanoseconds/1e9
        if not 0<=age<=self.c['max_data_age_s']:raise RuntimeError('Yield TF stale: '+frame)
        t,q=tf.transform.translation,tf.transform.rotation
        return [t.x,t.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]

    def goal_pose(self,pose):
        msg=PoseStamped();msg.header.frame_id='map';msg.header.stamp=self.get_clock().now().to_msg()
        msg.pose.position.x,msg.pose.position.y=map(float,pose[:2])
        msg.pose.orientation.z=math.sin(pose[2]/2);msg.pose.orientation.w=math.cos(pose[2]/2)
        return msg

    def wait(self,predicate,timeout=15.,ownership=False):
        end=time.monotonic()+timeout
        while rclpy.ok():
            if ownership:self.check_owner()
            if predicate():return
            if time.monotonic()>=end:raise RuntimeError('Peer yield wait timed out')
            time.sleep(.025)  # Sensor/action callbacks run on the other executor thread.
        raise RuntimeError('ROS shutting down')

    def action(self,client,goal,timeout):
        self.wait(client.server_is_ready,2.,True)
        sent=client.send_goal_async(goal);self.wait(sent.done,timeout,True)
        handle=sent.result()
        if not handle.accepted:raise RuntimeError('Native planner rejected yielding request')
        result=handle.get_result_async()
        try:self.wait(result.done,timeout,True)
        except Exception:
            handle.cancel_goal_async();raise
        return result.result()

    def cleanup_motion(self):
        for peer,(handle,result,_) in list(self.pending.items()):
            if not result.done():
                canceled=handle.cancel_goal_async()
                self.wait(lambda:canceled.done() and result.done(),8.)
            if result.result().status not in (4,5,6):raise RuntimeError('Yield terminal status unknown')
            self.pending.pop(peer)
            if handle in self.handles:self.handles.remove(handle)

    def yield_blockers(self, failure, sequences, attempted):
        requester=failure['robot']
        last_error='No confirmed idle peer can yield'
        while self.unit.context is not None:
            context=self.unit.context
            for peer in context['candidates']:
                if peer in attempted or not self.unit.idle(peer):
                    continue
                if self.states.get(peer,{}).get('command_sequence') != sequences.get(peer):
                    continue
                try:
                    self.sequences={r:sequences[r] for r in (requester,peer)}
                    self.check_owner()
                    # The cached diagnosis can survive arbitrary unrelated authority updates.
                    parked=self.unit.pose(peer)
                    if math.dist(parked[:2],context['peers'][peer][:2]) > .12:
                        raise RuntimeError('Peer moved since blockage diagnosis')
                    attempted.append(peer)
                    self.unit.context=dict(context,peer=peer,parked=parked)
                    self.unit.select()
                    self.unit.dispatch()
                    while True:
                        outcome=self.unit.poll()
                        if outcome['complete']:
                            break
                        time.sleep(.05)
                    # Return the confirmed motion result. The navigation tree
                    # decides whether another yield is needed using real navigation.
                    return
                except (RuntimeError, TransformException) as error:
                    if getattr(error,'category','')=='fatal' or self.pending:
                        raise
                    last_error=str(error)
                    self.event('YIELD_PEER_SKIPPED',requester=requester,peer=peer,reason=last_error)
                    continue
                finally:
                    if not self.pending:
                        with self.lock:
                            self.yielding_peer=None
                        self.sequences={requester:sequences[requester]}
            else:
                raise RuntimeError(last_error)
        raise RuntimeError(last_error)

    def execute(self,handle):
        robot,operation=self.requesters.pop(id(handle.request))
        self.current=handle;self.requester=robot
        result=NavigateToPose.Result();reason='';fatal=False;attempted=[]
        self.event('REQUEST_STARTED', requester=robot, operation=operation,
                   goal=[handle.request.pose.pose.position.x, handle.request.pose.pose.position.y])
        try:
            if len(self.robots)<2:
                raise RuntimeError('No fleet peers')
            sequences={r:self.states.get(r,{}).get('command_sequence') for r in self.robots}
            self.sequences={robot:sequences[robot]}
            self.check_owner()
            p=handle.request.pose.pose.position
            failure=dict(robot=robot,goal=[p.x,p.y,0.])
            key=(p.x,p.y,sequences[robot])
            cached=self.diagnoses.pop(robot,None)
            peers=tuple(r for r in self.robots if r != robot)
            continuation=self.continuations.pop(robot,None)
            continuing=False
            if operation=='yield_checked_peer':
                if cached is not None and cached[0]==key and time.monotonic()-cached[1]<=2.0:
                    self.unit.context=cached[2]
                    sequences=cached[3]
                elif continuation is not None and continuation[0]==key:
                    continuing=True
                else:
                    raise RuntimeError('No current blockage diagnosis for this goal')
                # Only a vehicle implicated by this diagnosis can release it.
                peers=(continuation[1] if continuing else self.unit.context)['candidates']
            if self.lightweight:
                self.start_motion_inputs()
                self.wait_motion_inputs(peers)
            if continuing:
                self.unit.continue_yield(continuation[1])
            if operation!='yield_checked_peer':
                self.unit.diagnose([failure])
            if operation=='check_peer_blockage':
                self.check_owner()
                self.diagnoses[robot]=(key,time.monotonic(),self.unit.context,sequences)
            else:
                epoch=tuple(sorted(sequences.items()))
                if epoch!=self.epoch:self.unit.attempts.clear();self.epoch=epoch
                context=self.unit.context
                self.yield_blockers(failure,sequences,attempted)
                self.continuations[robot]=(key,context)
        except Exception as error:
            reason=str(error);fatal=getattr(error,'category','')=='fatal'
        try:self.cleanup_motion()
        except Exception as error:reason=str(error);fatal=True
        if self.lightweight:
            self.stop_motion_inputs()
        self.unit.context=None
        if fatal:self.fault=reason
        result.error_code=902 if fatal else 901 if reason else 0
        result.error_msg=reason
        if operation=='check_peer_blockage':
            self.event('CHECK_FINISHED', requester=robot, success=not reason,
                       error_code=result.error_code, reason=reason, fatal=fatal)
        if operation!='check_peer_blockage':
            self.event('YIELD_FINISHED',requester=robot,peers=attempted,
                       success=not reason,reason=reason,fatal=fatal)
        try:
            if handle.is_cancel_requested:handle.canceled()
            elif reason:handle.abort()
            else:handle.succeed()
        finally:
            self.current=None;self.sequences={}
            with self.lock:self.yielding_peer=None;self.busy=False
        return result


def main():
    rclpy.init();node=PeerYieldServer();executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
    try:executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
