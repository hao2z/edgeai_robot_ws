"""Task-local unit adapters. No task sequencing or navigation retry loops here.

Short Trigger endpoints are local to one task executor. Long work delegates to
Nav2 Actions. Canceling the owning Task Action terminates this backend and
confirms legacy Action cleanup before releasing the task slot.
"""
import argparse
from edgeai_runtime.clock_config import ros_time_argument
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import Trigger
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from rclpy.time import Time
from tf2_ros import TransformException
import yaml


class UnitFailure(RuntimeError):
    def __init__(self,reason,category='failure'):super().__init__(reason);self.category=category


class Units:
    joint_robots=()

    def __init__(self,task,c):
        self.task,self.c=task,c;self.directory=Path(c['directory']);root=Path(c['project_root'])
        self.pending={};self.arrived=set();self.selected=None;self.success=False;self.last=None
        self.failure_kind='initial';self.navigation_after=0.;self.last_sample=None;self.last_event=-100.
        self.alignment_started=None;self.last_target_poll=0.;self.last_nav_goal=None
        self.joint_check_started=None;self.joint_check_reason=None;self.joint_check_details={}
        self.navigation_deadlines={};self.condition_complete=False;self.fatal_reason=None
        self.failed_parking={}
        self.has_control=False
        if task!='cooperative_rescue':
            from edgeai_tasks.single_rescue import Rescue
            from edgeai_tasks.rescue_policy import validate_config,Dwell
            settings=yaml.safe_load((self.directory/'rescue-config.yaml').read_text());validate_config(settings)
            if 'robot' in c:settings['robot']=c['robot']
            settings['target_types']={str(t['id']):t['type'] for t in c.get('required_targets',[])}
            settings['continuous_mapping'] = bool(c.get('mapping', {}).get('continuous', False))
            self.node=Rescue(settings,self.directory);self.dwell=Dwell(settings);self.goal=None
            self.target_index=0;self.required_targets=c.get('required_targets',[])
        else:
            if c.get('fleet'):
                from edgeai_runtime.mission_fleet import validate_fleet
                validate_fleet(c['fleet'])
                if len(c['fleet']['task_robots'].get('cooperative_rescue',[]))<2:
                    raise ValueError('Cooperative-target rescue requires two eligible localized robots')
            from edgeai_tasks.cooperative_rescue import CooperativeRescue
            from edgeai_tasks.cooperative_policy import JointDwell
            settings_path = self.directory/'cooperative-rescue-config.yaml'
            if not settings_path.is_file():
                settings_path = root/'src/edgeai_mission/config/cooperative_rescue.yaml'
            localization_path = self.directory/'fleet-localization-config.yaml'
            if not localization_path.is_file():
                localization_path = root/'src/edgeai_mapping/config/fleet_localization.yaml'
            settings=yaml.safe_load(localization_path.read_text())
            settings.update(yaml.safe_load(settings_path.read_text()))
            settings['remote_execution'] = bool(c.get('remote_execution', False))
            if c.get('fleet'):
                settings['localization_namespaces']=c['fleet']['task_robots']['cooperative_rescue']
            check_limit=settings.get('dwell_check_timeout_s',30.)
            if not math.isfinite(check_limit) or check_limit<=0:
                raise ValueError('dwell_check_timeout_s must be positive and finite')
            if c.get('requested_target_ids'):
                settings['target_id'], = c['requested_target_ids']
            settings['continuous_mapping'] = bool(c.get('mapping', {}).get('continuous', False))
            self.node=CooperativeRescue(self.directory,settings,
                node_name=c.get('cooperative_instance','cooperative_rescue'))
            self.node.static_test=bool(c.get('cooperative_static_test',False))
            self.node.external_navigation=bool(c.get('external_navigation',False) or c.get('post_mapping_localization',False))
            self.node.mission_localization_required=bool(c.get('post_mapping_localization',False))
            self.dwell=JointDwell(settings['radius_m'],settings['dwell_s']+settings.get('settle_margin_s',0.),settings.get('dwell_data_grace_s',2.),settings.get('required_robot_count',2))

        if c.get('instruction_registry'):
            registry = c['instruction_registry']
            self.node.c['heading_required'] = False
            self.node.c['update_target_during_rescue'] = False
            if self.node.c.get('allowed_target_ids') is not None:
                self.node.c['allowed_target_ids'] = sorted(set(self.node.c['allowed_target_ids']) |
                    {target['id'] for target in registry['targets']})
            if task == 'cooperative_rescue':
                self.node.targets = registry
            else:
                self.node.rescue_target_registry = registry

    def reset_dwell(self):
        self.condition_complete=False
        if self.task!='cooperative_rescue':
            from edgeai_tasks.rescue_policy import Dwell
            self.dwell=Dwell(self.node.c)
        else:
            from edgeai_tasks.cooperative_policy import JointDwell
            self.dwell=JointDwell(self.node.c['radius_m'],self.node.c['dwell_s']+self.node.c.get('settle_margin_s',0.),self.node.c.get('dwell_data_grace_s',2.),self.node.c.get('required_robot_count',2))
        self.last_sample=None

    def joint_target(self, registry):
        """A missing marker is an explicit condition, never a bare StopIteration."""
        target=next((t for t in registry.get('targets',[]) if t.get('id')==self.node.c['target_id']
                     and t.get('type')=='cooperative' and t.get('yaw') is not None),None)
        if registry.get('frame_id')!='map' or target is None:
            raise UnitFailure('Cooperative target not localized; camera search required')
        return target

    def cancel_navigation(self,all_robots=False,shutting_down=False,robots=None):
        n=self.node
        for ns,entry in list(self.pending.items()):
            if robots is not None and ns not in robots:continue
            handle,future,goal=entry
            if future.done() and future.result().status==5 and not shutting_down:
                raise UnitFailure('Navigation canceled externally','fatal')
            if self.task=='cooperative_rescue' and not all_robots and robots is None and not future.done():continue
            if not future.done():
                canceled=handle.cancel_goal_async()
                n.wait(lambda:canceled.done() and future.done(),8.)
            if self.task=='cooperative_rescue' and handle in n.handles:n.handles.remove(handle)
            if self.task!='cooperative_rescue':n.goal_handle=None
            del self.pending[ns]
            self.navigation_deadlines.pop(ns,None)
        # A canceled task may have been inside a correction/search adapter.
        # Those actions use the same authority slot but are not navigation entries.
        extra=getattr(n,'goal_handle',None) if self.task!='cooperative_rescue' else None
        if extra is not None and extra.accepted:
            terminal=extra.get_result_async();canceled=extra.cancel_goal_async()
            n.wait(lambda:canceled.done() and terminal.done(),8.)
            n.goal_handle=None
        if all_robots:self.arrived.clear()
        return dict(complete=False)

    def dispatch(self):
        n=self.node
        if self.task!='cooperative_rescue':
            self.cancel_navigation(True);self.goal.update(n.latest_goal(self.goal));goals={n.robot:self.goal}
        else:
            if len(self.joint_robots)!=self.node.c.get('required_robot_count',2):raise UnitFailure('Cooperative parking must be assigned by fleet dispatch','fatal')
            parking=dict(zip(self.joint_robots,self.selected))
            order=getattr(n,'rescue_dispatch_order',parking)
            goals={ns:parking[ns] for ns in order}
        for ns,goal in goals.items():
            if ns in self.pending or ns in self.arrived:continue
            self.check_owner()
            client=n.rescue_client if self.task!='cooperative_rescue' else n.nav[ns]
            def ready():
                self.check_owner()
                state=n.state if self.task!='cooperative_rescue' else n.states.get(ns,{})
                return client.server_is_ready() and state.get('phase')=='IDLE'
            n.wait(ready,10.)
            if self.task!='cooperative_rescue':
                from geometry_msgs.msg import PoseStamped
                msg=PoseStamped();msg.header.frame_id='map';msg.header.stamp=n.get_clock().now().to_msg()
                msg.pose.position.x,msg.pose.position.y=goal['x'],goal['y']
                msg.pose.orientation.z=math.sin(goal['yaw']/2);msg.pose.orientation.w=math.cos(goal['yaw']/2)
            else:msg=n.goal_pose(goal)
            sent=client.send_goal_async(NavigateToPose.Goal(pose=msg));n.wait(sent.done,10.)
            handle=sent.result()
            if not handle.accepted:raise UnitFailure('Navigation goal rejected')
            self.pending[ns]=(handle,handle.get_result_async(),dict(goal) if self.task!='cooperative_rescue' else list(goal))
            self.navigation_deadlines.setdefault(ns,n.get_clock().now().nanoseconds/1e9+n.c['navigation_timeout_s'])
            if self.task!='cooperative_rescue':
                n.goal_handle=handle;self.last_nav_goal=dict(goal)
                n.navigation_attempts.append(dict(attempt=len(n.navigation_attempts)+1,goal=dict(goal),arrival_policy='rescue',accepted=True))
            else:
                n.handles.append(handle);n.event('NAVIGATING',robot=ns or 'robot1',goal=goal,concurrent=True,source='task_tree')
        return dict(complete=False)

    def poll_navigation(self):
        n=self.node;self.check_owner()
        if self.task!='cooperative_rescue':n.check_navigation_budget(n.navigation_started)
        if self.task!='cooperative_rescue' and time.monotonic()>=self.last_target_poll:
            self.last_target_poll=time.monotonic()+n.c.get('target_update_interval_s',1.)
            updated=n.latest_goal(self.goal)
            if n.goal_changed(self.goal,updated):
                self.goal.update(updated);self.failure_kind='target_updated'
                raise UnitFailure('Target changed; cancel and rebuild approach','target_updated')
        failures=[]
        for ns,(handle,future,goal) in list(self.pending.items()):
            if not future.done():
                if n.get_clock().now().nanoseconds/1e9>=self.navigation_deadlines[ns]:
                    canceled=handle.cancel_goal_async()
                    n.wait(lambda:canceled.done() and future.done(),8.)
                    if self.task!='cooperative_rescue':n.goal_handle=None
                    elif handle in n.handles:n.handles.remove(handle)
                    del self.pending[ns]
                    self.navigation_deadlines.pop(ns,None)
                    if self.task=='cooperative_rescue':self.failed_parking.setdefault(ns,[]).append(goal)
                    failures.append(f'{ns or "robot1"}: navigation timeout')
                continue
            terminal=future.result();okay=terminal.status==4 and terminal.result.error_code==0
            if terminal.status==5:raise UnitFailure('Navigation canceled externally','fatal')
            if self.task!='cooperative_rescue':
                n.goal_handle=None;n.navigation_attempts[-1].update(status=terminal.status,error_code=terminal.result.error_code)
            else:
                if handle in n.handles:n.handles.remove(handle)
                n.event('NAV_RESULT',robot=ns or 'robot1',status=terminal.status,error=terminal.result.error_code)
            del self.pending[ns]
            self.navigation_deadlines.pop(ns,None)
            if okay:self.arrived.add(ns)
            else:
                if self.task=='cooperative_rescue' and terminal.result.error_code!=ComputePathToPose.Result.START_OCCUPIED:
                    self.failed_parking.setdefault(ns,[]).append(goal)
                failures.append(f'{ns or "robot1"}: status={terminal.status}, error={terminal.result.error_code}')
        if failures:
            self.failure_kind='failure';raise UnitFailure('; '.join(failures))
        done=len(self.arrived)==(1 if self.task!='cooperative_rescue' else self.node.c.get('required_robot_count',2))
        if done:
            self.navigation_after=n.get_clock().now().nanoseconds/1e9;self.reset_dwell()
            if self.task=='cooperative_rescue':
                self.last=None
                self.joint_check_started=None
                self.joint_check_reason=None;self.joint_check_details={}
        return dict(complete=done)

    def check_single(self):
        n=self.node;self.check_owner();now=n.get_clock().now().nanoseconds/1e9
        if now-n.navigation_started>n.c['navigation_timeout_s']+n.c['dwell_s']+15:raise UnitFailure('Single rescue time budget exhausted')
        try:
            updated=n.latest_goal(self.goal)
            # Same target, newer estimate: let the measured task conditions
            # decide continuity. Camera jitter inside the rescue region is not
            # robot motion and must not restart an otherwise valid dwell.
            self.goal.update(updated);stamp,last=n.fresh_measurement(now,self.goal);self.last=last
            self.last['sample_time_s']=stamp
            if stamp<self.navigation_after:return dict(complete=False,needs_correction=False)
            from edgeai_tasks.rescue_alignment import correction
            correction_needed=n.c.get('alignment_enabled',False) and correction(n.c,self.goal,last) is not None
            done=self.dwell.update(stamp,last['rescue_distance_m'],last['yaw_error_rad'],last['linear_mps'],last['angular_rps'],position_limit=last['rescue_position_limit_m'])
            self.condition_complete=done
            return dict(complete=done,needs_correction=bool(correction_needed),
                distance_m=last['rescue_distance_m'],radius_m=last['rescue_position_limit_m'],
                yaw_error_rad=last['yaw_error_rad'],dwell_s=stamp-self.dwell.since if self.dwell.since is not None else 0.)
        except (TransformException,ValueError) as error:
            retained=self.dwell.awaiting_data(now)
            self.condition_complete=False
            return dict(complete=False,needs_correction=False,state='WAITING_DATA',reason=str(error),
                        dwell_retained=retained,
                        dwell_s=self.dwell.previous-self.dwell.since if retained else 0.)

    def wait_joint_data(self,now,reason,**details):
        self.joint_check_reason=reason
        # Kept for the timeout event, so a failed check says which input was late.
        self.joint_check_details=details
        retained=self.dwell.awaiting_data(now)
        self.condition_complete=False
        if not retained:self.last_sample=None
        elapsed=self.dwell.last-self.dwell.start if self.dwell.start is not None else 0.
        return dict(complete=False,needs_correction=False,state='WAITING_DATA',reason=reason,
                    dwell_retained=retained,dwell_s=elapsed,**details)

    def check_joint(self):
        from edgeai_tasks.cooperative_policy import rescue_yaw_error
        from edgeai_tasks.rescue_policy import heading_tolerance
        n=self.node;self.check_owner();now=n.now()
        if self.joint_check_started is None:self.joint_check_started=now
        limit=n.c.get('dwell_check_timeout_s',30.)
        if now-self.joint_check_started>=limit:
            reason=self.joint_check_reason or 'No stable continuous dwell'
            n.event('JOINT_CHECK_TIMEOUT',limit_ros_s=limit,reason=reason,
                    **self.joint_check_details)
            if self.selected and self.last:
                for ns, pose, distance, yaw in zip(self.joint_robots,self.selected,
                        self.last['distances_m'],self.last['yaw_errors_rad']):
                    if distance>n.c['radius_m'] or abs(yaw)>heading_tolerance(n.c):
                        self.arrived.discard(ns)
                        self.failed_parking.setdefault(ns,[]).append(pose)
            raise UnitFailure(f'Cooperative rescue dwell check timed out ({limit:g} ROS s): {reason}','dwell_timeout')
        # Re-evaluate both robots against the newest estimate. An estimate
        # update alone is not a violation of the continuous rescue conditions.
        n.refresh_target()
        try:
            if any(ns not in n.odom for ns in self.joint_robots):
                return self.wait_joint_data(now,'Assigned robot odometry unavailable')
            # Ages of each robot's newest odometry and map->base TF, in this node's clock.
            input_ages={};stamps=[]
            for ns in self.joint_robots:
                odom_ns=Time.from_msg(n.odom[ns].header.stamp).nanoseconds
                tf_ns=Time.from_msg(n.buffer.lookup_transform('map',ns+'/base_footprint',Time()).header.stamp).nanoseconds
                input_ages[ns]=dict(odom_age_s=round(now-odom_ns/1e9,3),tf_age_s=round(now-tf_ns/1e9,3))
                stamps+=[odom_ns,tf_ns]
            stamp=min(stamps);age=now-stamp/1e9
            if not 0<=age<=n.c['max_data_age_s'] or stamp/1e9<self.navigation_after:
                reason=('Pose sample ahead of clock' if age<0 else 'Pose sample stale'
                        if age>n.c['max_data_age_s'] else 'Pose sample before navigation completion')
                return self.wait_joint_data(now,reason,sample_time_s=stamp/1e9,sample_age_s=age,
                                            input_ages=input_ages)
            if stamp==self.last_sample:return dict(complete=False,needs_correction=False)
            distances=[];yaw_errors=[];poses=[];reasons=[];waiting=[]
            if not n.target_ready:waiting.append('Cooperative target estimate unavailable')
            for ns in self.joint_robots:
                p=n.tf_pose(ns+'/base_footprint',Time(nanoseconds=stamp))
                poses.append(list(p))
                distances.append(math.hypot(p[0]-n.target['x'],p[1]-n.target['y']))
                yaw_errors.append(rescue_yaw_error(p,n.target))
                v=n.odom[ns].twist.twist
                if math.hypot(v.linear.x,v.linear.y)>=.02 or abs(v.angular.z)>=.05:
                    reasons.append(ns+' moving')
                try:
                    if not n.localized(ns,require_data=True):reasons.append(ns+' localization quality invalid')
                except ValueError as error:waiting.append(str(error))
            heading_ok=[abs(e)<=heading_tolerance(n.c) for e in yaw_errors]
            in_range=[d<=n.c['radius_m'] for d in distances]
            blockers=reasons+waiting
            blockers.extend(ns+' outside rescue region' for ns,inside in zip(self.joint_robots,in_range) if not inside)
            blockers.extend(ns+' heading outside tolerance' for ns,ok in zip(self.joint_robots,heading_ok) if not ok)
            self.joint_check_reason='; '.join(blockers) or None
            # Missing callbacks are not evidence of motion or failed localization.
            # Physical violations still reset immediately, even during data skew.
            if waiting and not reasons and all(heading_ok) and all(d<=n.c['radius_m'] for d in distances):
                return self.wait_joint_data(now,'; '.join(waiting))
            valid=not reasons and not waiting
            self.last_sample=stamp
            done=self.dwell.update(stamp/1e9,distances,valid and all(heading_ok))
            self.last=dict(distances_m=distances,yaw_errors_rad=yaw_errors,dwell_s=n.c['dwell_s'],
                           poses=poses,sample_time_s=stamp/1e9)
            self.condition_complete=done
            if now-self.last_event>=1.:
                self.last_event=now;n.event('JOINT_STATUS',robots=list(self.joint_robots),distances_m=distances,yaw_errors_rad=yaw_errors,heading_ok=heading_ok,valid=valid,reasons=reasons+waiting,in_range=[d<=n.c['radius_m'] for d in distances],dwell_s=stamp/1e9-self.dwell.start if self.dwell.start is not None else 0.)
            if valid and (any(d>n.c['radius_m'] for d in distances) or not all(heading_ok)):
                if n.c.get('alignment_enabled',True):
                    return dict(complete=False,needs_correction=True,distances_m=distances,
                                yaw_errors_rad=yaw_errors,heading_ok=heading_ok)
                self.arrived={ns for ns,d,h in zip(self.joint_robots,distances,heading_ok) if d<=n.c['radius_m'] and h}
                for ns,pose,distance in zip(self.joint_robots,self.selected,distances):
                    if distance>n.c['radius_m']:self.failed_parking.setdefault(ns,[]).append(pose)
                reason='Outside rescue circle; reselect parking' if any(d>n.c['radius_m'] for d in distances) else 'Rescue heading outside tolerance; retry parking alignment'
                raise UnitFailure(reason,'outside' if all(heading_ok) else 'heading')
            return dict(complete=done,needs_correction=False,distances_m=distances,yaw_errors_rad=yaw_errors,heading_ok=heading_ok,radius_m=n.c['radius_m'],valid=valid,
                        reasons=reasons+waiting,dwell_s=stamp/1e9-self.dwell.start if self.dwell.start is not None else 0.)
        except (TransformException,ValueError) as error:
            return self.wait_joint_data(now,str(error))

    def check_owner(self):
        try:self.node.check_owner()
        except RuntimeError as error:raise UnitFailure(str(error),'fatal') from error

    def correct_joint(self):
        from edgeai_tasks.rescue_alignment import adjust_joint
        return adjust_joint(self)

    def invoke(self,op):
        if self.fatal_reason:raise UnitFailure(self.fatal_reason,'fatal')
        try:
            if self.has_control:self.check_owner()
            return self._invoke(op)
        except Exception as error:
            # Legacy algorithm waits can report ownership loss as RuntimeError.
            # Recheck before classifying it as a retryable calculation failure.
            if self.has_control:
                try:self.check_owner()
                except UnitFailure as lost:error=lost
            self.failure_kind=getattr(error,'category','failure')
            if self.failure_kind=='fatal':self.fatal_reason=str(error)
            raise error

    def _invoke(self,op):
        n=self.node
        if n.get_clock().now().nanoseconds/1e9>=n.deadline:raise UnitFailure('Task ROS budget exhausted','budget_exhausted')
        if op=='acquire':
            n.acquire_control();self.has_control=True;n.navigation_started=n.get_clock().now().nanoseconds/1e9
        elif op=='select_target':
            if self.task=='find_targets':
                target=self.required_targets[self.target_index]
                n.c.update(target_id=target['id'],target_type=target['type'],goal_source='detected_target')
                n.event('REQUIRED_TARGET',json.dumps(target))
            self.goal=n.select_current_goal();n.rescue_goal=self.goal
        elif op=='search_target':self.goal=n.find_target();n.rescue_goal=self.goal
        elif op=='next_target':
            self.target_index+=1
            return dict(complete=self.target_index>=len(self.required_targets))
        elif op=='check_targets':
            for target in self.required_targets:
                n.c.update(target_id=target['id'],target_type=target['type'],goal_source='detected_target')
                n.select_current_goal()
            self.condition_complete=True
        elif op=='select_approach':
            if not n.navigation_attempts:n.navigation_started=n.get_clock().now().nanoseconds/1e9
            self.arrived.clear();self.goal.update(n.latest_goal(self.goal))
            if n.c.get('approach_selection',{}).get('enabled'):self.goal.update(n.choose_approach(self.goal,exclude_current=self.failure_kind=='failure',started=n.navigation_started))
        elif op=='cancel_navigation':return self.cancel_navigation()
        elif op=='cancel_all_navigation':return self.cancel_navigation(True)
        elif op=='dispatch_navigation':return self.dispatch()
        elif op=='poll_navigation':return self.poll_navigation()
        elif op=='inside_rescue_region':
            self.check_owner()
            if self.failure_kind=='target_updated':raise UnitFailure('Rebuild approach for updated target','target_updated')
            self.cancel_navigation(True)
            try:
                _,m=n.fresh_measurement(n.get_clock().now().nanoseconds/1e9,self.goal)
                if m['rescue_distance_m']>m['rescue_position_limit_m']:raise ValueError('Outside task region')
            except (TransformException,ValueError) as error:raise UnitFailure(str(error),self.failure_kind) from error
        elif op=='check_rescue':return self.check_single() if self.task!='cooperative_rescue' else self.check_joint()
        elif op=='correct':
            if self.task=='cooperative_rescue':return self.correct_joint()
            from edgeai_tasks.rescue_alignment import adjust
            now=n.get_clock().now().nanoseconds/1e9
            if self.alignment_started is None:self.alignment_started=now
            if now-self.alignment_started>n.c.get('alignment_timeout_s',60.) or len(n.alignment_attempts)>=n.c.get('alignment_max_actions',20):raise UnitFailure('Correction budget exhausted')
            self.reset_dwell();adjust(n,self.goal,self.last);self.navigation_after=n.get_clock().now().nanoseconds/1e9
        elif op=='record_success':self.record_success()
        else:raise UnitFailure('Unregistered unit: '+op)
        return {}

    def record_success(self):
        n=self.node
        self.check_owner()
        if not self.condition_complete:raise UnitFailure('Rescue conditions have not passed','fatal')
        if self.task=='find_targets':
            result=dict(success=True,required_targets=self.required_targets,search_attempts=n.search_attempts)
        elif self.task=='single_rescue':
            result=dict(success=True,robot=getattr(n,'robot','robot1'),goal=self.goal,measurement=self.last,dwell_s=n.c['dwell_s'],target_id=self.goal['target_id'],task_state='completed',judge='estimated map pose',navigation_attempts=n.navigation_attempts,alignment_attempts=n.alignment_attempts)
        else:result=dict(success=True,target_id=n.target['id'],robots=list(self.joint_robots),distances_m=self.last['distances_m'],yaw_errors_rad=self.last['yaw_errors_rad'],dwell_s=n.c['dwell_s'],goals=self.selected,alignment_attempts=getattr(self,'joint_corrections',[]))
        if self.task in ('single_rescue','cooperative_rescue'):
            from rescue_success_log import success_evidence
            from edgeai_tasks.rescue_policy import heading_tolerance
            parking_offset = None
            if self.task=='single_rescue':
                m=self.last;g=self.goal
                offset=g.get('approach_distance_m',n.c['normal_offset_m'])
                if n.c.get('goal_source') == 'detected_target' and 'target_radius_m' not in n.c:
                    parking_offset = (offset, g.get('approach_angle_rad', 0.))
                target_pose=([g['x']+offset*math.cos(g['yaw']),g['y']+offset*math.sin(g['yaw']),g['yaw']]
                             if n.c.get('goal_source')=='detected_target' else [g['x'],g['y'],g['yaw']])
                poses=[[m['x'],m['y'],m['yaw']]];distances=[m['rescue_distance_m']];errors=[m['yaw_error_rad']]
                radius=m['rescue_position_limit_m'];stamp=m['sample_time_s']
            else:
                target_pose=[n.target['x'],n.target['y'],n.target['yaw']]
                poses=self.last['poses'];distances=self.last['distances_m'];errors=self.last['yaw_errors_rad']
                radius=n.c['radius_m'];stamp=self.last['sample_time_s']
            evidence,messages=success_evidence(self.directory,self.task,result['target_id'],target_pose,poses,distances,errors,
                                              radius,heading_tolerance(n.c),n.c['dwell_s'],stamp,
                                              n.c.get('stopped_linear_mps',.02),n.c.get('stopped_angular_rps',.05),wait_s=3.,
                                              robots=[getattr(n,'robot','robot1')] if self.task=='single_rescue' else self.joint_robots,
                                              pump=getattr(n, 'pump_peers', None), parking_offset=parking_offset,
                                              heading_required=n.c.get('heading_required', True))
            result['success_evidence']=evidence
            for message in messages:
                if self.task=='single_rescue':n.event('SUCCESS_POSE',message)
                else:n.event('SUCCESS_POSE',summary=message)
        path = getattr(self, 'result_path', None) or self.directory/(
            'target-search-result.json' if self.task=='find_targets' else
            'rescue-result.json' if self.task=='single_rescue' else 'cooperative-result.json')
        tmp = path.with_suffix('.tmp')
        tmp.write_text(json.dumps(result, ensure_ascii=False, indent=2))
        tmp.replace(path)
        self.success=True

    def close(self):
        self.node.closing=True
        self.node.deadline=self.node.get_clock().now().nanoseconds/1e9+35.
        errors=[]
        try:
            try:self.cancel_navigation(True,shutting_down=True)
            except Exception as error:errors.append(str(error))
            try:
                if self.task!='cooperative_rescue':self.node.finish()
                else:self.node.close()
            except Exception as error:errors.append(str(error))
        finally:self.node.destroy_node()
        if errors:raise RuntimeError('; '.join(errors))


def drain_data_callbacks(executor, limit):
    """Run ready data work, returning immediately when the queue is empty.

    Same single-threaded Task execution as rclpy's executor, with an explicit
    empty-queue signal. Service callbacks and legacy nested waits run later on
    this thread, so they never spin concurrently with this drain.
    """
    deadline=time.monotonic()+.005
    worked=False
    for _ in range(limit):
        try:handler,_,_=executor.wait_for_ready_callbacks(timeout_sec=0.)
        except rclpy.executors.TimeoutException:
            # A zero-timeout generator also raises after yielding one ready
            # batch. That does not prove DDS queues are empty: poll once more.
            if not worked or time.monotonic()>=deadline:break
            worked=False
            continue
        handler()
        worked=True
        error=handler.exception()
        if error is not None:raise error
        handler.result()
        if time.monotonic()>=deadline:break


def main():
    p=argparse.ArgumentParser();p.add_argument('--task',choices=('explore','find_targets','single_rescue','cooperative_rescue','fleet_rescue'),required=True);p.add_argument('--config',type=Path,required=True)
    p.add_argument('--target-ids',type=int,nargs='+')
    a=p.parse_args();c=json.loads(a.config.read_text())
    if a.target_ids:c['requested_target_ids']=a.target_ids
    root=Path(c['project_root'])
    # Spawned backends must import the canonical source modules even when the
    # installed package overlay predates a newly added task implementation.
    sys.path[:0]=[str(root/'src/edgeai_mission'), str(root/'src/edgeai_runtime'), str(root/'src/edgeai_mapping'),str(root/'src/edgeai_navigation'),
                  str(root/'src/edgeai_navigation/scripts'),str(root/'src/edgeai_exploration')]
    if c.get('instruction_options'):
        from edgeai_tasks.instruction_plan import prepare_instruction
        c = prepare_instruction(c, c['instruction_options']['tasks'])
    rclpy.init(args=['--ros-args','-p',ros_time_argument(c)])
    stopping=[False]
    units=None
    def request_stop(*_):
        # Install before construction: SIGTERM must not invalidate the context
        # while a fleet's subscriptions/action clients are still being created.
        stopping[0]=True
        if units is not None:
            for data_node in getattr(units,'data_nodes',[units.node]):data_node.stop_requested=True
    signal.signal(signal.SIGTERM,request_stop)
    if a.task=='explore':
        from edgeai_tasks.exploration import ExplorationUnits
        units=ExplorationUnits(c)
    elif a.task=='find_targets':
        from edgeai_tasks.fleet_search import FleetSearchUnits
        units=FleetSearchUnits(c)
    elif a.task=='single_rescue':
        from edgeai_tasks.fleet_rescue import FleetRescueUnits
        units=FleetRescueUnits(c, Units)
    else:
        from edgeai_tasks.mixed_rescue import MixedRescueUnits
        if a.task=='cooperative_rescue':
            budgets=c['task_timeout_s']
            c=dict(c,task_timeout_s=dict(budgets,fleet_rescue=budgets['cooperative_rescue']))
        units=MixedRescueUnits(c, Units, accept_late_targets=a.task=='fleet_rescue')
        if a.task=='cooperative_rescue':units.result_name='cooperative-result.json'
    server=Node(a.task+'_unit_backend');result=dict(success=False)
    if hasattr(units,'operations'):
        operations=units.operations
    else:
        operations=['acquire','poll','dispatch','check_complete','cancel_all_navigation',
                    'record_success','refresh_frontier_goals']
        if a.task=='find_targets':operations.append('record_search_result')
    audit_seen = {}
    def handle(op,response):
        try:data=dict(success=True,**units.invoke(op))
        except Exception as error:data=dict(success=False,reason=str(error),category=getattr(error,'category','failure'))
        response.success=data['success'];response.message=json.dumps(data)
        signature = json.dumps(data, sort_keys=True)
        previous, stamp = audit_seen.get(op, (None, -float('inf')))
        now = time.monotonic()
        if (os.environ.get('EDGEAI_RUNTIME_PROFILE') != 'performance' or not data['success']
                or signature != previous or now-stamp >= 5.):
            audit_seen[op] = (signature, now)
            with (units.directory/'task-unit-events.jsonl').open('a') as f:
                f.write(json.dumps(dict(task=a.task,operation=op,wall_time=time.time(),
                    sim_time=units.node.get_clock().now().nanoseconds/1e9,**data))+'\n')
        return response
    services=[server.create_service(Trigger,'/mission/tasks/'+a.task+'/units/'+op,lambda req,res,op=op:handle(op,res)) for op in operations]
    # Legacy algorithms spin their own data node while awaiting ROS replies.
    # The service callback must therefore use a separate executor, never the
    # global executor used by those waits (nested spin is rejected by rclpy).
    service_executor=SingleThreadedExecutor();service_executor.add_node(server)
    # Keep data nodes registered. rclpy.spin_once(node) otherwise adds/removes
    # each node on every poll and rebuilds the executor wait set thousands of
    # times per second. Nested algorithm waits use this same global executor;
    # rclpy preserves nodes which were already registered by the caller.
    data_executor=rclpy.get_global_executor()
    data_nodes=getattr(units,'data_nodes',[units.node])
    for data_node in data_nodes:data_executor.add_node(data_node)
    def ready(_request,response):
        response.success=not stopping[0]
        response.message='ready' if response.success else 'stopping'
        return response
    readiness=server.create_service(Trigger,'/mission/tasks/'+a.task+'/ready',ready)
    try:
        while rclpy.ok() and not stopping[0]:
            # Drain data callbacks before the next service. One spin per 20 ms
            # cannot keep up with TF + clock + odometry + authority streams.
            drain_data_callbacks(data_executor,32*len(data_nodes))
            service_executor.spin_once(timeout_sec=.01)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException,rclpy.executors.ShutdownException):pass
    finally:
        try:
            units.close()
            result.update(success=units.success,cleanup_ok=True,
                          fatal=bool(getattr(units,'fatal_reason',None)))
        except Exception as error:result.update(success=False,reason='Cleanup failed: '+str(error))
        saved=units.directory/('exploration-result.json' if a.task=='explore' else 'target-search-result.json' if a.task=='find_targets' else 'rescue-result.json' if a.task=='single_rescue' else 'fleet-rescue-result.json' if a.task=='fleet_rescue' else 'cooperative-result.json')
        if saved.exists() and (result['success'] or a.task in ('find_targets','single_rescue','cooperative_rescue','fleet_rescue')):
            result['task_result']=json.loads(saved.read_text())
        if hasattr(units,'completed'):result['completed_target_ids']=list(units.completed)
        if hasattr(units,'instruction_revision'):result['instruction_revision']=units.instruction_revision
        path=units.directory/('task-'+a.task+'-worker-result.json');path.write_text(json.dumps(result))
        service_executor.shutdown();server.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return 0 if result['success'] else 1


if __name__=='__main__':raise SystemExit(main())
