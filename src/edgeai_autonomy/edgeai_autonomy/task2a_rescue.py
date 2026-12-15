"""Task 2A coordinator consuming only the frozen Task 1 handover and live ROS state.

Zone geometry and dwell durations are explicit development configuration until
final competition parameters are provided. No simulator target coordinates.
"""
import argparse
import itertools
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from scipy.ndimage import distance_transform_edt
from .midterm_rescue import Rescue
from .midterm_policy import footprint_clear, route_available, rescue_arrival
from .drive_odometry import axle_goal
from .task2a_contract import load_handover, target_zones, TargetDwell


class TaskBudgetExpired(RuntimeError):
    pass


def parking_options(grid, resolution, origin, zone, heading, clearance=.39):
    """Find a stop inside the defined zone; do not move or enlarge that zone."""
    distances=distance_transform_edt((grid>=0)&(grid<=25))*resolution
    center=np.asarray(zone['center'],dtype=float)
    radius=float(zone['radius'])-.12
    if radius<=0:return []
    candidates=[]
    # Centre first, followed by small symmetric offsets. This is target-relative.
    offsets=[(0.,0.)]
    for r in (.5*radius,radius):
        offsets.extend((r*math.cos(a),r*math.sin(a)) for a in np.linspace(0,2*math.pi,16,endpoint=False))
    for dx,dy in offsets:
        x,y=center+[dx,dy]
        for yaw in (heading,heading+math.pi):
            axle=axle_goal(x,y,yaw)
            col,row=np.floor((np.asarray(axle)-np.asarray(origin[:2]))/resolution).astype(int)
            if not (0<=row<grid.shape[0] and 0<=col<grid.shape[1]):continue
            if distances[row,col]<clearance+resolution:continue
            pose=(float(x),float(y),float(yaw))
            if footprint_clear(grid,resolution,origin[:2],pose,margin=.05):
                candidates.append(pose)
    return candidates


def approach_pose(grid,resolution,origin,pose,distance=.65):
    """Known-free straight entry at the final parking heading, including the body."""
    x,y,heading=pose
    for back in np.linspace(0.,distance,max(2,math.ceil(distance/.025)+1)):
        candidate=(x-back*math.cos(heading),y-back*math.sin(heading),heading)
        if not footprint_clear(grid,resolution,origin,candidate,margin=.05):return None
    return candidate


def docking_command(sample,pose):
    """Low-speed axle-pose feedback for a preflighted final entry segment."""
    current=axle_goal(sample['x'],sample['y'],sample['yaw'])
    goal=axle_goal(*pose)
    distance=math.dist(current,goal)
    heading=math.atan2(goal[1]-current[1],goal[0]-current[0]) if distance>.035 else pose[2]
    error=math.atan2(math.sin(heading-sample['yaw']),math.cos(heading-sample['yaw']))
    angular=max(-.25,min(.25,1.5*error))
    linear=min(.07,.6*distance)*max(0.,math.cos(error)) if distance>.025 and abs(error)<.35 else 0.
    return linear,angular


def static_route_available(grid, resolution, origin, start, goal, radius):
    """Reject permanent static disconnection before spending a dynamic wait budget."""
    distances=distance_transform_edt((grid>=0)&(grid<=25))*resolution
    inflated=np.where(distances>=radius,0,100)
    return route_available(inflated,resolution,origin,start,goal)


class Task2ARescue(Rescue):
    def __init__(self, handover, config, *, robot_count=2, allow_partial=False):
        super().__init__(robot_count)
        self.config=config
        self.bundle=load_handover(handover, allow_partial=allow_partial)
        self.targets=self.bundle['targets']
        self.completed={}
        self.attempts={t['id']:0 for t in self.targets}
        self.last_assignments={}
        self.task_started=None
        self.wall_started=None
        self.safe_mode=False
        self.map_data=self.bundle['map_data']
        self.map_origin=self.bundle['origin'][:2]
        self.zones={t['id']:target_zones(t,config['zones'][t['type']]) for t in self.targets} if 'zones' in config else {}

    def tick(self):
        super().tick()
        if self.task_started is not None and not self.safe_mode:
            if (self.now()-self.task_started>=float(self.config['task_timeout_sim_seconds'])
                    or time.monotonic()-self.wall_started>=float(self.config['task_timeout_wall_seconds'])):
                raise TaskBudgetExpired('Task 2A time limit reached')

    def wait_route_task(self,index,pose):
        sample=self.robots[index].sample()
        if sample and sample['valid'] and not static_route_available(
                self.map_data,self.bundle['resolution'],self.map_origin,
                axle_goal(sample['x'],sample['y'],sample['yaw']),axle_goal(*pose),
                float(self.config['global_planner_radius_m'])):
            self.robots[index].stop.publish(Twist())
            self.event('static_route_unavailable',robot=index+1,goal=list(pose))
            return False
        return (yield from super().wait_route_task(index,pose))

    def ready(self, task='2A'):
        for robot in self.robots:
            for name in ('amcl','map_server','controller_server','planner_server','behavior_server','bt_navigator'):
                client=robot.create_client(GetState,name+'/get_state')
                self.wait(client.service_is_ready,60,name+' service')
                deadline=time.monotonic()+60
                while time.monotonic()<deadline:
                    response=client.call_async(GetState.Request())
                    self.wait(response.done,10,name+' state')
                    if response.result().current_state.id==3:break
                    self.tick()
                else:raise RuntimeError(name+' did not activate')
                robot.destroy_client(client)
        self.wait(lambda:self.grid is not None and all(r.nav.server_is_ready() and r.sample() and r.sample()['valid']
                                                       for r in self.robots),90,'AMCL and Nav2')
        self.task_started=self.now();self.wall_started=time.monotonic()
        self.event('ready',task=task,target_ids=[t['id'] for t in self.targets],
                   handover=str(self.bundle['directory']),development_parameters=True)

    def departure(self):
        """Release the outer robot first, then the second after a minimum delay."""
        first=int(self.config.get('first_departure_robot',2))-1
        if first not in (0,1):raise ValueError('first_departure_robot must be 1 or 2')
        second=1-first
        start=self.now()
        self.event('departure_order',first_robot=first+1,second_robot=second+1,
                   minimum_delay_sim_seconds=self.config.get('departure_delay_sim_seconds',5.))
        if not self.drive([self.departure_task(first,force=True,
                distance=float(self.config.get('initial_departure_distance_m',.85)),speed=.10)])[0]:
            raise RuntimeError('First robot guarded departure failed')
        until=start+float(self.config.get('departure_delay_sim_seconds',5.))
        self.wait(lambda:self.now()>=until,20,'second departure delay')
        if not self.drive([self.departure_task(second,force=False,
                distance=float(self.config.get('second_departure_distance_m',.25)),speed=.05)])[0]:
            raise RuntimeError('Second robot guarded departure failed')

    def plans(self,target):
        normal=np.asarray(target['normal'][:2],dtype=float)
        heading=math.atan2(-normal[1],-normal[0])
        zones=self.zones[target['id']]
        options=[parking_options(self.map_data,self.bundle['resolution'],self.map_origin,z,heading,
                    float(self.config.get('planning_clearance_m',.39))) for z in zones]
        if len(zones)==2:
            # Both robots enter along the marker normal. Opposed headings can
            # require a full turn beside the already parked peer.
            options=[[p for p in opts if abs(math.atan2(math.sin(p[2]-heading),math.cos(p[2]-heading)))<.01
                      and approach_pose(self.map_data,self.bundle['resolution'],self.map_origin,p) is not None]
                     for opts in options]
        if any(not opts for opts in options):return []
        samples=[r.sample() for r in self.robots]
        if not all(s and s['valid'] for s in samples):return []
        plans=[]
        for assignment in itertools.permutations(range(2),len(zones)):
            for poses in itertools.product(*options):
                if len(poses)==2 and math.dist(poses[0][:2],poses[1][:2])<.55:continue
                cost=sum(math.dist((samples[i]['x'],samples[i]['y']),pose[:2]) for i,pose in zip(assignment,poses))
                plans.append((cost,assignment,poses))
        return sorted(plans,key=lambda p:p[0])

    def dwell(self,target,assignment):
        zones=self.zones[target['id']]
        seconds=float(self.config['dwell_seconds'][target['type']])
        rule=TargetDwell(target['id'],zones,seconds)
        self.event('holding',target_id=target['id'],target_type=target['type'],
                   robots=[i+1 for i in assignment],zones=zones,dwell_seconds=seconds)
        start=self.now();last_log=-math.inf
        while self.now()-start<seconds+20.:
            self.tick()
            samples={str(i+1):self.robots[i].sample() for i in assignment}
            valid={}
            for slot,index in enumerate(assignment):
                sample=samples[str(index+1)]
                self.robots[index].stop.publish(Twist())
                if not sample:continue
                sample=dict(sample)
                # Reject uncertain border occupancy; the zone itself is unchanged.
                uncertainty=max(.02,float(sample.get('position_sigma_m',0.)))
                sample['valid']=bool(sample['valid'] and math.dist((sample['x'],sample['y']),zones[slot]['center'])
                                     <= zones[slot]['radius']-uncertainty)
                valid[str(index+1)]=sample
            done=rule.update(self.now(),valid)
            if self.now()-last_log>=1. or done:
                self.event('hold_sample',target_id=target['id'],robots=[i+1 for i in assignment],samples=valid)
                last_log=self.now()
            if done:
                self.completed[target['id']]={'target_id':target['id'],'type':target['type'],
                    'robots':[i+1 for i in assignment],'completed_sim_time':self.now(),'since':rule.since,'zones':zones}
                self.event('rescue_completed',**self.completed[target['id']])
                return True
        self.event('hold_failed',target_id=target['id'],reason='continuous_dwell_timeout')
        return False

    def dock_task(self,index,pose,region):
        robot=self.robots[index]
        self.parked.discard(index)
        start=self.now();deadline=time.monotonic()+70.;last_log=-math.inf
        ok=False;reason='docking_timeout'
        self.event('docking_started',robot=index+1,goal=list(pose),target=region['name'])
        try:
            while self.now()-start<45. and time.monotonic()<deadline:
                sample=robot.sample()
                if not sample or not sample['valid']:
                    reason='localization_invalid';break
                accept = region.get('accept_position')
                if accept(sample) if accept else rescue_arrival(sample,region,pose):
                    ok = True
                    reason = 'rescue_region_reached' if accept else 'precise_parking_reached'
                    break
                v,w=docking_command(sample,pose)
                # Commands retain the laser/peer swept-footprint guard. A small
                # map preview is an additional check, never a replacement.
                preview=(sample['x']+.2*v*math.cos(sample['yaw']),
                         sample['y']+.2*v*math.sin(sample['yaw']),sample['yaw']+.2*w)
                if not footprint_clear(self.map_data,self.bundle['resolution'],self.map_origin,preview):
                    reason='map_preview_blocked';break
                command=Twist();command.linear.x=v;command.angular.z=w
                robot.stop.publish(command)
                if self.now()-last_log>=2.:
                    self.event('docking_progress',robot=index+1,sample=sample,
                               command_v_w=[v,w],guard_reason=robot.guard_detail.get('reason'))
                    last_log=self.now()
                yield
        finally:
            robot.stop.publish(Twist())
            if ok:self.parked.add(index)
            self.event('docking_result',robot=index+1,succeeded=ok,reason=reason,
                       elapsed_sim_seconds=self.now()-start,sample=robot.sample())
        return ok

    def execute_target(self,target,plan):
        _,assignment,poses=plan
        self.event('assigned',target_id=target['id'],target_type=target['type'],
                   robots=[i+1 for i in assignment],zones=self.zones[target['id']],parking=poses,
                   attempt=self.attempts[target['id']])
        # Sequential arrivals avoid reciprocal yielding deadlocks in narrow paths.
        # The first member waits in its own zone while the second approaches.
        for slot,(index,pose) in enumerate(zip(assignment,poses)):
            zone=self.zones[target['id']][slot]
            navigation_region={'name':f"{target['id']}:zone{slot}",'type':'normal',
                               'center':zone['center'],'radius':zone['radius']}
            if target['type']=='cooperative':
                approach=approach_pose(self.map_data,self.bundle['resolution'],self.map_origin,pose)
                if approach is None:
                    self.event('approach_unavailable',robot=index+1,target_id=target['id'])
                    return False
                staging={'name':f"{target['id']}:approach{slot}",'type':'normal',
                         'center':list(approach[:2]),'radius':.18,'precise_parking':True}
                if not self.navigate(index,approach,staging):return False
                navigation_region['precise_parking']=True
                if not self.drive([self.dock_task(index,pose,navigation_region)])[0]:return False
            elif not self.navigate(index,pose,navigation_region):return False
        return self.dwell(target,assignment)

    def enter_safe_mode(self):
        self.safe_mode=True
        results=[]
        pending = getattr(self, 'pending_goal', None)
        if pending is not None:
            self.wait(pending.done, 4., 'last goal acceptance')
            if pending.result().accepted:
                self.handles.append(pending.result())
        for handle in list(self.handles):
            handle.cancel_goal_async()
            results.append(handle.get_result_async())
        self.parked.update(range(len(self.robots)))
        end=time.monotonic()+6.
        stopped_at=self.now()
        while time.monotonic()<end:
            for robot in self.robots:robot.stop.publish(Twist())
            super().tick()
            if self.now()-stopped_at>=2. and all(result.done() for result in results):break
        if any(not result.done() for result in results):
            raise RuntimeError('Safe Mode could not acknowledge all cancelled navigation actions')
        self.event('safe_mode',completed_target_ids=sorted(self.completed),
                   remaining_target_ids=[t['id'] for t in self.targets if t['id'] not in self.completed])

    def run(self):
        result={'status':'failed','task':'2A','development_parameters':True}
        try:
            self.ready()
            if self.targets:self.departure()
            while len(self.completed)<len(self.targets):
                choices=[]
                for target in self.targets:
                    if target['id'] in self.completed or self.attempts[target['id']]>=self.config.get('max_target_attempts',2):continue
                    plans=self.plans(target)
                    if plans:choices.append((plans[0][0],target,plans))
                    else:self.event('no_safe_parking',target_id=target['id'])
                if not choices:raise RuntimeError('Incomplete targets have no feasible unexhausted assignment')
                _,target,plans=min(choices,key=lambda p:p[0])
                attempt=self.attempts[target['id']]
                self.attempts[target['id']]+=1
                # A failed assignment is not completed; try another pose/robot order.
                previous=self.last_assignments.get(target['id'])
                alternatives=[p for p in plans if p[1]!=previous] if previous is not None else plans
                plan=(alternatives or plans)[min(attempt,len(alternatives or plans)-1)]
                self.last_assignments[target['id']]=plan[1]
                if not self.execute_target(target,plan):
                    self.event('task_retry',target_id=target['id'],attempt=self.attempts[target['id']])
            result['status']='completed'
            self.event('completed',task='2A',completed_target_ids=sorted(self.completed))
        except TaskBudgetExpired as exc:
            result.update(status='time_limit',error=str(exc));self.event('time_limit')
        except (Exception,KeyboardInterrupt) as exc:
            result['error']=str(exc) or 'Interrupted';self.event('failed',reason=result['error'])
        finally:
            try:self.enter_safe_mode()
            except Exception as exc:
                result['safe_mode_error']=str(exc)
                result['status']='failed'
            result.update(completed_targets=list(self.completed.values()),attempts=self.attempts,
                          safe_mode=self.safe_mode,elapsed_sim_seconds=self.now()-self.task_started if self.task_started else 0.)
            (self.output/'task2a_rescue.json').write_text(json.dumps(result,indent=2)+'\n')
        return result['status']=='completed'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--handover',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    config=yaml.safe_load(args.config.read_text())
    rclpy.init(args=['--ros-args','-p',f'output:={args.output}'],signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node=None
    try:
        node=Task2ARescue(args.handover,config)
        success=node.run()
    finally:
        if node is not None:
            for robot in node.robots:robot.destroy_node()
            node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__=='__main__':main()
