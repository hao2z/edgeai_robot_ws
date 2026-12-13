"""Validated Task 1 handover and rule-parametrized Task 2A rescue zones.

This module consumes mapped marker poses, never simulator geometry or IDs.
"""
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
import numpy as np
from PIL import Image
import yaml
from .midterm_policy import ContinuousHold
from .stage_contract import RobotState, Target


def _finite_vector(value, length, label):
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise ValueError('Invalid '+label)
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in value):
        raise ValueError('Nonfinite or nonnumeric '+label)
    return np.asarray(value, dtype=float)


def _local_file(directory, name):
    if not isinstance(name, str) or not name or Path(name).is_absolute() or '..' in Path(name).parts:
        raise ValueError('Handover file must have a relative local path')
    path=(directory/name).resolve()
    if not path.is_relative_to(directory) or not path.is_file():
        raise ValueError('Handover file missing or outside bundle: '+name)
    return path


def read_robot_states(path, cutoff=math.inf):
    robots = []
    with path.open(newline='', encoding='utf-8') as stream:
        for row in csv.DictReader(stream):
            if row.get('localized') not in ('True', 'False'):
                raise ValueError('Invalid localization flag')
            row['localized'] = row['localized'] == 'True'
            row['task_id'] = row['task_id'] or None
            for key in ('sample_s', 'x_m', 'y_m', 'yaw_rad', 'linear_mps', 'angular_radps'):
                row[key] = float(row[key]) if row[key] else None
            robot = RobotState(**row)
            if robot.sample_s is not None and robot.sample_s > cutoff:
                raise ValueError('Post-cutoff robot sample')
            robots.append(robot)
    if len(robots) != 4 or len({r.robot_id for r in robots}) != 4:
        raise ValueError('Expected four distinct robots')
    return robots


def _stage_rows(verified, manifest, targets):
    """Version 1 extensions are optional only for historical completed bundles."""
    if manifest.get('stop_confirmed') is not True:
        raise ValueError('Stage stop was not confirmed')
    start, elapsed, sample, cutoff = _finite_vector(
        [manifest.get(key) for key in ('stage_start_sim_s', 'stage_elapsed_s', 'map_sample_s',
                                      'completed_sim_time')], 4, 'stage times')
    if min(start, elapsed, sample) < 0 or sample > elapsed + 1e-8 or abs(start+elapsed-cutoff) > 1e-8:
        raise ValueError('Inconsistent stage window')
    if manifest.get('robots_csv') != 'robots.csv' or manifest.get('targets_csv') != 'targets.csv':
        raise ValueError('Unexpected CSV reference')
    robots = read_robot_states(verified['robots.csv'], elapsed)
    with verified['targets.csv'].open(newline='', encoding='utf-8') as stream:
        rows = [Target(r['target_id'], int(r['marker_id']), r['kind'], float(r['x_m']),
                       float(r['y_m']), int(r['required_robots']), r['frame_id'])
                for r in csv.DictReader(stream)]
    if rows != [Target.from_marker(t) for t in targets]:
        raise ValueError('CSV does not match frozen target geometry')
    return robots


def load_handover(path, *, allow_partial=False):
    """Verify manifest and referenced bytes before consuming map/target geometry."""
    path=Path(path).resolve()
    manifest_path=path/'handover.json' if path.is_dir() else path
    directory=manifest_path.parent
    manifest=json.loads(manifest_path.read_text())
    partial = (allow_partial and manifest.get('status') == 'partial'
               and manifest.get('completion_basis') in ('time_limit', 'referee_stop')
               and manifest.get('stop_confirmed') is True)
    if (manifest.get('schema_version') != 1 or manifest.get('task') != 'task1'
            or (not partial and manifest.get('status') != 'completed') or manifest.get('frame_id') != 'map'):
        raise ValueError('Unsupported or incomplete Task 1 handover')
    hashes=manifest.get('sha256')
    if not isinstance(hashes, dict) or not hashes:
        raise ValueError('Missing handover hashes')
    if (partial or 'stage_elapsed_s' in manifest) and not {'robots.csv', 'targets.csv'} <= hashes.keys():
        raise ValueError('Missing Stage 1 CSV hashes')
    verified={}
    for name,digest in hashes.items():
        file=_local_file(directory,name)
        if not isinstance(digest,str) or len(digest)!=64 or hashlib.sha256(file.read_bytes()).hexdigest()!=digest:
            raise ValueError('Handover hash mismatch: '+name)
        verified[name]=file
    map_name,target_name=manifest.get('map'),manifest.get('targets')
    if map_name not in verified or target_name not in verified:
        raise ValueError('Map and targets must be hashed')
    metadata=yaml.safe_load(verified[map_name].read_text())
    image_name=metadata.get('image')
    # Map image references are relative to its YAML, and must be hashed too.
    image=_local_file(verified[map_name].parent,image_name)
    image_key=image.relative_to(directory).as_posix()
    if image_key not in verified:
        raise ValueError('Map image must be hashed')
    resolution=metadata.get('resolution')
    if not isinstance(resolution,(int,float)) or not math.isfinite(resolution) or resolution<=0:
        raise ValueError('Invalid map resolution')
    origin=_finite_vector(metadata.get('origin'),3,'map origin')
    if abs(origin[2])>1e-9:
        raise ValueError('Rotated map YAML origin is not supported by this grid planner')
    if metadata.get('mode','trinary')!='trinary' or metadata.get('negate',0) not in (0,1):
        raise ValueError('Only trinary map encoding is supported')
    free,occupied=metadata.get('free_thresh'),metadata.get('occupied_thresh')
    if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in (free,occupied)) or not 0<=free<occupied<=1:
        raise ValueError('Invalid occupancy thresholds')
    with Image.open(image) as source:
        pixels=np.asarray(source.convert('L'),dtype=float)[::-1]
    probability=pixels/255. if metadata.get('negate',0) else (255.-pixels)/255.
    data=np.full(probability.shape,-1,dtype=np.int8)
    data[probability<free]=0
    data[probability>occupied]=100
    document=json.loads(verified[target_name].read_text())
    if document.get('schema_version')!=1 or document.get('frame_id')!='map' or not isinstance(document.get('targets'),list):
        raise ValueError('Invalid target document')
    targets=document['targets'];seen=set()
    if manifest.get('target_count')!=len(targets):
        raise ValueError('Target count mismatch')
    for target in targets:
        marker=target.get('id')
        if not isinstance(marker,int) or isinstance(marker,bool) or marker<0 or marker in seen:
            raise ValueError('Invalid or duplicate marker ID')
        seen.add(marker)
        if target.get('type') not in ('normal','cooperative') or target.get('frame_id')!='map':
            raise ValueError('Invalid target type/frame')
        _finite_vector(target.get('position'),3,'target position')
        normal=_finite_vector(target.get('normal'),3,'target normal')
        quaternion=_finite_vector(target.get('quaternion_xyzw'),4,'target quaternion')
        if abs(float(normal@normal)-1)>.02 or np.linalg.norm(normal[:2])<.7:
            raise ValueError('Target normal must be unit and sufficiently horizontal')
        if abs(float(quaternion@quaternion)-1)>.01:
            raise ValueError('Target quaternion must be unit')
    robots = _stage_rows(verified, manifest, targets) if partial or 'stage_elapsed_s' in manifest else None
    return dict(directory=directory,robots=robots,map_yaml=verified[map_name],map_data=data,
                resolution=float(resolution),origin=origin.tolist(),targets=targets,manifest=manifest)


def target_zones(target,rule):
    """Derive zone centres in map from observed marker outward normal and tangent."""
    normal=_finite_vector(target['normal'],3,'target normal')[:2]
    if np.linalg.norm(normal)<.7:raise ValueError('Invalid marker plane')
    normal=normal/np.linalg.norm(normal)
    tangent=np.array([-normal[1],normal[0]])
    center=_finite_vector(target['position'],3,'target position')[:2]
    offsets=rule['lateral_offsets_m'];expected=1 if target['type']=='normal' else 2
    if target['type'] not in ('normal','cooperative') or len(offsets)!=expected:
        raise ValueError('Zone count does not match target type')
    offsets=_finite_vector(offsets,expected,'lateral offsets')
    distance,radius=rule['normal_offset_m'],rule['radius_m']
    if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in (distance,radius)) or distance<0 or radius<=0:
        raise ValueError('Invalid rescue zone dimensions')
    if len(set(offsets.tolist()))!=expected:raise ValueError('Rescue zones must be distinct')
    return [dict(name=f"target_{target['id']}_zone_{i+1}",
                 center=(center+normal*distance+tangent*offset).tolist(),radius=float(radius))
            for i,offset in enumerate(offsets)]


class TargetDwell:
    """Same distinct robots must continuously remain stationary in their zones."""
    def __init__(self,target_id,zones,seconds):
        if not zones or not math.isfinite(seconds) or seconds<=0:raise ValueError('Invalid dwell rule')
        self.target_id,self.zones=target_id,zones
        self.hold=ContinuousHold(1.,seconds)
        self.assignment=None
        self.completed=False

    @property
    def since(self):
        return self.hold.since

    def update(self,stamp,robots):
        if self.completed:return True
        available={key:value for key,value in robots.items() if value and value.get('valid') and value.get('stationary')
                   and all(math.isfinite(value[k]) for k in ('x','y'))}
        assignments=itertools.permutations(available,len(self.zones))
        valid=[]
        for assignment in assignments:
            distances=[math.hypot(available[key]['x']-zone['center'][0],available[key]['y']-zone['center'][1])/zone['radius']
                       for key,zone in zip(assignment,self.zones)]
            if all(d<=1 for d in distances):valid.append((assignment,distances))
        chosen=next((x for x in valid if x[0]==self.assignment),valid[0] if valid else None)
        if chosen is None:
            self.assignment=None;self.hold.update(stamp,[],False);return False
        assignment,distances=chosen
        if assignment!=self.assignment:self.hold.since=None
        self.assignment=assignment
        self.completed=self.hold.update(stamp,distances,True)
        return self.completed


class MissionProgress:
    def __init__(self,target_ids):
        ids=list(target_ids)
        if len(set(ids))!=len(ids):raise ValueError('Duplicate target ID')
        self.required=set(ids);self.completed=set()

    def complete(self,target_id):
        if target_id not in self.required:raise ValueError('Unknown target completion')
        self.completed.add(target_id)

    @property
    def safe_mode(self):
        return self.completed==self.required
