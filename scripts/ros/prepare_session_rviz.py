#!/usr/bin/env python3
"""Shared RViz runtime configuration for ordinary and static-map fleet missions."""
from pathlib import Path
import sys,yaml,os
sys.path.insert(0,str(Path(__file__).resolve().parent))
from robot_colors import rviz_color
from copy import deepcopy
source,output=map(Path,sys.argv[1:3]);config=yaml.safe_load(source.read_text())
manager=config['Visualization Manager']
view_frame='map' if os.environ.get('EDGEAI_NAVIGATION_TEST')=='true' else 'arena'
manager['Global Options']['Fixed Frame']=view_frame
manager['Views']['Current']={
    'Class':'rviz_default_plugins/TopDownOrtho', 'Name':'North up',
    'Target Frame':view_frame, 'Angle':0.0, 'X':0.0, 'Y':0.0, 'Scale':80.0}
frame_rate=int(os.environ.get('EDGEAI_RVIZ_FPS','30'))
if not 1 <= frame_rate <= 120:
    raise SystemExit('EDGEAI_RVIZ_FPS must be 1..120')
manager['Global Options']['Frame Rate']=frame_rate
nav=yaml.safe_load(Path(sys.argv[5]).read_text())
local=nav['local_costmap']['local_costmap']['ros__parameters']
depth_enabled='depth_layer' in local['plugins'] and local['depth_layer'].get('enabled',True)
joint_mapping=os.environ.get('EDGEAI_JOINT_MAPPING')=='true'
for display in manager['Displays']:
    if display.get('Name')=='Depth costmap input (cyan)':
        display['Enabled']=depth_enabled and display.get('Enabled',False)
        display['Value']=display['Enabled']
    if sys.argv[3]=='true' and display.get('Name')=='SLAM map (occupancy)':
        display['Name']='True map (world coordinates)'
    if sys.argv[4]=='rpp' and display.get('Name')=='Local trajectory (pink)':
        display['Name']='RPP collision arc (pink)';display['Topic']['Value']='/lookahead_collision_arc'
if sys.argv[4]=='rpp':
    manager['Displays'].append({'Class':'rviz_default_plugins/PointStamped',
        'Name':'RPP lookahead point','Enabled':True,'Value':True,
        'Color':'255; 190; 0','Radius':0.05,'History Length':1,
        'Topic':{'Value':'/lookahead_point','Depth':1,'Reliability Policy':'Reliable','Durability Policy':'Volatile'}})
configured_names=nav['bt_navigator']['ros__parameters'].get('recovery_robot_names') or ['robot1']
names=os.environ.get('EDGEAI_ROBOT_NAMES', ','.join(configured_names)).split(',')
primary=names[0]
for display in manager['Displays']:
    if display.get('Topic',{}).get('Value')=='/local_costmap/published_footprint':
        display.update(Name='Robot footprint',Enabled=True,Value=True,Color=rviz_color(primary))
if len(names)>1:
    shared=[]
    groups=[[] for _ in names]
    for display in manager['Displays']:
        field='Description Topic' if display.get('Class')=='rviz_default_plugins/RobotModel' else 'Topic'
        topic=display.get(field,{}).get('Value','')
        if topic in ('','/map','/targets/markers','/explore/frontiers'):
            shared.append(display)
            continue
        for index,(robot,group) in enumerate(zip(names,groups)):
            if index and topic.startswith('/camera/') and not (depth_enabled or joint_mapping):
                continue
            item=deepcopy(display)
            item[field]['Value']='/'+robot+topic
            update=item.get('Update Topic',{})
            if update.get('Value','').startswith('/'):
                update['Value']='/'+robot+update['Value']
            if topic in ('/plan','/local_plan','/lookahead_collision_arc'):
                item['Color']=rviz_color(robot,index)
                label='Global path' if topic=='/plan' else 'Local path / arc'
                item['Name']=label+' · '+robot
                # Lines ignores width and renders 1 px; Billboards stays visible remotely.
                item['Line Style']='Billboards'
                item['Line Width']=.04 if topic=='/plan' else .02
            if topic=='/local_costmap/published_footprint':
                item.update(Name='Robot footprint · '+robot,Enabled=True,Value=True,
                            Color=rviz_color(robot,index))
            if topic.endswith('/costmap'):
                item['Enabled']=item['Value']=False
            if topic=='/truth/markers':
                item['Name']='Simulation truth overlay · '+robot
            group.append(item)
    manager['Displays']=shared+[
        {'Class':'rviz_common/Group','Name':robot,'Enabled':True,'Displays':group}
        for robot,group in zip(names,groups)]
if joint_mapping:
    for display in manager['Displays']:
        if display.get('Topic',{}).get('Value')=='/explore/frontiers':
            display['Topic']['Value']='/'+primary+'/explore/frontiers'
shared_prefixes=tuple('/'+r+'/' for r in names)+(
    '/map','/targets/','/mission/','/joint_mapping/','/exploration/',
    '/target_search/','/single_rescue/','/cooperative_rescue/')
def scope_primary(value):
    if isinstance(value,dict):return {k:scope_primary(v) for k,v in value.items()}
    if isinstance(value,list):return [scope_primary(v) for v in value]
    if isinstance(value,str):
        if value in ('base_link','base_footprint','odom','camera_optical_frame'):return primary+'/'+value
        if value.startswith('/') and not value.startswith(shared_prefixes):return '/'+primary+value
    return value
config=scope_primary(config)
output.write_text(yaml.safe_dump(config,sort_keys=False))
