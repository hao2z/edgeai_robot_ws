"""Public SLAM only; robot navigation/exploration are composed by the mission."""
import json
import math
import os
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    simulated=LaunchConfiguration('use_sim_time').perform(context).lower()=='true'
    directory=Path(LaunchConfiguration('directory').perform(context))
    directory.mkdir(parents=True,exist_ok=True)
    share=Path(get_package_share_directory('edgeai_mapping'))
    config=yaml.safe_load((share/'config/joint_mapping.yaml').read_text())
    bounds=json.loads(LaunchConfiguration('body_bounds').perform(context))
    if len(bounds)!=4:
        raise ValueError('Expected xmin,xmax,ymin,ymax')
    robots=json.loads(LaunchConfiguration('robots').perform(context))
    priors=json.loads(LaunchConfiguration('initial_priors').perform(context))
    if (not isinstance(robots,list) or not 2<=len(robots)<=4 or
            robots!=[f'robot{i+1}' for i in range(len(robots))] or set(priors)!=set(robots)):
        raise ValueError('Expected the configured ordered mapper fleet and one initial prior per robot')
    for pose in priors.values():
        if not isinstance(pose,list) or len(pose)!=3 or not all(
                type(v) in (int,float) and math.isfinite(v) for v in pose):
            raise ValueError('Expected finite initial_priors [x, y, yaw]')
    (directory/'joint-mapping-config.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
    slam=yaml.safe_load((share/'config/slam_toolbox.yaml').read_text())['slam_toolbox']['ros__parameters']
    slam.update(config.get('slam',{}))
    slam.update(use_sim_time=simulated,map_frame='map',odom_frame='robot1/odom',base_frame='robot1/base_footprint',
                scan_topic='/joint_mapping/unused_scan',transform_publish_period=0.,enable_interactive_mode=False)
    slam['mapping_robot_count']=len(robots)
    for robot in robots:
        slam.update({robot+'_base_frame':robot+'/base_footprint',robot+'_sensor_frame':robot+'/lidar_link',
                     robot+'_odom_frame':robot+'/odom',robot+'_scan_topic':'/'+robot+'/scan_slam'})
    initializer=dict(config['initialization'],use_sim_time=simulated,
        scan1_topic=f'/{robots[0]}/scan',odom1_frame=f'{robots[0]}/odom',base1_frame=f'{robots[0]}/base_footprint')
    obstacles=json.loads(LaunchConfiguration('obstacle_robots',default='[]').perform(context)) or list(robots)
    runtime=dict(config['runtime'],use_sim_time=simulated,directory=str(directory),bounds=bounds,
                 robots=list(robots),obstacle_robots=obstacles)
    for name,params in [('runtime',runtime)]:
        (directory/('joint-'+name+'.yaml')).write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
    diagnostics=[]
    if os.environ.get('EDGEAI_RUNTIME_PROFILE','debug') != 'performance':
        diagnostics=[
        ExecuteProcess(cmd=['python3','-u',str(share/'scripts/mapping_diagnostics.py'),
            '--ros-args','-p','use_sim_time:='+str(simulated).lower(),'-p','directory:='+str(directory),
            *sum((['-p',k+':='+str(v)] for k,v in config.get('diagnostics',{}).items()),[])],output='screen')]
    initializers=[]
    for index,robot in enumerate(robots[1:]):
        folder=directory if index==0 else directory/robot
        folder.mkdir(exist_ok=True)
        pose=priors[robot]
        params=dict(initializer,initial_relative_pose=pose,output_directory=str(folder),
                    scan2_topic=f'/{robot}/scan',odom2_frame=f'{robot}/odom',base2_frame=f'{robot}/base_footprint')
        path=folder/'joint-initializer.yaml'
        path.write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
        topic='/joint_mapping/alignment'+('/'+robot if index else '')
        initializers.append(ExecuteProcess(cmd=['python3','-u',str(share/'scripts/joint_mapping_initializer.py'),
            '--ros-args','--params-file',str(path),'-r',f'__node:=joint_mapping_initializer_{robot}',
            '-r',f'/joint_mapping/alignment:={topic}'],output='screen'))
    return diagnostics+initializers+[
        Node(package='edgeai_mapping',executable='joint_slam_toolbox',name='slam_toolbox',parameters=[slam],output='screen'),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='joint_slam_manager',
             parameters=[dict(use_sim_time=simulated,autostart=True,node_names=['slam_toolbox'],bond_timeout=0.)]),
        *[ExecuteProcess(cmd=['python3','-u',str(share/('scripts/joint_mapping_'+name+'.py')),
            '--ros-args','--params-file',str(directory/('joint-'+name+'.yaml'))],output='screen')
          for name in ('runtime',)]]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('use_sim_time',default_value='true'),DeclareLaunchArgument('directory'),
        DeclareLaunchArgument('robots'),
        DeclareLaunchArgument('initial_priors'),
        DeclareLaunchArgument('obstacle_robots', default_value='[]'),
        DeclareLaunchArgument('body_bounds',default_value='[-0.3125,0.1125,-0.165,0.165]'),
        OpaqueFunction(function=setup)])
