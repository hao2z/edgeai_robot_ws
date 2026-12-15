"""One Gazebo world, isolated robot transport and ROS graphs, shared /clock."""
from pathlib import Path
import xml.etree.ElementTree as ET
import xacro
import math
import json
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from edgeai_autonomy.midterm_scene import SPAWNS, SINGLE_SPAWN


def build(context):
    world=LaunchConfiguration('world').perform(context)
    count=int(LaunchConfiguration('robots').perform(context))
    supplied=LaunchConfiguration('spawn_poses',default='').perform(context)
    spawn_poses=json.loads(supplied) if supplied else None
    if spawn_poses is not None and (len(spawn_poses)!=count or any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in spawn_poses)):
        raise ValueError('spawn_poses must provide finite x/y/yaw for each robot')
    if count > 2 and spawn_poses is None:
        raise ValueError('Fleet simulation requires explicit start poses')
    gui=LaunchConfiguration('gui').perform(context)=='true'
    single_mapper=LaunchConfiguration('single_mapper').perform(context)=='true'
    description=Path(get_package_share_directory('edgeai_robot_description'))
    config=yaml.safe_load((Path(get_package_share_directory('edgeai_autonomy'))/'config/midterm.yaml').read_text())
    gz=Path(get_package_share_directory('ros_gz_sim'))
    server = '' if gui else '-s --headless-rendering '
    actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz/'launch/gz_sim.launch.py')),
                                     launch_arguments={'gz_args': f'-r {"-v 3 " if count>2 else ""}{server}{world}'}.items()),
             Node(package='edgeai_autonomy',executable='simulation_clock')]
    for index in range(count):
        name=f'robot{index+1}';ns=name if count>1 and not (single_mapper and index==0) else ''
        camera = count <= 2 or (single_mapper and index == 0)
        robot=ET.fromstring(xacro.process_file(str(description/'urdf/edgeai_robot_real.urdf.xacro')).toxml())
        # Modify the physical sensor joint so Gazebo and the published TF agree.
        pitch=math.radians(config['simulation_camera_upward_pitch_deg'])
        robot.find("joint[@name='camera_joint']/origin").set('rpy',f'0 {-pitch} 0')
        robot.find(".//sensor[@name='rgbd_camera']/update_rate").text=str(config['simulation_camera_rate_hz'])
        if not camera:
            # Stage 2 consumes the frozen markers. Avoid four unused RGB-D render streams.
            for parent in robot.iter():
                for sensor in parent.findall("sensor[@name='rgbd_camera']"):
                    parent.remove(sensor)
        for tag in ('topic','odom_topic','tf_topic'):
            for element in robot.iter(tag):element.text=f'/{name}/{element.text.lstrip("/")}'
        robot.attrib['name']=name
        tf=[('/tf',f'/{ns}/tf' if ns else '/tf'),('/tf_static',f'/{ns}/tf_static' if ns else '/tf_static')]
        actions.append(Node(package='robot_state_publisher',executable='robot_state_publisher',namespace=ns,
                            parameters=[{'robot_description':ET.tostring(robot,encoding='unicode'),'use_sim_time':True}],remappings=tf))
        x,y,heading=spawn_poses[index] if spawn_poses is not None else (SINGLE_SPAWN if count==1 else SPAWNS[index])
        actions.append(Node(package='ros_gz_sim',executable='create',arguments=['-name',name,'-topic',f'/{ns}/robot_description' if ns else '/robot_description',
                            '-x',str(x),'-y',str(y),'-Y',str(heading),'-z','0.01']))
        topics=[('cmd_vel','geometry_msgs/msg/Twist','Twist',']','cmd_vel'),
                ('odom','nav_msgs/msg/Odometry','Odometry','[','odom_raw'),
                ('joint_states','sensor_msgs/msg/JointState','Model','[','joint_states'),
                ('scan','sensor_msgs/msg/LaserScan','LaserScan','[','scan'),
                ('camera/image','sensor_msgs/msg/Image','Image','[','camera/image'),
                ('camera/depth_image','sensor_msgs/msg/Image','Image','[','camera/depth_image'),
                ('camera/camera_info','sensor_msgs/msg/CameraInfo','CameraInfo','[','camera/camera_info')]
        if not camera:
            topics=[t for t in topics if not t[0].startswith('camera/')]
        actions.append(Node(package='ros_gz_bridge',executable='parameter_bridge',namespace=ns,name='sensor_bridge',
                            arguments=[f'/{name}/{t}@{ros}{direction}gz.msgs.{gztype}' for t,ros,gztype,direction,dest in topics],
                            remappings=[(f'/{name}/{t}',f'/{ns}/{dest}' if ns else f'/{dest}') for t,ros,gztype,direction,dest in topics]))
        actions.append(Node(package='edgeai_autonomy',executable='drive_odometry',namespace=ns,remappings=tf))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('world'),DeclareLaunchArgument('robots',default_value='1'),
                              DeclareLaunchArgument('gui',default_value='false'),DeclareLaunchArgument('spawn_poses',default_value=''),
                              DeclareLaunchArgument('single_mapper',default_value='false'),OpaqueFunction(function=build)])
