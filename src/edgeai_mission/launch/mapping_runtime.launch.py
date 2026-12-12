"""Mapping is the same per-robot profile for one or several configured mappers."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def setup(context):
    mission=Path(get_package_share_directory('edgeai_mission'))
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(mission/'launch/joint_mapping_mission.launch.py')),
        launch_arguments={'directory':LaunchConfiguration('directory').perform(context),'include_primary':'true'}.items())]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('directory'),OpaqueFunction(function=setup)])
