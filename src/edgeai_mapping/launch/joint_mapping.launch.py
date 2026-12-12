"""Start per-robot upstream SLAM profiles; public fusion lives in the R1 domain."""
import json
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from edgeai_runtime.deployment import distributed, profile_process
from edgeai_runtime.mission_fleet import slam_robots


def setup(context):
    directory=Path(LaunchConfiguration('directory').perform(context))
    config=json.loads((directory/'mission-runtime.json').read_text())
    if not distributed(config):
        raise RuntimeError('Independent SLAM requires distributed deployment with the R1 mapping hub; '
                           'set EDGEAI_DEPLOYMENT_MODE=distributed (also for one robot).')
    return [profile_process(config,directory,r,'mapping')
            for r in slam_robots(config)]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('directory'),OpaqueFunction(function=setup)])
