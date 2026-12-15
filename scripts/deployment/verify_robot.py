#!/usr/bin/env python3
"""Load deployed interfaces/plugins without starting hardware or motion nodes."""
import ctypes
import json
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from rosidl_generator_py import import_type_support


def main():
    import edgeai_nav
    import edgeai_tasks
    import edgeai_mapping
    import cv2
    import cv_bridge
    import scipy
    import edgeai_runtime.log_relay
    import edgeai_runtime.robot_runtime
    import edgeai_runtime.process_owner
    from edgeai_drive.velocity import WheelVelocity
    from edgeai_interfaces.action import ExecuteTask, ManageStage
    from edgeai_mapping_msgs.msg import LocalizedLaserScan

    for package in ('edgeai_interfaces', 'edgeai_mapping_msgs', 'robp_interfaces'):
        import_type_support(package)
    prefix = Path(get_package_prefix('edgeai_navigation'))
    plugins = ['occupied_escape', 'matched_rpp', 'fractional_window_layer',
               'peer_footprint_layer', 'xy_lattice_planner', 'edgeai_navigation_bt_nodes']
    libraries = [ctypes.CDLL(str(prefix / 'lib' / ('lib' + plugin + '.so')),
                             mode=ctypes.RTLD_GLOBAL) for plugin in plugins]
    print('ROBOT_BUILD_IMPORTS_OK ' + json.dumps({'plugins': plugins, 'opencv': cv2.__version__,
                                               'aruco': hasattr(cv2, 'aruco')}), flush=True)
    if not hasattr(cv2, 'aruco'):
        raise RuntimeError('OpenCV ArUco module is missing')
    problems = launch_resources()
    if problems:
        print('ROBOT_VERIFY_FAILED ' + json.dumps(problems), flush=True)
        raise RuntimeError('Robot profile launch resources are incomplete: ' + json.dumps(problems))
    print('ROBOT_VERIFY_OK ' + json.dumps({'packages': len(PROFILE_PACKAGES)}), flush=True)


# Packages the robot profiles launch (robot_profile.launch.py and its includes).
# This runs through ros-command.sh, the agent's own environment, so a package
# outside its search path (e.g. the separately built frontier) is detected here.
PROFILE_PACKAGES = ('edgeai_mapping', 'edgeai_navigation', 'edgeai_perception', 'edgeai_runtime',
                    'edgeai_hardware', 'frontier_exploration_ros2', 'nav2_lifecycle_manager',
                    'nav2_map_server', 'nav2_costmap_2d', 'nav2_amcl', 'nav2_smac_planner',
                    'rclcpp_components', 'topic_tools')
PROFILE_EXECUTABLES = (('frontier_exploration_ros2', 'frontier_explorer'),
                       ('edgeai_mapping', 'peer_scan_filter.py'))


def launch_resources():
    """Return missing packages and launchable-but-not-executable files."""
    import os
    from ament_index_python.packages import PackageNotFoundError
    problems = {}
    for package in PROFILE_PACKAGES:
        try:
            get_package_prefix(package)
        except PackageNotFoundError:
            problems.setdefault('missing_packages', []).append(package)
    for package, executable in PROFILE_EXECUTABLES:
        try:
            path = Path(get_package_prefix(package)) / 'lib' / package / executable
        except PackageNotFoundError:
            continue
        if not (path.is_file() and os.access(path, os.X_OK)):
            problems.setdefault('missing_executables', []).append(package + '/' + executable)
    # ROS launch only starts files with the exec bit; a script with a shebang
    # was meant to be launched (helper modules without one are imported).
    install = Path(os.environ.get('EDGEAI_BUILD_ROOT', '')) / 'install'
    for path in sorted(install.glob('*/lib/*/*')):
        try:
            if path.is_file() and not os.access(path, os.X_OK) and path.open('rb').read(2) == b'#!':
                problems.setdefault('not_executable', []).append(str(path.relative_to(install)))
        except OSError as error:
            problems.setdefault('unreadable', []).append(f'{path}: {error}')
    return problems


if __name__ == '__main__':
    main()
