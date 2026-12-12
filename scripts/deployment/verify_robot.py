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


if __name__ == '__main__':
    main()
