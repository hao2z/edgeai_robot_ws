"""Import robot management dependencies from the installed ROS environment."""
import importlib
import sys


def main():
    try:
        for name in ('edgeai_runtime.log_relay', 'edgeai_runtime.robot_runtime',
                     'edgeai_runtime.process_owner', 'edgeai_interfaces.action'):
            importlib.import_module(name)
    except ImportError as error:
        print(f'Robot runtime is incomplete: {error}',file=sys.stderr)
        print('Run: bash scripts/setup/build-workspace.sh --packages-select edgeai_runtime',file=sys.stderr)
        return 1
    print('Robot management runtime imports OK')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
