"""One display color per robot, keyed by robot number so physical subsets keep their colors."""
import re

# robot1 green, robot2 yellow, robot3 cyan, robot4 pink (RGB 0..255).
PALETTE = ((90, 255, 125), (255, 240, 80), (110, 235, 255), (255, 120, 210))


def robot_rgb(robot, fallback_index=0):
    match = re.fullmatch(r'robot(\d+)', robot.strip('/').split('/')[-1])
    index = int(match.group(1))-1 if match and int(match.group(1)) > 0 else fallback_index
    return PALETTE[index % len(PALETTE)]


def rviz_color(robot, fallback_index=0):
    return '; '.join(map(str, robot_rgb(robot, fallback_index)))


def unit_color(robot, scale=1.0):
    return tuple(min(1.0, channel/255.*scale) for channel in robot_rgb(robot))
