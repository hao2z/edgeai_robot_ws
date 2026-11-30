"""Reuse installed Gazebo GUI plugins with an arena overview camera."""
import sys
from pathlib import Path
import xml.etree.ElementTree as ET


def add_room_layout(world, layout_path, level):
    """Reuse competition physics, boundary and lighting with cumulative room geometry."""
    import yaml

    levels = yaml.safe_load(layout_path.read_text(encoding='utf-8'))
    if level not in levels:
        raise ValueError(f'Unknown room layout: {level}')
    boundary = {'ground_plane', 'north_wall', 'south_wall', 'east_wall', 'west_wall'}
    for model in world.findall('model'):
        if model.get('name') not in boundary:
            world.remove(model)
    for name, boxes in levels.items():
        for box, (x, y, width, depth) in boxes.items():
            model = ET.SubElement(world, 'model', name=box)
            ET.SubElement(model, 'static').text = 'true'
            ET.SubElement(model, 'pose').text = f'{x} {y} 0.25 0 0 0'
            link = ET.SubElement(model, 'link', name='body')
            for kind in ('collision', 'visual'):
                element = ET.SubElement(link, kind, name=kind)
                shape = ET.SubElement(ET.SubElement(element, 'geometry'), 'box')
                ET.SubElement(shape, 'size').text = f'{width} {depth} 0.5'
        if name == level:
            break

source, output, gui_config = map(Path, sys.argv[1:4])
camera_pose = sys.argv[4] if len(sys.argv) > 4 else '3.8 -4.35 6 0 0.80 2.288'
tree = ET.parse(source)
world = tree.getroot().find('world')
if len(sys.argv) == 7:
    add_room_layout(world, Path(sys.argv[5]), sys.argv[6])
old_gui = world.find('gui')
if old_gui is not None:
    world.remove(old_gui)
gui = ET.SubElement(world, 'gui', fullscreen='false')
# The official GUI config contains several top-level elements.
text = gui_config.read_text().replace('<?xml version="1.0"?>', '')
defaults = ET.fromstring('<root>' + text + '</root>')
for plugin in defaults.findall('plugin'):
    if plugin.get('filename') in ('ComponentInspector', 'EntityTree'):
        continue
    if plugin.get('filename') == 'MinimalScene':
        plugin.find('camera_pose').text = camera_pose
    gui.append(plugin)
ET.indent(tree, space='  ')
tree.write(output, encoding='utf-8', xml_declaration=True)
