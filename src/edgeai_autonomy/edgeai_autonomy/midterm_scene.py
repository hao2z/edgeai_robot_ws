"""Midterm arena specification and reproducible assets; never a Part 1 input."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory

TARGETS = {1: {'name': 'S1', 'type': 'normal', 'center': [1.,4.1], 'radius': .5},
           2: {'name': 'C1', 'type': 'cooperative', 'center': [4.1,1.], 'radius': .7}}
# Face into the arena so departure does not sweep the adjacent parked robot.
# Stagger inside the start zone, leaving turning clearance from the walls.
SINGLE_SPAWN = (0.7,0.5,math.pi/2)
SPAWNS = [(0.55,0.7,math.pi/2), (1.1,0.35,math.pi/2)]
BOXES = [('south',2.5,0.,5.,.1), ('north',2.5,5.,5.,.1),
         ('west',0.,2.5,.1,5.), ('east',5.,2.5,.1,5.),
         ('W1',1.1,3.1,2.2,.1), ('W1b',2.2,3.35,.1,.5),
         ('W2',3.4,1.4,.1,2.8), ('O2',2.2,2.,.6,1.), ('O3',4.4,3.6,.8,.6)]


def box_model(world, name, x,y,z, length,width,height, color='0.4 0.4 0.4 1'):
    model=ET.SubElement(world,'model',name=name)
    ET.SubElement(model,'static').text='true'
    ET.SubElement(model,'pose').text=f'{x} {y} {z} 0 0 0'
    link=ET.SubElement(model,'link',name='body')
    for kind in ('collision','visual'):
        element=ET.SubElement(link,kind,name=kind)
        box=ET.SubElement(ET.SubElement(element,'geometry'),'box')
        ET.SubElement(box,'size').text=f'{length} {width} {height}'
        if kind=='visual':
            material=ET.SubElement(element,'material')
            for channel in ('ambient','diffuse'):ET.SubElement(material,channel).text=color
    return model


def generate_world(output, speed=1.0):
    if not math.isfinite(speed) or not 1. <= speed <= 4.:
        raise ValueError('Simulation speed must be between 1 and 4')
    source=Path(get_package_share_directory('edgeai_robot_description'))/'worlds/empty.sdf'
    tree=ET.parse(source);world=tree.getroot().find('world')
    # Keep the 1 ms integration step and sensor rates in simulation seconds.
    world.find('physics/real_time_factor').text=str(float(speed))
    for model in list(world.findall('model')):
        if model.attrib['name']!='ground_plane':world.remove(model)
    for name,x,y,length,width in BOXES:box_model(world,name,x,y,.25,length,width,.5)
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for marker,target in TARGETS.items():
        x,y=target['center']
        # Stop the support at the board bottom: a post to z=0.35
        # would occlude the lower half of the printed marker.
        support_height=.35-.214/2
        box_model(world,f'stand_{marker}',x,y,support_height/2,.06,.06,support_height)
        # Board is vertical, black border width 0.16 m, white margin one cell.
        model=box_model(world,f'marker_{marker}',x,y,.35,.214,.004,.214,'1 1 1 1')
        # Cells lie in local X/Z, face -Y for S1 and +Y for C1.
        pixels=np.pad(cv2.aruco.generateImageMarker(dictionary,marker,6),1,constant_values=255)
        link=model.find('link')
        sign=-1 if marker==1 else 1
        for row in range(8):
            for col in range(8):
                v=ET.SubElement(link,'visual',name=f'pixel_{row}_{col}')
                px=(col-3.5)*(.16/6)*(-sign)
                ET.SubElement(v,'pose').text=f'{px} {sign*.003} {(3.5-row)*(.16/6)} 0 0 0'
                b=ET.SubElement(ET.SubElement(v,'geometry'),'box')
                ET.SubElement(b,'size').text=f'{.16/6} .001 {.16/6}'
                m=ET.SubElement(v,'material');c='1 1 1 1' if pixels[row,col]>127 else '0 0 0 1'
                for channel in ('ambient','diffuse','emissive'):ET.SubElement(m,channel).text=c
    output=Path(output);output.parent.mkdir(parents=True,exist_ok=True)
    tree.write(output,encoding='unicode',xml_declaration=True)
    return output
