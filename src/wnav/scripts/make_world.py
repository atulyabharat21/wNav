#!/usr/bin/env python3
"""config/warehouse.yaml -> worlds/warehouse.sdf"""
import argparse
import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def box(name, cx, cy, sx, sy, h, color):
    g = f'<geometry><box><size>{sx} {sy} {h}</size></box></geometry>'
    return (f'<model name="{name}"><static>true</static><pose>{cx} {cy} {h / 2} 0 0 0</pose>'
            f'<link name="l"><collision name="c">{g}</collision><visual name="v">{g}'
            f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>'
            '</visual></link></model>\n')


p = argparse.ArgumentParser()
p.add_argument('--no-boxes', action='store_true')
a = p.parse_args()
cfg = yaml.safe_load(open(os.path.join(ROOT, 'config/warehouse.yaml')))
w, h = cfg['size']
models = ''
for i, s in enumerate(cfg['shelves']):
    models += box(f'shelf{i}', *s, 1.0, '0.6 0.4 0.2 1')
for i, s in enumerate([] if a.no_boxes else cfg['surprise_boxes']):
    models += box(f'box{i}', *s, 0.5, '0.1 0.5 0.1 1')
for n, s in (('s', (w / 2, -0.05, w + 0.2, 0.1)), ('n', (w / 2, h + 0.05, w + 0.2, 0.1)),
             ('w', (-0.05, h / 2, 0.1, h)), ('e', (w + 0.05, h / 2, 0.1, h))):
    models += box(f'wall_{n}', *s, 0.6, '0.6 0.6 0.6 1')

plugins = ''.join(
    f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{c}">{x}</plugin>\n'
    for f, c, x in (('physics', 'Physics', ''), ('user-commands', 'UserCommands', ''),
                    ('scene-broadcaster', 'SceneBroadcaster', ''), ('imu', 'Imu', ''),
                    ('sensors', 'Sensors', '<render_engine>ogre2</render_engine>')))
sdf = f'''<?xml version="1.0"?>
<sdf version="1.9"><world name="warehouse">
{plugins}<light type="directional" name="sun"><pose>0 0 10 0 0 0</pose>
<diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.4 0.2 -0.9</direction></light>
<model name="ground"><static>true</static><link name="l">
<collision name="c"><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry></collision>
<visual name="v"><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
<material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual>
</link></model>
{models}</world></sdf>
'''
open(os.path.join(ROOT, 'worlds/warehouse.sdf'), 'w').write(sdf)
