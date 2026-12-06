#!/usr/bin/env python
"""Generate a straight row-crop field (Gazebo world + ground-truth crop CSV).

Mimics the simulated fields of the paper (Sec. V-B): crop-row distance
~ N(delta, sigma_delta), crops with 5-15 cm gaps along the row.  Crops use the
`small_plant` (default, ~9 cm) or `big_plant` (~28 cm) mesh of PRBonn/agribot (green emissive material), all merged into
one static model (one link, many visuals) to keep the scene light.

Usage: make_field.py --rows 4 --length 8 --delta 0.5 --out /tmp/field
       -> /tmp/field.world, /tmp/field_crops.csv, /tmp/field_rows.csv
"""
from __future__ import print_function
import argparse
import random

p = argparse.ArgumentParser()
p.add_argument('--rows', type=int, default=4)
p.add_argument('--length', type=float, default=8.0)
p.add_argument('--delta', type=float, default=0.5, help='mean crop-row distance [m]')
p.add_argument('--delta_std', type=float, default=0.05)
p.add_argument('--gap_min', type=float, default=0.05)
p.add_argument('--gap_max', type=float, default=0.15)
p.add_argument('--plant', default='small_plant', choices=['small_plant', 'big_plant'])
p.add_argument('--plant_size', type=float, default=0.09, help='added to the gap to get the crop pitch')
p.add_argument('--side', type=float, default=-1.0, help='+1: next rows towards +y, -1: towards -y')
p.add_argument('--seed', type=int, default=1)
p.add_argument('--out', default='/tmp/field')
a = p.parse_args()

rnd = random.Random(a.seed)
row_y = [0.0]
for i in range(1, a.rows):
    d = max(0.35, rnd.gauss(a.delta, a.delta_std))
    row_y.append(row_y[-1] + a.side * d)

crops = []
for r, y0 in enumerate(row_y):
    x = 0.0
    while x <= a.length:
        crops.append((r, x, y0 + rnd.gauss(0.0, 0.01)))
        x += a.plant_size + rnd.uniform(a.gap_min, a.gap_max)

visuals = []
for i, (r, x, y) in enumerate(crops):
    yaw = rnd.uniform(-3.14, 3.14)
    visuals.append("""        <visual name='c%d'>
          <pose>%.4f %.4f 0.0 0 0 %.3f</pose>
          <geometry><mesh><uri>model://%s/mesh/%s.stl</uri><scale>1 1 1</scale></mesh></geometry>
          <material>
            <script><uri>file://media/materials/scripts/gazebo.material</uri><name>Gazebo/Grey</name></script>
            <ambient>0.3 0.3 0.3 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse>
            <specular>0.01 1 0.01 1</specular><emissive>0 1 0 1</emissive>
          </material>
        </visual>""" % (i, x, y, yaw, a.plant, a.plant))

world = """<?xml version='1.0'?>
<sdf version='1.6'>
  <world name='default'>
    <include><uri>model://sun</uri></include>
    <model name='ground_plane'>
      <static>true</static>
      <link name='link'>
        <collision name='collision'>
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <surface><friction><ode><mu>100</mu><mu2>50</mu2></ode></friction></surface>
        </collision>
        <visual name='visual'>
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material>
            <ambient>0.35 0.25 0.18 1</ambient><diffuse>0.45 0.32 0.22 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>
    <model name='crop_field'>
      <static>true</static>
      <link name='crops'>
%s
      </link>
    </model>
    <physics type='ode'>
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
  </world>
</sdf>
""" % "\n".join(visuals)

with open(a.out + '.world', 'w') as f:
    f.write(world)
with open(a.out + '_crops.csv', 'w') as f:
    f.write('row,x,y\n')
    for r, x, y in crops:
        f.write('%d,%.4f,%.4f\n' % (r, x, y))
with open(a.out + '_rows.csv', 'w') as f:
    f.write('row,y,x_start,x_end\n')
    for r, y0 in enumerate(row_y):
        xs = [c[1] for c in crops if c[0] == r]
        f.write('%d,%.4f,%.4f,%.4f\n' % (r, y0, min(xs), max(xs)))
print('[field] %d rows at y=%s, length %.1f m, %d crops -> %s.world'
      % (a.rows, ['%.3f' % y for y in row_y], a.length, len(crops), a.out))
