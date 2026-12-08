#!/usr/bin/env python3
"""Generate worlds/arc_world.sdf dari asv_sim/field.py.  Jalankan: python3 tools/make_world.py"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from asv_sim.field import (get_lane, catmull_rom, ARENA_W, ARENA_H, BALL_R, MARK_R, ROAD_W, BOX_H)

MAT = {
    'red':   '<ambient>0.8 0.05 0.05 1</ambient><diffuse>0.9 0.05 0.05 1</diffuse><specular>0.1 0.1 0.1 1</specular><emissive>0.3 0.0 0.0 1</emissive>',
    'green': '<ambient>0.05 0.65 0.1 1</ambient><diffuse>0.05 0.8 0.1 1</diffuse><specular>0.1 0.1 0.1 1</specular><emissive>0.0 0.25 0.03 1</emissive>',
    'blue':  '<ambient>0.0 0.15 0.8 1</ambient><diffuse>0.0 0.2 0.95 1</diffuse><specular>0.1 0.1 0.1 1</specular><emissive>0.0 0.05 0.3 1</emissive>',
}
out = []
w = out.append

w('''<?xml version="1.0" ?>
<!-- DIGENERATE oleh tools/make_world.py dari asv_sim/field.py - edit field.py lalu generate ulang -->
<sdf version="1.8">
  <world name="arc_road_world">
    <physics name="2ms" type="dart">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>1.1187</latitude_deg>
      <longitude_deg>104.0485</longitude_deg>
      <elevation>0</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>

    <scene>
      <ambient>0.65 0.65 0.7 1.0</ambient>
      <background>0.72 0.82 0.93 1.0</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>30 15 25 0 0.8 0.5</pose>
      <diffuse>0.95 0.95 0.9 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.5 0.2 -1.0</direction>
    </light>
''')

def box_model(name, x, y, z, sx, sy, sz, mat, collision=True, yaw=0.0):
    col = ('<collision name="c"><geometry><box><size>%g %g %g</size></box></geometry></collision>' % (sx, sy, sz)) if collision else ''
    return ('    <model name="%s"><static>true</static><pose>%.3f %.3f %.3f 0 0 %.4f</pose><link name="l">'
            '<visual name="v"><geometry><box><size>%g %g %g</size></box></geometry><material>%s</material></visual>%s'
            '</link></model>\n' % (name, x, y, z, yaw, sx, sy, sz, mat, col))

# lantai "air" 68 x 38 (warna teal agar tidak bentrok dengan HSV box biru)
w('''    <model name="arena_ground"><static>true</static>
      <link name="l"><pose>30 15 -0.01 0 0 0</pose>
        <visual name="v"><geometry><box><size>68 38 0.02</size></box></geometry>
          <material><ambient>0.12 0.42 0.42 1</ambient><diffuse>0.12 0.42 0.42 1</diffuse><specular>0.1 0.1 0.1 1</specular></material></visual>
        <collision name="c"><geometry><box><size>68 38 0.02</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      </link></model>
''')
G = '<ambient>0.6 0.6 0.62 1</ambient><diffuse>0.7 0.7 0.72 1</diffuse>'
t = 0.3
w(box_model('wall_south', 30, -t / 2, 0.25, ARENA_W + 2 * t, t, 0.5, G))
w(box_model('wall_north', 30, ARENA_H + t / 2, 0.25, ARENA_W + 2 * t, t, 0.5, G))
w(box_model('wall_west', -t / 2, 15, 0.25, t, ARENA_H, 0.5, G))
w(box_model('wall_east', ARENA_W + t / 2, 15, 0.25, t, ARENA_H, 0.5, G))
w(box_model('center_divider', 30, 15, 0.006, 0.12, ARENA_H, 0.01,
            '<ambient>0.9 0.75 0.1 1</ambient><diffuse>0.95 0.8 0.1 1</diffuse>', collision=False))

def road(name, lane):
    pts = catmull_rom(lane['ctrl'], 0.25)
    s = '    <model name="%s"><static>true</static><link name="l">\n' % name
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        cx, cy = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        L = math.dist(a, b) + 0.12
        s += ('      <visual name="r%d"><pose>%.3f %.3f 0.006 0 0 %.4f</pose><geometry><box><size>%.3f %g 0.01</size></box></geometry>'
              '<material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.13 0.13 0.13 1</diffuse><specular>0.02 0.02 0.02 1</specular></material></visual>\n'
              % (i, cx, cy, yaw, L, ROAD_W))
        if (i // 2) % 2 == 0:
            s += ('      <visual name="d%d"><pose>%.3f %.3f 0.0125 0 0 %.4f</pose><geometry><box><size>%.3f 0.07 0.004</size></box></geometry>'
                  '<material><ambient>0.9 0.75 0.1 1</ambient><diffuse>0.95 0.8 0.1 1</diffuse></material></visual>\n'
                  % (i, cx, cy, yaw, L - 0.04))
    return s + '    </link></model>\n'

for ln in ('a', 'b'):
    lane = get_lane(ln)
    w('\n    <!-- ============ LANE %s ============ -->\n' % ln.upper())
    w(road('road_' + ln, lane))
    d = lane['dock']
    w(box_model('start_dock_' + ln, d['x'], d['y'], 0.012, d['sx'], d['sy'], 0.02,
                '<ambient>0.85 0.85 0.9 1</ambient><diffuse>0.9 0.9 0.95 1</diffuse>', collision=False))
    for k, (color, x, y) in enumerate(lane['balls']):
        w('    <model name="ball_%s_%s_%02d"><static>true</static><pose>%.3f %.3f %g 0 0 0</pose><link name="l">'
          '<visual name="v"><geometry><sphere><radius>%g</radius></sphere></geometry><material>%s</material></visual>'
          '<collision name="c"><geometry><sphere><radius>%g</radius></sphere></geometry></collision></link></model>\n'
          % (color, ln, k, x, y, BALL_R, BALL_R, MAT[color], BALL_R))
    for k, (x, y) in enumerate(lane['marks']):
        w('    <model name="mark_blue_%s_%d"><static>true</static><pose>%.3f %.3f %g 0 0 0</pose><link name="l">'
          '<visual name="v"><geometry><sphere><radius>%g</radius></sphere></geometry><material>%s</material></visual>'
          '<collision name="c"><geometry><sphere><radius>%g</radius></sphere></geometry></collision></link></model>\n'
          % (ln, k, x, y, MARK_R, MARK_R, MAT['blue'], MARK_R))
    for b in lane['boxes']:
        w(box_model('box_%s_%s' % (b['color'], ln), b['x'], b['y'], BOX_H / 2, b['sx'], b['sy'], BOX_H, MAT[b['color']]))

w('  </world>\n</sdf>\n')
dst = os.path.join(HERE, '..', 'worlds', 'arc_world.sdf')
open(dst, 'w').write(''.join(out))
print('ditulis', os.path.abspath(dst), '%.0f KB' % (os.path.getsize(dst) / 1024))
