import random
random.seed(7)
import math
# TUM sutunlar tek bir cemberin icinde, aralari 40 cm (yuzeyden yuzeye), altigen dizilim
pil = []
CX, CY, R_C, PR, GAP = 8.0, 0.0, 3.2, 0.25, 0.70
step = 2 * PR + GAP
for j in range(-8, 9):
    y = CY + j * step * 0.866
    off = step / 2 if j % 2 else 0.0
    for i in range(-10, 11):
        x = CX + i * step + off
        if math.hypot(x - CX, y - CY) + PR <= R_C + 1e-6 and math.hypot(x - CX, y - CY) > 0.3:   # merkez bos (robot burada)
            pil.append((x, y, PR))
SX, SY = CX, CY                                    # robot cemberin MERKEZINDE
GX, GY = round(CX + R_C + 1.5, 2), 0.0             # hedef cemberin disinda
open('spawn.txt', 'w').write(f'{SX} {SY}')
open('goal.txt', 'w').write(f'{GX} {GY}')
mg = min(math.hypot(a[0]-b[0], a[1]-b[1]) - a[2] - b[2] for k, a in enumerate(pil) for b in pil[k+1:])
print('robota en yakin sutun yuzeyi', round(min(math.hypot(SX-q[0],SY-q[1])-q[2] for q in pil),2), 'm'); print(len(pil), 'sutun; min yuzey araligi', round(mg, 3), 'm; robot', (SX, SY), 'hedef', (GX, GY))
C = ['0.80 0.42 0.25', '0.30 0.55 0.70', '0.75 0.70 0.40', '0.45 0.65 0.45']
E = ['0 0 0', '0 0 0', '0 0 0', '0 0 0']
cyl = ''.join(f'''
    <model name="pillar_{i}"><static>true</static><pose>{x:.2f} {y:.2f} 1 0 0 0</pose>
      <link name="l"><collision name="c"><geometry><cylinder><radius>{r:.2f}</radius><length>2</length></cylinder></geometry></collision>
      <visual name="v"><geometry><cylinder><radius>{r:.2f}</radius><length>2</length></cylinder></geometry>
      <material><ambient>{C[i%4]} 1</ambient><diffuse>{C[i%4]} 1</diffuse><emissive>{E[i%4]} 1</emissive></material></visual></link></model>''' for i, (x, y, r) in enumerate(pil))
walls=''.join(f'''
    <model name="duvar_{i}"><static>true</static><pose>{x} {y} 0.5 0 0 0</pose><link name="l"><collision name="c"><geometry><box><size>{sx} {sy} 1</size></box></geometry></collision><visual name="v"><geometry><box><size>{sx} {sy} 1</size></box></geometry><material><ambient>0.45 0.48 0.55 1</ambient><diffuse>0.45 0.48 0.55 1</diffuse></material></visual></link></model>''' for i,(x,y,sx,sy) in enumerate([(12,-7.5,32,0.2),(12,7.5,32,0.2),(-2,0,0.2,15),(26.5,0,0.2,15)]))  # duvar
grid = ''.join(f'<visual name="gx{k}"><pose>{k*2-2} 0 0.005 0 0 0</pose><geometry><box><size>0.03 15 0.005</size></box></geometry><material><ambient>0.35 0.38 0.42 1</ambient><diffuse>0.35 0.38 0.42 1</diffuse></material></visual>' for k in range(15)) + ''.join(f'<visual name="gy{k}"><pose>12 {k*2-7} 0.005 0 0 0</pose><geometry><box><size>29 0.03 0.005</size></box></geometry><material><ambient>0.35 0.38 0.42 1</ambient><diffuse>0.35 0.38 0.42 1</diffuse></material></visual>' for k in range(8))
goal = f'<model name="hedef"><static>true</static><pose>{GX} {GY} 0 0 0 0</pose><link name="l"><visual name="halka"><pose>0 0 0.02 0 0 0</pose><geometry><cylinder><radius>0.7</radius><length>0.04</length></cylinder></geometry><material><ambient>0.1 1 0.4 1</ambient><diffuse>0.1 1 0.4 1</diffuse></material></visual></link></model>'
sdf = f'''<?xml version="1.0"?>
<sdf version="1.9"><world name="parkur">
  <scene><ambient>0.55 0.55 0.6 1</ambient><background>0.55 0.65 0.78 1</background><shadows>false</shadows></scene>
  <physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose><diffuse>0.9 0.88 0.82 1</diffuse><direction>-0.5 0.2 -1</direction></light>
  <model name="zemin"><static>true</static><link name="l">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>60 30</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>60 30</size></plane></geometry>
    <material><ambient>0.22 0.24 0.27 1</ambient><diffuse>0.22 0.24 0.27 1</diffuse></material></visual>{grid}</link></model>
  {goal}
  {cyl}
  {walls}
  <model name="robot0"><pose>{SX} {SY} 0.15 0 0 0</pose>
    <link name="chassis"><inertial><mass>5</mass><inertia><ixx>0.05</ixx><iyy>0.05</iyy><izz>0.08</izz></inertia></inertial>
      <collision name="c"><geometry><box><size>0.5 0.3 0.12</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>0.5 0.3 0.12</size></box></geometry><material><ambient>0.1 0.6 1 1</ambient><diffuse>0.1 0.6 1 1</diffuse></material></visual>
      <sensor name="camera" type="camera"><pose>0.25 0 0.12 0 0 0</pose><update_rate>10</update_rate><topic>camera</topic>
        <camera><horizontal_fov>1.57</horizontal_fov><image><width>960</width><height>540</height></image><clip><near>0.05</near><far>40</far></clip></camera><always_on>1</always_on></sensor>
      <sensor name="lidar" type="gpu_lidar"><pose>0.2 0 0.15 0 0 0</pose><update_rate>5</update_rate><topic>scan</topic>
        <lidar><scan><horizontal><samples>180</samples><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan><range><min>0.1</min><max>12</max></range></lidar><always_on>1</always_on></sensor>
    </link>
    <link name="lw"><pose>0 0.19 0 -1.5708 0 0</pose><inertial><mass>0.5</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial>
      <collision name="c"><geometry><cylinder><radius>0.15</radius><length>0.06</length></cylinder></geometry></collision>
      <visual name="v"><geometry><cylinder><radius>0.15</radius><length>0.06</length></cylinder></geometry></visual></link>
    <link name="rw"><pose>0 -0.19 0 -1.5708 0 0</pose><inertial><mass>0.5</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial>
      <collision name="c"><geometry><cylinder><radius>0.15</radius><length>0.06</length></cylinder></geometry></collision>
      <visual name="v"><geometry><cylinder><radius>0.15</radius><length>0.06</length></cylinder></geometry></visual></link>
    <link name="caster"><pose>-0.22 0 -0.08 0 0 0</pose><inertial><mass>0.2</mass><inertia><ixx>0.0005</ixx><iyy>0.0005</iyy><izz>0.0005</izz></inertia></inertial>
      <collision name="c"><geometry><sphere><radius>0.07</radius></sphere></geometry><surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
      <visual name="v"><geometry><sphere><radius>0.07</radius></sphere></geometry></visual></link>
    <joint name="lj" type="revolute"><parent>chassis</parent><child>lw</child><axis><xyz>0 0 1</xyz></axis></joint>
    <joint name="rj" type="revolute"><parent>chassis</parent><child>rw</child><axis><xyz>0 0 1</xyz></axis></joint>
    <joint name="cj" type="fixed"><parent>chassis</parent><child>caster</child></joint>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>lj</left_joint><right_joint>rj</right_joint><wheel_separation>0.38</wheel_separation><wheel_radius>0.15</wheel_radius>
      <topic>cmd_vel</topic><odom_topic>odom</odom_topic><frame_id>odom</frame_id><child_frame_id>robot0</child_frame_id></plugin>
  </model>
</world></sdf>'''
open('parkur.sdf', 'w').write(sdf)
print(len(pil), 'sutun')
