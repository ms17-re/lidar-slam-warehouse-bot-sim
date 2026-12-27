"""Generate small local SDF assets, instrument the installed open robot model."""
import json
import math
import random
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


def box(name, x, y, width, depth, height):
    return f'''<model name="{name}"><static>true</static>
      <pose>{x} {y} {height/2} 0 0 0</pose><link name="body">
      <collision name="collision"><geometry><box><size>{width} {depth} {height}</size></box></geometry></collision>
      <visual name="visual"><geometry><box><size>{width} {depth} {height}</size></box></geometry>
      <material><diffuse>0.25 0.45 0.65 1</diffuse></material></visual></link></model>'''


def make_world(layout_path, output, obstacles=0, seed=11):
    layout = json.loads(Path(layout_path).read_text())
    if not 0 <= obstacles <= len(layout['obstacle_slots']):
        raise ValueError('Obstacle count outside the reserved slot range')
    rng = random.Random(seed)
    # One seeded permutation: density 3 is a subset of density 6 for each seed.
    slots = list(layout['obstacle_slots'])
    rng.shuffle(slots)
    objects = [box(f'fixed_{i}', *b) for i, b in enumerate(layout['boxes'])]
    chosen = []
    for i, (x, y) in enumerate(slots[:obstacles]):
        x, y = x + rng.uniform(-0.08, 0.08), y + rng.uniform(-0.08, 0.08)
        chosen.append([x, y])
        objects.append(box(f'added_{i}', x, y, 0.45, 0.45, 0.6))
    plugins = ''.join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}"/>'
                      for f, n in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                                   ('scene-broadcaster', 'SceneBroadcaster'), ('contact', 'Contact'),
                                   ('imu', 'Imu')])
    Path(output).write_text(f'''<sdf version="1.9"><world name="warehouse">{plugins}
      <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
      <physics name="laptop" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>
      <scene><shadows>false</shadows></scene>
      <light name="sun" type="directional"><pose>0 0 8 0 0 0</pose><diffuse>0.8 0.8 0.8 1</diffuse><direction>-0.3 0.2 -1</direction></light>
      <model name="ground_plane"><static>true</static><link name="ground">
      <collision name="floor"><geometry><plane><normal>0 0 1</normal><size>12 10</size></plane></geometry></collision>
      <visual name="floor"><geometry><plane><normal>0 0 1</normal><size>12 10</size></plane></geometry></visual>
      </link></model>{''.join(objects)}</world></sdf>''')
    return chosen


def instrument_robot(source, output, stddev, wheel_friction=None):
    if not math.isfinite(stddev) or stddev < 0:
        raise ValueError('LiDAR noise must be finite and nonnegative')
    if wheel_friction is not None and (not math.isfinite(wheel_friction) or not 0 < wheel_friction <= 1):
        raise ValueError('Wheel friction must be finite and in (0, 1]')
    expanded = subprocess.check_output(['xacro', str(source), 'namespace:='], text=True)
    root = ET.fromstring(expanded)
    model = root.find('model')
    if wheel_friction is not None:
        # DART reads SDF's ODE mu/mu2 fields. Change driven-wheel traction only;
        # preserve geometry, wheel odometry and upstream slip compliance.
        for name in ('wheel_left_link', 'wheel_right_link'):
            wheel = model.find(f"link[@name='{name}']")
            collisions = [] if wheel is None else wheel.findall('collision')
            if len(collisions) != 1:
                raise RuntimeError('Unsupported upstream wheel collision structure')
            for key in ('mu', 'mu2'):
                coefficient = collisions[0].find('surface/friction/ode/' + key)
                if coefficient is None:
                    raise RuntimeError('Upstream wheel friction field missing')
                coefficient.text = str(wheel_friction)
    lidar = model.find(".//sensor[@type='gpu_lidar']")
    if lidar is None or lidar.find('.//noise/stddev') is None:
        raise RuntimeError('Unsupported installed robot SDF: LiDAR structure changed')
    lidar.find('.//noise/stddev').text = str(stddev)
    # Keep geometry/physics from upstream; remove unused camera sensor to reduce GPU cost.
    for link in model.findall('link'):
        for sensor in list(link.findall('sensor')):
            if sensor.get('type') == 'depth':
                link.remove(sensor)
        # Aggregate every collision in each link, including wheels and sensor housing.
        collisions = link.findall('collision')
        if collisions:
            sensor = ET.SubElement(link, 'sensor', name='benchmark_contacts', type='contact')
            ET.SubElement(sensor, 'always_on').text = 'true'
            ET.SubElement(sensor, 'update_rate').text = '30'
            contact = ET.SubElement(sensor, 'contact')
            # Harmonic Contact system reads topic inside <contact>, not <sensor>.
            ET.SubElement(contact, 'topic').text = '/benchmark/contacts'
            for collision in collisions:
                ET.SubElement(contact, 'collision').text = collision.get('name')
    plugin = ET.SubElement(model, 'plugin', filename='gz-sim-pose-publisher-system',
                           name='gz::sim::systems::PosePublisher')
    for k, v in {'publish_model_pose': 'true', 'publish_link_pose': 'false',
                 'publish_sensor_pose': 'false', 'publish_collision_pose': 'false',
                 'publish_visual_pose': 'false', 'use_pose_vector_msg': 'true',
                 'update_frequency': '30'}.items():
        ET.SubElement(plugin, k).text = v
    # Default plugin topic /model/turtlebot3_waffle/pose is bridged only to evaluation.
    ET.ElementTree(root).write(output, encoding='unicode')
