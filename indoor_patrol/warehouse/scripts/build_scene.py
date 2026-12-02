#!/usr/bin/env python3
"""Generate the warehouse from one readable layout; preserve upstream assets."""
import itertools
import json
import math
import shutil
from datetime import datetime
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont

from inspect_assets import ROOT, model_bounds

XACRO = 'http://www.ros.org/wiki/xacro'
ET.register_namespace('xacro', XACRO)
BACKUP = ROOT / 'backups' / datetime.now().strftime('%Y%m%d_%H%M%S')


def write_generated(path, content):
    if path.exists() and path.read_text() != content:
        backup = BACKUP / path.relative_to(ROOT)
        backup.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, backup)
    path.write_text(content, encoding='utf-8')


def add(parent, tag, value=None, **attrs):
    element = ET.SubElement(parent, tag, attrs)
    if value is not None:
        element.text = str(value)
    return element


def box(world, name, xyz, size, color, collision=True):
    model = add(world, 'model', name=name)
    add(model, 'static', 'true')
    add(model, 'pose', ' '.join(map(str, [*xyz, 0, 0, 0])))
    link = add(model, 'link', name='link')
    for kind in (['collision', 'visual'] if collision else ['visual']):
        item = add(link, kind, name=kind)
        add(add(add(item, 'geometry'), 'box'), 'size', ' '.join(map(str, size)))
        if kind == 'visual':
            material = add(item, 'material')
            for prop in ('ambient', 'diffuse'):
                add(material, prop, ' '.join(map(str, [*color, 1])))


def footprint(item):
    bounds = model_bounds('aws_robomaker_warehouse_' + item['asset'] + '_01')
    corners = np.array(list(itertools.product([bounds['min'][0], bounds['max'][0]],
                                             [bounds['min'][1], bounds['max'][1]])))
    c, s = math.cos(item['yaw']), math.sin(item['yaw'])
    xy = corners @ np.array([[c, s], [-s, c]]) + [item['x'], item['y']]
    return [*xy.min(axis=0), *xy.max(axis=0)]


def floor_sign(world, text, name, x, y, width, depth, background='#e9e7d7'):
    folder = ROOT / 'assets/warehouse_signage/materials/textures'
    folder.mkdir(parents=True, exist_ok=True)
    image = Image.new('RGB', (768, 256), background)
    draw = ImageDraw.Draw(image)
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 96)
    draw.text((384, 128), text, fill='#174a68', font=font, anchor='mm')
    image.save(folder / (name + '.png'))
    model = add(world, 'model', name='sign_' + name)
    add(model, 'static', 'true')
    add(model, 'pose', f'{x} {y} .008 0 0 0')
    visual = add(add(model, 'link', name='link'), 'visual', name='visual')
    plane = add(add(visual, 'geometry'), 'plane')
    add(plane, 'normal', '0 0 1')
    add(plane, 'size', f'{width} {depth}')
    material = add(visual, 'material')
    add(material, 'ambient', '1 1 1 1')
    add(material, 'diffuse', '1 1 1 1')
    metal = add(add(material, 'pbr'), 'metal')
    add(metal, 'albedo_map', f'model://warehouse_signage/materials/textures/{name}.png')
    add(metal, 'roughness', '0.9')
    add(metal, 'metalness', '0')


def main():
    layout = json.loads((ROOT / 'config/layout.json').read_text())
    for directory in ('worlds', 'maps', 'logs', 'screenshots'):
        (ROOT / directory).mkdir(exist_ok=True)
    sdf = ET.Element('sdf', version='1.6')
    add(sdf, '{' + XACRO + '}arg', name='headless', default='false')
    world = add(sdf, 'world', name='default')
    for plugin in ('Physics', 'UserCommands', 'Sensors', 'Imu'):
        filename = {'Physics': 'physics', 'UserCommands': 'user-commands', 'Sensors': 'sensors', 'Imu': 'imu'}[plugin]
        element = add(world, 'plugin', filename='gz-sim-' + filename + '-system', name='gz::sim::systems::' + plugin)
        if plugin == 'Sensors':
            add(element, 'render_engine', 'ogre2')
    gui = ET.SubElement(world, '{' + XACRO + '}unless', {'value': '$(arg headless)'})
    add(gui, 'plugin', filename='gz-sim-scene-broadcaster-system', name='gz::sim::systems::SceneBroadcaster')
    physics = add(world, 'physics', name='3ms', type='ode')
    add(physics, 'max_step_size', '0.003')
    add(physics, 'real_time_factor', '1')
    scene = add(world, 'scene')
    add(scene, 'ambient', '0.6 0.6 0.6 1')
    add(scene, 'shadows', 'false')
    light = add(world, 'light', name='sun', type='directional')
    add(light, 'pose', '0 0 12 0 0 0')
    add(light, 'diffuse', '0.9 0.9 0.9 1')
    add(light, 'direction', '-0.3 0.3 -0.9')
    width, depth = layout['floor']['width'], layout['floor']['depth']
    height, thickness = layout['floor']['wall_height'], layout['floor']['wall_thickness']
    box(world, 'floor', [0, 0, -0.05], [width, depth, 0.1], [.57, .60, .62])
    for y, name in ((-depth / 2, 'south'), (depth / 2, 'north')):
        box(world, name + '_wall', [0, y, height / 2], [width + thickness, thickness, height], [.76, .78, .8])
    for x, name in ((-width / 2, 'west'), (width / 2, 'east')):
        box(world, name + '_wall', [x, 0, height / 2], [thickness, depth, height], [.76, .78, .8])
    # Visual-only lane paint: these must never become LiDAR/physics obstacles.
    for y in (-4.4, 4.4):
        box(world, 'lane_' + str(y), [0, y, .002], [17.5, .06, .003], [.95, .75, .07], False)
    for x in (-5.0, -3.0, -1.0, 1.0, 3.0, 5.0):
        box(world, 'aisle_edge_' + str(x), [x, 0, .002], [.045, 7.9, .003], [.95, .75, .07], False)
    box(world, 'home_pad', [-7.5, -4.8, .003], [1.3, 1.25, .004], [.12, .5, .72], False)
    for x, letter in ((-4, 'A'), (0, 'B'), (4, 'C')):
        floor_sign(world, 'RACK ' + letter, 'rack_' + letter.lower(), x, -4.35, 1.6, .6)
    floor_sign(world, 'RECEIVING', 'receiving', -7.1, 4.8, 2.5, .75)
    floor_sign(world, 'SHIPPING', 'shipping', 7.0, 4.8, 2.5, .75)
    floor_sign(world, 'HOME', 'home', -7.5, -4.8, 1.2, .65)
    footprints = {}
    for item in layout['racks'] + layout['props']:
        include = add(world, 'include')
        add(include, 'uri', 'model://aws_robomaker_warehouse_' + item['asset'] + '_01')
        add(include, 'name', item['name'])
        add(include, 'pose', f"{item['x']} {item['y']} 0 0 0 {item['yaw']}")
        footprints[item['name']] = footprint(item)
        if item in layout['racks']:
            # The stock rack has open legs at the low TB3 laser height. A physical
            # low guard makes the rack storage footprint visible and non-traversable.
            x0, y0, x1, y1 = footprints[item['name']]
            h = layout['rack_guard_height']
            box(world, item['name'] + '_guard', [(x0+x1)/2, (y0+y1)/2, h/2],
                [x1-x0, y1-y0, h], [.25, .28, .30])
    # A fixed scene camera captures the actual Gazebo render for evidence.
    camera_model = add(world, 'model', name='warehouse_overview')
    add(camera_model, 'static', 'true')
    add(camera_model, 'pose', ' '.join(map(str, layout['overview_camera_pose'])))
    link = add(camera_model, 'link', name='camera_link')
    sensor = add(link, 'sensor', name='camera', type='camera')
    add(sensor, 'always_on', 'true')
    add(sensor, 'update_rate', '1')
    add(sensor, 'topic', '/warehouse/overview/image')
    camera = add(sensor, 'camera')
    add(camera, 'horizontal_fov', '1.24')
    image = add(camera, 'image')
    add(image, 'width', '1280')
    add(image, 'height', '800')
    add(image, 'format', 'R8G8B8')
    clip = add(camera, 'clip')
    add(clip, 'near', '0.1')
    add(clip, 'far', '60')
    ET.indent(sdf)
    write_generated(ROOT / 'worlds/warehouse.sdf.xacro', '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(sdf, encoding='unicode') + '\n')

    spawn = layout['spawn']
    def map_point(name, x, y, yaw, label=None):
        dx, dy = x - spawn['x'], y - spawn['y']
        c, s = math.cos(spawn['yaw']), math.sin(spawn['yaw'])
        point = {'name': name, 'x': round(c*dx+s*dy, 4), 'y': round(-s*dx+c*dy, 4),
                 'yaw': yaw - spawn['yaw']}
        if label:
            point['label'] = label
        return point

    route = {'frame': 'map', 'map_yaml': 'maps/warehouse.yaml',
             'mapping': [map_point(f'scan_{i:02}', *point) for i, point in enumerate(layout['mapping_world_route'])],
             'patrol': [map_point(p['name'], p['x'], p['y'], p['yaw'], p['label']) for p in layout['destinations']]}
    write_generated(ROOT / 'config/waypoints.json', json.dumps(route, ensure_ascii=False, indent=2) + '\n')
    base_params = yaml.safe_load((ROOT.parent / 'config/nav2_params.yaml').read_text())
    # Preserve proven algorithms and independent processes; only profile initial pose.
    base_params['amcl']['ros__parameters']['initial_pose'] = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}
    mapper_path = Path('/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_sync.yaml')
    mapper_original = ROOT / 'config/mapper_params.original.yaml'
    if not mapper_original.exists():
        shutil.copy2(mapper_path, mapper_original)
    mapper = yaml.safe_load(mapper_path.read_text())['slam_toolbox']
    # Jazzy defaults process scans >=0.5 s apart while future-dating TF by only
    # 0.2 s. Use the supported current-time TF stamping option and process the
    # available 5 Hz scans. This changes timing, not SLAM or planning algorithms.
    mapper['ros__parameters'].update(restamp_tf=True, transform_timeout=0.5,
                                    minimum_time_interval=0.1)
    base_params['slam_toolbox'] = mapper
    write_generated(ROOT / 'config/nav2_params.yaml', yaml.safe_dump(base_params, sort_keys=False))

    fig, ax = plt.subplots(figsize=(12, 8))
    ax.set_facecolor('#f1f3f5')
    ax.add_patch(Rectangle((-width/2, -depth/2), width, depth, fill=False, lw=3, color='#45515e'))
    for item in layout['racks'] + layout['props']:
        x0, y0, x1, y1 = footprints[item['name']]
        ax.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, color='#d4a53a' if item in layout['racks'] else '#a57955', alpha=.9))
    for index, point in enumerate(layout['destinations']):
        ax.plot(point['x'], point['y'], 'o', color='#156b9c', ms=9)
        ax.annotate(['A inspection', 'B inspection', 'C inspection', 'HOME'][index], (point['x'], point['y']), xytext=(5, 10), textcoords='offset points')
    xy = np.array(layout['mapping_world_route'])[:, :2]
    ax.plot(xy[:, 0], xy[:, 1], '--', color='#198a73', alpha=.65, label='Planned mapping route (not measured trajectory)')
    ax.text(-7.5, 4.8, 'RECEIVING', ha='center', weight='bold')
    ax.text(7.1, 4.8, 'SHIPPING', ha='center', weight='bold')
    ax.set(xlim=(-10, 10), ylim=(-7, 7), xlabel='Gazebo world X (m)', ylabel='Gazebo world Y (m)',
           title='Warehouse v1 | 18 x 12 m | Design floor plan')
    ax.set_aspect('equal')
    ax.grid(alpha=.15)
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.09))
    fig.tight_layout()
    fig.savefig(ROOT / 'screenshots/layout_plan.png', dpi=160)
    fig.savefig(ROOT / 'screenshots/layout_plan.svg')
    plt.close(fig)

    # Conservative AABB checks supplement, but do not replace, live simulation.
    collisions = []
    points = [('spawn', spawn['x'], spawn['y'])] + [(p['name'], p['x'], p['y']) for p in layout['destinations']]
    for name, x, y in points:
        for obstacle, (x0, y0, x1, y1) in footprints.items():
            if x0 - .3 <= x <= x1 + .3 and y0 - .3 <= y <= y1 + .3:
                collisions.append([name, obstacle])
    report = {'scene_id': layout['scene_id'], 'asset_footprints': footprints,
              'spawn_and_goal_aabb_collisions': collisions, 'mapping_points': len(route['mapping']),
              'note': 'Route is predefined; live mapping/navigation have separate acceptance logs.'}
    (ROOT / 'logs/scene_geometry.json').write_text(json.dumps(report, indent=2) + '\n')
    if collisions:
        raise SystemExit('Spawn/goal clearance check failed: ' + str(collisions))
    print(json.dumps({'scene_built': True, 'racks': len(layout['racks']), 'props': len(layout['props']),
                      'mapping_points': len(route['mapping']), 'clearance_check': 'passed'}, indent=2))


if __name__ == '__main__':
    main()
