#!/usr/bin/env python3
"""Add reproducible RGB sensor and QR/color cargo labels in user files only."""
import hashlib
import json
import math
import shutil
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from build_scene import ROOT, add, write_generated


def main():
    # Rebuild the original world first: reruns never duplicate cards.
    from build_scene import main as build
    build()
    world_path = ROOT / 'worlds/warehouse.sdf.xacro'
    tree = ET.parse(world_path)
    world = tree.getroot().find('world')
    folder = ROOT / 'assets/inspection_labels/materials/textures'
    folder.mkdir(parents=True, exist_ok=True)
    encoder = cv2.QRCodeEncoder_create()
    colors = {'red': '#e52222', 'blue': '#154fe5', 'green': '#16ad48'}
    calibration = None
    for card in json.loads((ROOT / 'config/inspection_scenario.json').read_text())['cards']:
        qr = encoder.encode(card['qr'])
        # An explicit quiet zone makes the printed target independently decodable.
        qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        image = Image.new('RGB', (1000, 500), 'white')
        image.paste(Image.fromarray(qr).resize((360, 360), Image.Resampling.NEAREST), (40, 65))
        draw = ImageDraw.Draw(image)
        draw.rectangle((565, 95, 945, 405), fill=colors[card['actual_color']])
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 29)
        draw.text((42, 18), card['qr'], font=font, fill='#172d39')
        texture = folder / (card['station'] + '.png')
        image.save(texture)
        # QR corners refer to the inner code (quiet zone excluded). The same
        # projective geometry locates a separate color patch in a camera image.
        border = 4 * 360 / qr.shape[0]
        side = 360 - border * 2
        calibration = {'qr_rect': [40 + border, 65 + border, side, side],
                       'patch_rect': [610, 135, 900, 365], 'image_size': [1000, 500]}
        model = add(world, 'model', name='inspection_label_' + card['station'])
        add(model, 'static', 'true')
        # Local X is camera-right (-world Y), local Y is up (+world Z).
        add(model, 'pose', f"{card['x']} {card['y']} {card['z']} {math.pi/2} 0 {-math.pi/2}")
        visual = add(add(model, 'link', name='link'), 'visual', name='label')
        plane = add(add(visual, 'geometry'), 'plane')
        add(plane, 'normal', '0 0 1')
        add(plane, 'size', '0.8 0.4')
        material = add(visual, 'material')
        add(material, 'ambient', '1 1 1 1')
        add(material, 'diffuse', '1 1 1 1')
        metal = add(add(material, 'pbr'), 'metal')
        add(metal, 'albedo_map', f'model://inspection_labels/materials/textures/{texture.name}')
        add(metal, 'roughness', '1')
        add(metal, 'metalness', '0')
    ET.indent(tree)
    write_generated(world_path, '<?xml version="1.0"?>\n' + ET.tostring(tree.getroot(), encoding='unicode') + '\n')
    (ROOT / 'config/label_calibration.json').write_text(json.dumps(calibration, indent=2) + '\n')
    original = Path('/opt/ros/jazzy/share/nav2_minimal_tb3_sim/urdf/gz_waffle.sdf.xacro')
    robot_dir = ROOT / 'robot'
    robot_dir.mkdir(exist_ok=True)
    if not (robot_dir / 'gz_waffle.original.sdf.xacro').exists():
        shutil.copy2(original, robot_dir / 'gz_waffle.original.sdf.xacro')
    robot = ET.parse(original)
    base = robot.getroot().find('./model/link[@name="base_link"]')
    sensor = add(base, 'sensor', name='inspection_rgb', type='camera')
    add(sensor, 'pose', '0.08 0 0.55 0 0 0')
    add(sensor, 'always_on', 'true')
    add(sensor, 'update_rate', '8')
    add(sensor, 'topic', '/inspection/camera/image')
    add(sensor, 'gz_frame_id', 'inspection_camera_optical')
    camera = add(sensor, 'camera')
    add(camera, 'horizontal_fov', '1.1')
    image = add(camera, 'image')
    add(image, 'width', '960')
    add(image, 'height', '540')
    add(image, 'format', 'R8G8B8')
    clip = add(camera, 'clip')
    add(clip, 'near', '0.05')
    add(clip, 'far', '30')
    ET.indent(robot)
    write_generated(robot_dir / 'gz_waffle_rgb.sdf.xacro', '<?xml version="1.0"?>\n' + ET.tostring(robot.getroot(), encoding='unicode') + '\n')
    report = {'sensor_topic': '/inspection/camera/image', 'width': 960, 'height': 540,
              'rate_hz': 8, 'mount_base_link': [0.08, 0, 0.55], 'labels_bottom_z': 0.38,
              'laser_z_approx': 0.16, 'map_geometry_changed': False,
              'original_robot_sha256': hashlib.sha256(original.read_bytes()).hexdigest()}
    (ROOT / 'logs/vision_scene_preparation.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
