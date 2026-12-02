#!/usr/bin/env python3
"""Bounded actual RGB capture and optional QR/HSV inspection; no movement."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import time
import cv2
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from inspection_vision import inspect_image

ROOT = Path(__file__).resolve().parent.parent
parser = argparse.ArgumentParser()
parser.add_argument('--station', choices=('inspection_a', 'inspection_b', 'inspection_c'))
args = parser.parse_args()
rclpy.init()
node = Node('warehouse_inspection_capture', parameter_overrides=[Parameter('use_sim_time', value=True)])
messages = []
sub = node.create_subscription(Image, '/inspection/camera/image', lambda m: messages.append(m), qos_profile_sensor_data)
until = time.monotonic()+15
while not messages and time.monotonic() < until:
    rclpy.spin_once(node, timeout_sec=.1)
if not messages:
    node.destroy_node(); rclpy.shutdown()
    raise SystemExit('No camera image within 15 seconds')
msg = messages[-1]
frame = CvBridge().imgmsg_to_cv2(msg, 'bgr8')
name = 'camera_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f')
folder = ROOT / 'logs/vision' / name
folder.mkdir(parents=True)
cv2.imwrite(str(folder / 'raw.png'), frame)
result = {'source': 'robot_rgb_pixels', 'frame_id': msg.header.frame_id, 'shape': list(frame.shape),
          'sensor_stamp': msg.header.stamp.sec+msg.header.stamp.nanosec/1e9, 'files': ['raw.png']}
if args.station:
    observation, annotated = inspect_image(frame, args.station)
    cv2.imwrite(str(folder / 'annotated.png'), annotated)
    result.update(observation=observation)
(folder / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
print(json.dumps(result, ensure_ascii=False, indent=2))
print('EVIDENCE', folder)
node.destroy_node(); rclpy.shutdown()
