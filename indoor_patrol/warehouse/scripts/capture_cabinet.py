#!/usr/bin/env python3
"""Bounded actual robot camera cabinet probe; no simulator truth or motion."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import time
from zoneinfo import ZoneInfo

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cabinet_vision import inspect_cabinet

ROOT = Path(__file__).resolve().parent.parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--cabinet', choices=('A','B'), required=True)
args = parser.parse_args()
plan = json.loads((ROOT/'config/cabinet_plan.json').read_text())
calibration = json.loads((ROOT/'config/cabinet_calibration.json').read_text())
rclpy.init()
node = Node('cabinet_actual_camera_probe',parameter_overrides=[Parameter('use_sim_time',value=True)])
messages = []
subscription = node.create_subscription(Image,'/inspection/camera/image',messages.append,qos_profile_sensor_data)
end = time.monotonic()+15
while len(messages)<3 and time.monotonic()<end:
    rclpy.spin_once(node,timeout_sec=.1)
if len(messages)<3:
    node.destroy_node(); rclpy.shutdown()
    raise SystemExit('No actual fresh camera samples within 15s')
message = messages[-1]
frame = CvBridge().imgmsg_to_cv2(message,'bgr8')
vision, annotated = inspect_cabinet(frame,args.cabinet,plan['cabinets'][args.cabinet]['cells'],calibration)
stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f')
folder = ROOT/'logs/cabinet_probes'/stamp
folder.mkdir(parents=True)
for name, pixels in [('raw.png',frame),('annotated.png',annotated)]:
    if not cv2.imwrite(str(folder/name),pixels):
        raise RuntimeError('Image could not be saved')
report = {'source':'actual_ros_robot_camera','timestamp':datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
    'frame_id':message.header.frame_id,'sensor_stamp':message.header.stamp.sec+message.header.stamp.nanosec/1e9,
    'image_sha256':{name:hashlib.sha256((folder/name).read_bytes()).hexdigest() for name in ('raw.png','annotated.png')},
    'plan_sha256':hashlib.sha256((ROOT/'config/cabinet_plan.json').read_bytes()).hexdigest(),
    'vision':vision}
(folder/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({'path':str(folder),'status':vision['status'],'complete':vision['complete'],
    'qr':vision['decoded_qr'],'cells':{k:(v['observed'],v['reason']) for k,v in vision['cells'].items()}},ensure_ascii=False))
node.destroy_node(); rclpy.shutdown()
