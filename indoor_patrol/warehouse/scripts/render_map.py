#!/usr/bin/env python3
"""Plot the saved SLAM map and named goals; do not invent a measured trajectory."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parent.parent
path = ROOT / 'maps/warehouse.yaml'
metadata = yaml.safe_load(path.read_text())
image = np.array(Image.open(path.parent / metadata['image']).convert('L'))
height, width = image.shape
resolution = metadata['resolution']
ox, oy, _ = metadata['origin']
fig, ax = plt.subplots(figsize=(12, 8))
ax.imshow(image, cmap='gray', vmin=0, vmax=255, origin='upper',
          extent=(ox, ox + width * resolution, oy, oy + height * resolution))
points = json.loads((ROOT / 'config/waypoints.json').read_text())['patrol']
for point, label in zip(points, ('RACK A', 'RACK B', 'RACK C', 'HOME')):
    ax.plot(point['x'], point['y'], 'o', color='#d64a35', markersize=8)
    ax.annotate(label, (point['x'], point['y']), xytext=(5, 8), textcoords='offset points', color='#a42e20', weight='bold')
ax.set(xlabel='SLAM map X (m)', ylabel='SLAM map Y (m)',
       title='Warehouse SLAM map and named goals | no trajectory overlay')
ax.set_aspect('equal')
fig.tight_layout()
fig.savefig(ROOT / 'screenshots/slam_map.png', dpi=160, bbox_inches='tight')
plt.close(fig)
report = {'width': width, 'height': height, 'resolution_m': resolution,
          'origin': metadata['origin'], 'unknown_pixels': int(np.sum(image == 205)),
          'unknown_fraction_of_grid': round(float(np.mean(image == 205)), 4),
          'note': 'Unknown fraction is a grid statistic, not surveyed floor coverage or map accuracy.'}
(ROOT / 'logs/map_summary.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
