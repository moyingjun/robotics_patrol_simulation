#!/usr/bin/env python3
"""Bind a saved map to geometry; changing only the overview camera needs no remap."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
from zoneinfo import ZoneInfo

import yaml

ROOT = Path(__file__).resolve().parent.parent


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def current():
    layout = json.loads((ROOT / 'config/layout.json').read_text())
    geometric = {k: layout[k] for k in ('floor', 'spawn', 'racks', 'props', 'rack_guard_height')}
    manifest = json.loads((ROOT / 'assets_manifest.json').read_text())
    geometric['asset_source_commit'] = manifest['commit']
    fingerprint = hashlib.sha256(json.dumps(geometric, sort_keys=True).encode()).hexdigest()
    path = ROOT / 'maps/warehouse.yaml'
    metadata = yaml.safe_load(path.read_text())
    return {'geometry_sha256': fingerprint, 'yaml_sha256': sha(path),
            'image_sha256': sha(path.parent / metadata['image'])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('record', 'check'))
    args = parser.parse_args()
    context = current()
    path = ROOT / 'maps/map_context.json'
    if args.command == 'record':
        context['saved_at'] = datetime.now(ZoneInfo('Asia/Shanghai')).isoformat()
        path.write_text(json.dumps(context, indent=2) + '\n')
        print('Recorded warehouse map/geometry context:', path)
    else:
        saved = json.loads(path.read_text())
        if any(saved.get(k) != v for k, v in context.items()):
            raise SystemExit('Warehouse geometry/map changed: rebuild and save the SLAM map before navigation.')
        print('Warehouse map and geometry match.')


if __name__ == '__main__':
    main()
