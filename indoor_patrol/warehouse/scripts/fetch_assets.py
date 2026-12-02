#!/usr/bin/env python3
"""Fetch only pinned warehouse assets; verify Git blob hashes; no package install."""
import argparse
import concurrent.futures
import hashlib
import json
from pathlib import Path
import urllib.request

ROOT = Path(__file__).resolve().parent.parent


def blob_hash(data):
    return hashlib.sha1(b'blob ' + str(len(data)).encode() + b'\0' + data).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='只校验，不联网')
    args = parser.parse_args()
    manifest = json.loads((ROOT / 'assets_manifest.json').read_text(encoding='utf-8'))
    total = sum(item['size'] for item in manifest['files'])
    if total > 20_000_000:
        raise SystemExit('清单超过本样品资源预算，拒绝下载')

    def fetch(item):
        target = ROOT / item['output']
        if target.exists() and blob_hash(target.read_bytes()) == item['git_blob_sha1']:
            return 'verified'
        if args.check:
            raise RuntimeError('文件缺失或校验失败: ' + item['output'])
        if target.exists():
            raise RuntimeError('已有不同内容的文件，拒绝覆盖: ' + str(target))
        url = f"https://raw.githubusercontent.com/{manifest['repository']}/{manifest['commit']}/{item['path']}"
        request = urllib.request.Request(url, headers={'User-Agent': 'ROS2-Graduation-Warehouse/1.0'})
        with urllib.request.urlopen(request, timeout=40) as response:
            data = response.read(item['size'] + 1)
        if len(data) != item['size'] or blob_hash(data) != item['git_blob_sha1']:
            raise RuntimeError('来源内容校验失败: ' + item['path'])
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        return 'downloaded'

    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(fetch, manifest['files']))
    print(json.dumps({'files': len(results), 'bytes': total, 'verified': results.count('verified'),
                      'downloaded': results.count('downloaded'), 'commit': manifest['commit']}, indent=2))


if __name__ == '__main__':
    main()
