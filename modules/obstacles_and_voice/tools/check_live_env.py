"""Read-only WSL process/port and installed overlay fingerprint inspection."""
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess


def fingerprint(path):
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None


def inspect():
    overlay = Path('/tmp/w267c0r2-nav2')
    patterns = re.compile(r'\bgz sim\b|\bros2 launch\b|\bnav2_\w+|\bamcl\b|planner_server|'
                          r'w267_17_b_stage\.py|patrol_worker\.py|host/(?:live_)?server\.py|'
                          r'c6_obstacle_agent\.py|c6_codex_bridge\.py|w267_16_arbiter\.py')
    running = []
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name) in (os.getpid(), os.getppid()):
            continue
        try:
            command = (proc / 'cmdline').read_bytes().decode('utf-8', 'replace').replace('\0', ' ')
        except OSError:
            continue
        if m := patterns.search(command):
            running.append({'pid': int(proc.name), 'pattern': m.group()})
    ports = subprocess.check_output(['ss', '-H', '-ltn', '( sport = :8914 or sport = :8915 )'], text=True).splitlines()
    rev = subprocess.run(['git', '-C', str(overlay / 'src'), 'rev-parse', 'HEAD'],
                         text=True, capture_output=True, check=False)
    return {'procs': len(running), 'processes': sorted(running, key=lambda x: x['pid']),
            'port_listeners': ports, 'ros_setup': Path('/opt/ros/jazzy/setup.bash').is_file(),
            'overlay_setup': (overlay / 'install/setup.bash').is_file(),
            'overlay_revision': rev.stdout.strip() if rev.returncode == 0 else None,
            'sha256': {stem: fingerprint(overlay / 'install/lib' / stem) for stem in
                       ('libnav2_navfn_planner.so', 'libnav2_costmap_2d_core.so', 'nav2_planner/planner_server')}}


if __name__ == '__main__':
    print(json.dumps(inspect(), indent=2))
