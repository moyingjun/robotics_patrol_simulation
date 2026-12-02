"""Stage selected existing source assets in the isolated candidate, no runtime data."""
from pathlib import Path
import os
import shutil

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT.parents[2] / 'robotics_patrol_simulation'
NAMES = ('w2_54_b2_d_assets', 'w2_57', 'w2_60_patrol_manager', 'w2_66', 'w2_67_08R3_closeout',
         'w2_67_10R1', 'w2_67_11R3', 'w2_67_12_phase1', 'w2_67_12_phase2',
         'w2_67_13_phase_a', 'w2_67_15_p2_candidate', 'w2_67_15_s2_c1_candidate',
         'w2_67_15_s2_c2', 'w2_67_15_s2_c3', 'w2_67_16', 'w2_67_17_b',
         'w2_67_18', 'w2_67_19', 'w2_67_21', 'w2_67_22')
SKIP = {'runs', 'logs', 'runtime', '__pycache__', 'tests', 'test', 'reports',
        'archives', 'node_modules', '.git', 'evidence'}
EXT = {'.py', '.sh', '.json', '.yaml', '.yml', '.xacro', '.sdf', '.png',
       '.pgm', '.js', '.mjs', '.css', '.html', '.wav', '.txt'}


def stage():
    copied = []
    for name in NAMES:
        source = SOURCE / 'artifacts' / name
        if not source.is_dir():
            print('MISSING SOURCE', source)
            continue
        for directory, dirs, files in os.walk(source, followlinks=False):
            dirs[:] = [d for d in dirs if d not in SKIP and not d.startswith('.')
                       and not (Path(directory) / d).is_symlink()]
            for filename in files:
                src = Path(directory) / filename
                if src.is_symlink() or src.suffix.lower() not in EXT or src.stat().st_size > 5_000_000:
                    continue
                dst = ROOT / src.relative_to(SOURCE)
                if dst.exists():
                    continue
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(src, dst)
                copied.append(dst.relative_to(ROOT).as_posix())
    # Frozen production assets are copied byte-for-byte into the isolated tree.
    for subtree in ('robot', 'worlds', 'maps', 'config'):
        source = SOURCE / 'indoor_patrol/warehouse' / subtree
        for directory, dirs, files in os.walk(source, followlinks=False):
            dirs[:] = [d for d in dirs if d not in SKIP and not d.startswith('.')
                       and not (Path(directory) / d).is_symlink()]
            for filename in files:
                src = Path(directory) / filename
                if src.is_symlink() or src.stat().st_size > 5_000_000:
                    continue
                dst = ROOT / src.relative_to(SOURCE)
                if dst.exists():
                    continue
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(src, dst)
                copied.append(dst.relative_to(ROOT).as_posix())
    print('Staged source files:', len(copied))
    return copied


if __name__ == '__main__':
    stage()
