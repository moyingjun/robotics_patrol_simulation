"""Copy and verify the existing telemetry bridge's manifest dependencies."""
from pathlib import Path
import hashlib
import shutil

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT.parents[2] / 'robotics_patrol_simulation'
REL = Path('artifacts/w2_67_16/workstreams/ros_telemetry')
source, target = SOURCE / REL, ROOT / REL
rows = (source / 'SHA256SUMS.txt').read_text(encoding='utf8').splitlines()
for line in rows:
    if not line.strip():
        continue
    digest, name = line.split('  ', 1)
    src, dst = (source / name).resolve(), (target / name).resolve()
    if not src.is_relative_to(source.resolve()) or not dst.is_relative_to(target.resolve()):
        raise ValueError('manifest path escapes telemetry directory')
    if hashlib.sha256(src.read_bytes()).hexdigest() != digest:
        raise ValueError(f'source manifest mismatch: {name}')
    if not dst.exists():
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dst)
    if hashlib.sha256(dst.read_bytes()).hexdigest() != digest:
        raise ValueError(f'candidate manifest mismatch: {name}')
print(f'telemetry dependencies verified: {len(rows)}')
