"""Generate the isolated candidate's file list and SHA-256, excluding the hash file itself."""
from pathlib import Path
import hashlib

ROOT = Path(__file__).resolve().parent
files = sorted((p for p in ROOT.rglob('*') if p.is_file() and p.name not in {'SHA256SUMS', 'FILES.md'}),
               key=lambda p: p.relative_to(ROOT).as_posix())
names = [p.relative_to(ROOT).as_posix() for p in files] + ['FILES.md']
names.sort()
(ROOT / 'FILES.md').write_text('# 文件清单\n\n相对本目录；SHA256SUMS 自身不列入哈希。\n\n' +
                               ''.join(f'- `{name}`\n' for name in names) + '- `SHA256SUMS`\n', encoding='utf8')
rows = []
for name in names:
    data = (ROOT / name).read_bytes()
    rows.append(hashlib.sha256(data).hexdigest() + '  ' + name + '\n')
(ROOT / 'SHA256SUMS').write_text(''.join(rows), encoding='utf8', newline='\n')
print('Manifest files:', len(names), '(plus SHA256SUMS)')
