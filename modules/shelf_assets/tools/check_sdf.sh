#!/usr/bin/env bash
# Static SDFormat syntax check for the B2-D library. Run inside WSL:
#   wsl -d Ubuntu-24.04 -e bash -lc 'bash /mnt/c/.../tools/check_sdf.sh'
# This never starts Gazebo; it only calls `gz sdf -k`.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if [ -f /opt/ros/jazzy/setup.bash ]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
fi
export GZ_SIM_RESOURCE_PATH="$ROOT/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

# The gz sdf CLI cannot resolve model:// includes (no find callback), so check
# the world-level structure with includes removed; include resolution and pose
# matching are checked by tools/validate_assets.py.
python3 - <<'PY'
from pathlib import Path
import xml.etree.ElementTree as ET
root = ET.parse('worlds/b2d_asset_gallery.sdf').getroot()
world = root.find('world')
for inc in list(world.findall('include')):
    world.remove(inc)
ET.indent(root)
Path('reports').mkdir(exist_ok=True)
Path('reports/world_shell.sdf').write_text(
    '<?xml version="1.0" ?>\n' + ET.tostring(root, encoding='unicode') + '\n',
    encoding='utf-8')
PY

total=0
ok=0
for f in models/*/model.sdf; do
  total=$((total + 1))
  if gz sdf -k "$f" >/dev/null 2>&1; then
    ok=$((ok + 1))
  else
    echo "FAIL $f"
    gz sdf -k "$f" 2>&1 | head -5
  fi
done

world="FAIL"
if gz sdf -k reports/world_shell.sdf >/dev/null 2>&1; then
  world="PASS"
fi

printf '{"models_total":%d,"models_ok":%d,"world_shell":"%s","checker":"gz sdf -k"}\n' \
  "$total" "$ok" "$world" > reports/sdf_check.json
cat reports/sdf_check.json

test "$ok" -eq "$total"
test "$world" = "PASS"
