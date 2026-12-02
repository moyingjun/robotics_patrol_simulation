#!/usr/bin/env bash
# Launch the B2-D asset gallery in Gazebo Harmonic.
#
# This starts a simulation. Do not run it without the current task's explicit
# authorisation. The script refuses to start if another `gz sim` is running.
#
#   bash ready/run_gallery.sh              # GUI
#   bash ready/run_gallery.sh --headless   # server + sensors, no GUI
#
# Camera topics (when the Sensors system is active):
#   /b2d/gallery/overview   1280x720, overview of the whole gallery
#   /b2d/gallery/shelf      960x540, shelf-front close view
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORLD="$ROOT/worlds/b2d_asset_gallery.sdf"

if [ -f /opt/ros/jazzy/setup.bash ]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
fi

if pgrep -f "gz sim" >/dev/null 2>&1; then
  echo "Refusing to start: a gz sim process is already running." >&2
  echo "Stop it with the project's staged stop procedure first." >&2
  exit 1
fi

export GZ_SIM_RESOURCE_PATH="$ROOT/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

HEADLESS=0
if [ "${1:-}" = "--headless" ]; then
  HEADLESS=1
  shift
fi

echo "world: $WORLD"
echo "resource path: $GZ_SIM_RESOURCE_PATH"
echo "topics: /b2d/gallery/overview  /b2d/gallery/shelf"

if [ "$HEADLESS" = "1" ]; then
  exec gz sim -s -r "$WORLD" "$@"
else
  exec gz sim -r "$WORLD" "$@"
fi
