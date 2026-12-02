#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
project=$(cd "$(dirname "$0")/.." && pwd)
export TZ=Asia/Shanghai
exec python3 "$project/scripts/task_console.py" "$@"
