#!/usr/bin/env bash
set -e
profile=$(cd "$(dirname "$0")/.." && pwd)
exec bash "$profile/../scripts/tasks.sh" "$@" --project-root "$profile"
