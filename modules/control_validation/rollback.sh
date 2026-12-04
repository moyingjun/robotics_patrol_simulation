#!/usr/bin/env bash
set -e
r=$(cd -- "$(dirname -- "$0")" && pwd)
if [ ! -s "$r/raw/live.run" ]; then
  printf '%s\n' 'No R3 formal run has been started.'
  exit 0
fi
read -r rid < "$r/raw/live.run"
if [ -s "$r/raw/$rid/archive-complete" ]; then
  printf '%s\n' 'The latest R3 formal run has already been released.'
  exit 0
fi
exec python3 -B "$r/live.py" shutdown
