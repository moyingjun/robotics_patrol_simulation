#!/usr/bin/env bash
# stop the R1 driver (its pattern is not in this script's argv)
pkill -f 'run_resume_test.py' 2>/dev/null
pkill -f 'run_pause_test.py' 2>/dev/null
pkill -f 'run_vision_test.py' 2>/dev/null
sleep 1
pgrep -af 'run_resume_test.py|run_pause_test.py|run_vision_test.py' >/dev/null 2>&1 \
  && echo "driver-still-running" || echo "driver-stopped"
