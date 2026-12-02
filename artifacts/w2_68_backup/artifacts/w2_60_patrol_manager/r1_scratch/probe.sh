#!/usr/bin/env bash
# read-only environment probe for W2.60-R1
echo "== python3 / ros procs with args =="
ps -eo pid,ppid,etime,args --no-headers | grep -E "python3|gz sim|ruby|nav2|_ros2_daemon" | grep -v grep | head -40
echo "== comm snapshot =="
ps -eo pid,comm --no-headers | awk '$2 ~ /^(gz|gz_server|ruby|nav2_|ros_gz_bridge|ros_gz_image|python3)$/' | head -40
echo "== flags =="
ls -la /tmp/w25* /tmp/w26* 2>/dev/null
echo "== php/shm sem =="
ls /dev/shm 2>/dev/null | wc -l
echo "== uptime =="
uptime
echo "== console ports =="
ss -ltnp 2>/dev/null | grep -E ":879[0-9]|:880[0-9]" | head -20
