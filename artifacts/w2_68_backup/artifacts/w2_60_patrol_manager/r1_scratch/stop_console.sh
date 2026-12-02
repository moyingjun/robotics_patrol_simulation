#!/usr/bin/env bash
# stop the W2.60 console process (safe: pattern does not appear in this call's argv)
pkill -f 'server_w260.py --bind' 2>/dev/null
sleep 1
pgrep -af 'server_w260.py --bind' >/dev/null 2>&1 && echo "still-running" || echo "console-stopped"
