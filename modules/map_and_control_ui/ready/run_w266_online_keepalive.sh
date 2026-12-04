#!/usr/bin/env bash
# W2.66-A4 persistent live session.
#
# The launcher returns after writing READY, but its background children are
# tied to this WSL session.  Keeping this wrapper alive keeps the stack alive;
# the acceptance tools then run from separate ``wsl`` invocations.
#
#   bash ready/run_w266_online_keepalive.sh <run_id>
#   touch /tmp/w266_a4_release_<run_id>      # release after teardown
#
# This wrapper starts nothing else and sends no signal to the stack.
here=$(cd "$(dirname "$0")" && pwd)
run_id="${1:?usage: run_w266_online_keepalive.sh RUN_ID}"
release="/tmp/w266_a4_release_${run_id}"
launch_log="/tmp/${run_id}_launch.log"
rm -f "$release" "/tmp/${run_id}_launch.rc" "/tmp/${run_id}_live"
if bash "$here/run_w266_online.sh" --execute --run-id "$run_id" >"$launch_log" 2>&1; then
  rc=0
else
  rc=$?
fi
echo "$rc" >"/tmp/${run_id}_launch.rc"
if [ "$rc" -eq 0 ]; then
  : >"/tmp/${run_id}_live"
  while [ ! -f "$release" ]; do
    sleep 3
  done
fi
exit "$rc"
