#!/usr/bin/env bash
# Run the real launcher in a temporary tree with all stack commands stubbed.
set -euo pipefail
candidate=$(cd -- "$(dirname -- "$0")" && pwd)
launcher="$candidate/artifacts/w2_67_22/run_integrated.sh"
python_bin=$(command -v python || command -v python3)
[[ -n "$python_bin" ]]
export R2_FIXTURE_PYTHON="$python_bin"

root=$(mktemp -d)
launcher_pid=""
cleanup_fixture(){
    if [ -n "$launcher_pid" ]; then
        kill -TERM "$launcher_pid" 2>/dev/null || true
    fi
    rm -rf -- "$root"
}
trap cleanup_fixture EXIT

mkdir -p "$root/bin" "$root/overlay/install/lib"
touch "$root/overlay/install/setup.bash" \
      "$root/overlay/install/lib/libnav2_navfn_planner.so" \
      "$root/overlay/install/lib/libnav2_costmap_2d_core.so"
export R2_FIXTURE_ROOT="$root"
export W26717B_NAV2_OVERLAY="$root/overlay" W26717B_STACK_SECONDS=30
export PATH="$root/bin:$PATH"

# These functions replace platform and stack commands for every launcher child.
source(){
    if [ "$1" != /opt/ros/jazzy/setup.bash ]; then builtin source "$@"; fi
}
flock(){ [ "$*" = '-n 9' ]; }
pgrep(){ return 1; }
ss(){ return 0; }
cut(){
    if [ "$*" = '-c1-8 /proc/sys/kernel/random/uuid' ]; then
        "$R2_FIXTURE_PYTHON" -B -c 'import uuid; print(uuid.uuid4().hex[:8])'
    else
        command cut "$@"
    fi
}
readlink(){
    if [ "$1" = /proc/self/ns/net ]; then printf 'offline-net\n'; else command readlink "$@"; fi
}
ros2(){
    [ "$1 $2" = 'pkg prefix' ] || return 1
    printf '%s\n' "$W26717B_NAV2_OVERLAY"
}
install(){
    # Redirect the launcher's temporary receipt directory to the fixture.
    [ "$1 $2 $3" = '-d -m 700' ]
    [[ "$4" = /tmp/w26717b-receipts-* ]]
}
unshare(){
    [ "$1 $2 $3 $4 $5" = '-Urnm --propagation private bash -ec' ] || return 50
    [ "$7" = w26717b ] || return 51
    exec bash "$R2_FIXTURE_ROOT/stage.sh" "$9" "${10}"
}
export -f source flock pgrep ss cut readlink ros2 install unshare

# Block actual execution of stage, gateway, proxy and Linux process tools.
# The embedded launcher Python is executed unchanged. Only its external
# HTTP response and the stop summary's process inspection are stubbed.
cat > "$root/bin/python3" <<'SH'
#!/usr/bin/env bash
set -e
if [ "$1" = -B ]; then
    case "$2" in
        */report_handoff.py) exit 0 ;;
        */gateway_candidate.py|*/api_proxy.py)
            trap 'exit 0' TERM
            while :; do sleep 0.1; done ;;
        *) exit 52 ;;
    esac
fi
[ "$1" = '-' ] || exit 53
shift
exec "$R2_FIXTURE_PYTHON" -B "$R2_FIXTURE_ROOT/python_fixture.py" "$R2_FIXTURE_LIVE" "$@"
SH
chmod +x "$root/bin/python3"
cat > "$root/python_fixture.py" <<'PY'
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import urllib.request
from unittest.mock import patch

source = sys.stdin.read()
case = os.environ['R2_FIXTURE_CASE']
run_id = os.environ.get('W260_RUN_ID')
live_root = Path(sys.argv[1])


def status(url, *, timeout):
    assert url.endswith('/api/w2/status') and timeout == 2
    if case == 'changed-preflight':
        path = live_root / run_id / 'c2-preflight.json'
        path.write_text('{"run_id":"different"}', encoding='utf-8')
    value = 'different' if case == 'bad-status' else run_id
    return io.StringIO(json.dumps({'run_id': value}))


def inspect(argv, **kwargs):
    assert argv[0] in {'ss', 'pgrep'}, argv
    return subprocess.CompletedProcess(argv, 0, stdout='')


if 'pidfd_open' in source:
    raise SystemExit('Unexpected forced cleanup in graceful fixture')
sys.argv = ['-', *sys.argv[2:]]
with patch.object(urllib.request, 'urlopen', status), patch.object(subprocess, 'run', inspect):
    exec(compile(source, '<launcher>', 'exec'), {'__name__': '__main__'})
PY
cat > "$root/stage.sh" <<'SH'
#!/usr/bin/env bash
set -euo pipefail
rid=$1 dest=$2
live="$R2_FIXTURE_LIVE/$rid"
mkdir -p "$dest" "$live/control"
finish(){
    local kind=$1 rc=$2
    printf '%s\n' "$kind" > "$dest/stage_exit.fixture"
    printf '{"run_id":"%s","lock_released_and_reacquired":true,"remaining_token_pids":[]}\n' "$rid" > "$dest/cleanup.json"
    mkdir -p "$dest/control"
    printf '{"ok":true,"phase":"STOPPED_SETTLED"}\n' > "$dest/control/cancel_result.json"
    rm -rf -- "$live"
    exit "$rc"
}
trap 'finish TERM 1' TERM
touch "$dest/stage_started.fixture"
if [ "$R2_FIXTURE_CASE" = early ]; then
    while :; do sleep 0.1; done
fi
meta=$rid preflight=$rid
if [ "$R2_FIXTURE_CASE" = bad-meta ]; then meta=different; fi
if [ "$R2_FIXTURE_CASE" = bad-preflight ]; then preflight=different; fi
printf '{"run_id":"%s"}\n' "$meta" > "$live/run_meta.json"
printf '{"run_id":"%s"}\n' "$preflight" > "$live/c2-preflight.json"
printf '%s\n' "$live" > "$dest/live.path"
while [ ! -f "$live/control/finalize" ]; do sleep 0.1; done
finish finalize 0
SH

# Git Bash and Linux use different temporary paths for native Python.
python_path(){
    if command -v cygpath >/dev/null; then cygpath -am "$1"; else printf '%s\n' "$1"; fi
}

launch(){
    export R2_FIXTURE_CASE=$1
    case_dir="$root/$R2_FIXTURE_CASE with spaces"
    work="$case_dir/artifacts/w2_67_22"
    mkdir -p "$work/evidence"
    mkdir -p "$case_dir/artifacts/w2_67_12_phase2"
    printf '<root/>\n' > "$case_dir/artifacts/w2_67_12_phase2/route.xml"
    cp "$launcher" "$work/run_integrated.sh"
    current="$work/evidence/current_run.json"
    printf '{"state":"ACTIVE","run_id":"old","live":"old-live"}\n' > "$current"
    export R2_FIXTURE_LIVE="$case_dir/temporary"
    test_active=0
    bash "$work/run_integrated.sh" > "$case_dir/launcher.log" 2>&1 &
    launcher_pid=$!
}

await(){
    local attempts=160
    until "$@"; do
        if ! kill -0 "$launcher_pid" 2>/dev/null || (( --attempts == 0 )); then
            cat "$case_dir/launcher.log" >&2
            return 1
        fi
        sleep 0.05
    done
}

has_state(){ grep -q "\"state\": \"$1\"" "$current"; }
stage_started(){ compgen -G "$work/runs/*/stage_started.fixture" >/dev/null; }

check_terminal(){
    local state=$1 code=$2 request=$3 result=0
    await has_state "$state"
    wait "$launcher_pid" || result=$?
    launcher_pid=""
    if [ "$result" -ne "$code" ]; then cat "$case_dir/launcher.log" >&2; return 1; fi
    "$R2_FIXTURE_PYTHON" -B - "$(python_path "$current")" "$state" "$code" "$request" <<'PY'
import json
from pathlib import Path
import sys

current, state, code, request = sys.argv[1:]
row = json.loads(Path(current).read_text(encoding='utf-8'))
assert row['state'] == state and row['exit_code'] == int(code), row
assert row['live'] is None and row['proxy_url'] is None, row
assert row['run_id'] != 'old' and row['finished_at'] and row['started_at'], row
archive = Path(row['dest'])
assert archive.name == row['run_id'] and not (archive / 'live.path').exists(), archive
assert json.loads((archive / 'launcher_result.json').read_text(encoding='utf-8')) == row
assert (archive / 'stage_exit.fixture').read_text(encoding='utf-8').strip() == request
PY
    if [ "$test_active" -eq 0 ] && grep -q LIVE_READY "$case_dir/launcher.log"; then
        cat "$case_dir/launcher.log" >&2
        return 1
    fi
}

bash -n "$launcher"
printf 'PASS Bash syntax\n'

launch early
await stage_started
has_state STARTING
kill -TERM "$launcher_pid"
check_terminal FAILED 143 TERM
printf 'PASS interrupt before live.path: STARTING -> FAILED, stage handled TERM\n'

for scenario in bad-status bad-meta bad-preflight changed-preflight; do
    launch "$scenario"
    case "$scenario" in
        bad-status|changed-preflight) request=finalize ;;
        *) request=TERM ;;
    esac
    check_terminal FAILED 18 "$request"
    printf 'PASS %s: rejects mismatched run_id without ACTIVE\n' "$scenario"
done

launch normal
await has_state ACTIVE
test_active=1
active=$(<"$current")
[[ "$active" != *old-live* && "$active" != *'"live": null'* ]]
stop_name=$(python3 - "$current" <<'PY'
import json, sys
from pathlib import Path
print(Path(json.load(open(sys.argv[1], encoding="utf-8"))["stop_flag"]).name)
PY
)
touch "$work/evidence/$stop_name"
check_terminal FINISHED 0 finalize
printf 'PASS normal stop: ACTIVE -> FINISHED, durable archive with cleared live path\n'
