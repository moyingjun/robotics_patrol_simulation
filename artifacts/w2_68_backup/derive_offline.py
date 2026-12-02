"""Derive an isolated candidate launcher without starting any processes."""
from pathlib import Path
import sys


def replace_one(source, old, new, name):
    if source.count(old) != 1:
        raise ValueError(f'{name}: expected exactly one anchor, found {source.count(old)}')
    return source.replace(old, new, 1)


def derive(source):
    source = source.replace('\r\n', '\n')
    source = replace_one(source, '''if [ "${W26723_OBSTACLE_INTEGRATION:-0}" = 1 ]; then
    workstream="$artifacts/w2_67_23/workstreams/03_dynamic_obstacle"
    gateway_script="$workstream/fix/host/autonomy_gateway.py"
    export W26723_OBSTACLE_AGENT="$workstream/fix/host/c6_obstacle_agent.py"
    candidate="$workstream/runtime"
fi
''', '''# No external override may switch the gateway or enable the obstacle agent.
unset W26723_OBSTACLE_INTEGRATION W26723_OBSTACLE_AGENT W26725_SOURCE_ROOT PYTHONPATH W26717B_JOY_BRIDGE
export W26725_SOURCE_ROOT="$(cd -- "$artifacts/.." && pwd)"
''', 'external gateway override')
    source = replace_one(source, 'exec python3 -B "$1/stage.py" "$2" "$3"',
                         'exec python3 -B "$1/w267_17_b_stage.py" "$2" "$3"', 'stage')
    source = replace_one(source, '"$artifacts/w2_67_21/host" "$rid" "$dest"',
                         '"$artifacts/w2_67_25/host" "$rid" "$dest"', 'stage host')
    source = replace_one(source, 'gateway_script="$candidate/host/autonomy_gateway.py"',
                         'gateway_script="$artifacts/w2_67_25/host/gateway_candidate.py"', 'gateway')
    source = replace_one(source, 'stop_flag=${W26717B_STOP_FLAG:-/tmp/w267_22_stop}',
                         'stop_flag="$candidate/evidence/stop"\nmkdir -p "$candidate/evidence"', 'stop flag')
    return source


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit('usage: python derive_offline.py <upstream launcher>')
    data = derive(Path(sys.argv[1]).read_text(encoding='utf-8'))
    out = Path(__file__).parent / 'artifacts/w2_67_22/run_integrated.sh'
    try:
        with out.open('x', encoding='utf-8', newline='\n') as stream:
            stream.write(data)
    except FileExistsError:
        raise SystemExit(f'Existing candidate kept: {out}') from None
    print('Isolated candidate output:', out)
