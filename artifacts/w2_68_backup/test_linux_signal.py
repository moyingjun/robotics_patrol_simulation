"""Run one real stack-only acceptance and signal its exact launcher PID."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from time import monotonic, sleep

ROOT = Path(__file__).resolve().parent
WORK = ROOT / 'artifacts/w2_67_22'
CURRENT = WORK / 'evidence/current_run.json'


def read_current():
    try:
        return json.loads(CURRENT.read_text(encoding='utf-8'))
    except FileNotFoundError:
        return {}


def main(name):
    sig = {'INT': signal.SIGINT, 'TERM': signal.SIGTERM}[name]
    previous = read_current().get('run_id')
    with subprocess.Popen(['bash', str(WORK / 'run_integrated.sh')], cwd=ROOT,
                          start_new_session=True, env=os.environ.copy()) as launcher:
        try:
            deadline = monotonic() + 170
            while monotonic() < deadline and launcher.poll() is None:
                record = read_current()
                if record.get('run_id') != previous and record.get('state') == 'ACTIVE':
                    break
                sleep(0.5)
            else:
                raise RuntimeError('Launcher did not reach ACTIVE')
            launcher.send_signal(sig)
            assert launcher.wait(timeout=180) == 128 + sig
            final = read_current()
            assert final['run_id'] == record['run_id'] and final['state'] == 'FAILED'
            assert final['live'] is None and final['exit_code'] == 128 + sig
            dest = Path(final['dest'])
            cleanup = json.loads((dest / 'cleanup.json').read_text(encoding='utf-8'))
            stop = json.loads((dest / 'control/cancel_result.json').read_text(encoding='utf-8'))
            assert cleanup['lock_released_and_reacquired'] and cleanup['remaining_token_pids'] == []
            assert stop['phase'] == 'STOPPED_SETTLED' and stop['ok'] is True
            print(f'PASS SIG{name}: {final["run_id"]}, STOPPED_SETTLED and no scoped survivors')
        finally:
            if launcher.poll() is None:
                launcher.terminate()


if __name__ == '__main__':
    main(sys.argv[1])
