"""Exercise the launcher's real pidfd cleanup against disposable Linux children."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import uuid


def main():
    launcher = Path(__file__).parent / 'artifacts/w2_67_22/run_integrated.sh'
    source = launcher.read_text(encoding='utf-8')
    start = source.index('kill_scoped_survivors(){')
    end = source.index('\non_signal(){', start)
    code = source[start:end]
    token = 'pidfd_test_' + uuid.uuid4().hex
    with subprocess.Popen(['sleep', '30'], env={**os.environ, 'W260_RUN_TOKEN': token},
                          start_new_session=True) as owned:
        with subprocess.Popen(['sleep', '30'], env={**os.environ, 'W260_RUN_TOKEN': token + '_other'},
                              start_new_session=True) as other:
            try:
                subprocess.run(['bash', '-c', code + '\nrid=$1\nkill_scoped_survivors',
                                'pidfd-test', token], check=True, timeout=8)
                assert owned.wait(timeout=3) == -signal.SIGKILL
                assert other.poll() is None
            finally:
                for child in (owned, other):
                    if child.poll() is None:
                        child.terminate()
    print('PASS Linux pidfd terminates only the exact run token')


if __name__ == '__main__':
    sys.exit(main())
