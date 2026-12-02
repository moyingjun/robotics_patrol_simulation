"""Run only Windows Python tests; never starts ROS, WSL, or a live stack."""
from pathlib import Path
import os
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
host = ROOT / 'artifacts/w2_67_25/host'
diag = ROOT / 'artifacts/w2_67_21/host/costmap_diagnostics.py'
independent = ROOT.parent / 'w2_67_integration_verify_01/test_independent.py'
suites = [
    [str(ROOT / 'test_derive_offline.py')],
    [str(ROOT / 'test_gateway_binding.py')],
    [str(ROOT / 'test_admission_integration.py')],
    [str(ROOT / 'test_lock_identity.py')],
    [str(ROOT / 'test_stage_cleanup.py')],
    [str(independent), '--readiness', str(host / 'readiness.py'),
     '--support-dir', str(host), '--diagnostics', str(diag), '-v'],
]
env = os.environ.copy()
env['PYTHONDONTWRITEBYTECODE'] = '1'
results = []
chunks = []
for suite in suites:
    result = subprocess.run([sys.executable, '-B', *suite], cwd=ROOT, env=env,
                            capture_output=True, text=True, encoding='utf8', errors='replace')
    chunks.append(f'=== {Path(suite[0]).name} exit={result.returncode} ===\n'
                  + result.stdout + result.stderr + '\n')
    results.append(result.returncode)
    print(f'{Path(suite[0]).name}: exit={result.returncode}', flush=True)
(ROOT / 'OFFLINE_TESTS.log').write_text(''.join(chunks), encoding='utf8')
raise SystemExit(int(any(results)))
