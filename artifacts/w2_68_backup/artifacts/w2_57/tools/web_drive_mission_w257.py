#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 — start a real patrol from the console UI in a real browser (CDP).

Selects the scenario in the page's picker, clicks 启动, waits for the mission to
finish by polling /api/state, and screenshots the live page mid-run and at the
end.  The mission itself is the normal launcher (Gazebo + Nav2 + vision + GT);
this script only presses the button a human would press.

Usage: python tools/web_drive_mission_w257.py --scenario SCN-D --out report_assets
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
ROOT = W257.parents[1]
sys.path.insert(0, str(ROOT / 'artifacts/w2_48_web_patrol_closure/tools'))
from cdp_check import CDP  # noqa: E402

BASE = 'http://127.0.0.1:8807'


def state():
    return json.loads(urllib.request.urlopen(BASE + '/api/state', timeout=5).read())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', default='SCN-D')
    ap.add_argument('--out', default=str(W257 / 'report_assets'))
    ap.add_argument('--port', type=int, default=9335)
    ap.add_argument('--timeout-s', type=int, default=700)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    scn = args.scenario.upper()

    c = CDP(port=args.port)
    if not c.start():
        raise SystemExit('chrome did not expose CDP')
    c.connect()
    result = {'scenario': scn, 'ok': False}
    try:
        c.goto(BASE + '/', wait=8.0)
        r = c.eval(r"""(async (scn) => {
          const sel = document.getElementById('scenario');
          sel.value = scn; sel.dispatchEvent(new Event('change'));
          await new Promise(r => setTimeout(r, 300));
          const btn = document.getElementById('btn-start');
          const label = btn.textContent.trim();
          btn.click();
          await new Promise(r => setTimeout(r, 4000));
          const notice = document.getElementById('notice');
          return {label, notice: notice ? notice.textContent.trim().slice(0, 200) : null,
                  disabled: btn.disabled,
                  status: document.getElementById('st-mission')?.textContent.trim()};
        })(""" + json.dumps(scn) + ')')
        result['ui'] = r
        print('UI:', json.dumps(r, ensure_ascii=False))
        t0 = time.time()
        mid_shot = False
        last = {}
        while time.time() - t0 < args.timeout_s:
            s = state()
            run = s.get('run') or {}
            mis = s.get('mission') or {}
            last = {'phase': run.get('phase'), 'run_id': run.get('id'),
                    'mission': mis.get('state'), 'obs': mis.get('obs_done'),
                    'active': run.get('active'), 'rc': run.get('returncode')}
            print(f"{int(time.time()-t0):4d}s {last}")
            if not mid_shot and mis.get('obs_done', 0) >= 2:
                c.eval("window.scrollTo(0,0)")
                c.screenshot(out / f'console_w257_live_{scn}.png')
                mid_shot = True
            if run.get('id') and not run.get('active') and run.get('returncode') is not None:
                break
            time.sleep(20)
        time.sleep(3)
        c.eval("document.getElementById('btn-last').click()")
        time.sleep(3)
        c.screenshot(out / f'console_w257_after_{scn}.png')
        result.update({'ok': last.get('mission') == 'COMPLETED', 'last': last,
                       'js_errors': c.errors, 'midrun_shot': mid_shot})
    finally:
        c.close()
    (out / f'browser_drive_{scn}.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print('->', result.get('ok'), last.get('run_id'))
    return 0 if result.get('ok') else 1


if __name__ == '__main__':
    raise SystemExit(main())
