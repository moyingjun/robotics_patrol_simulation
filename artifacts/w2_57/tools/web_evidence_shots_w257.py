#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 — second browser pass: scroll each run's detail to the anomaly / GT
section and screenshot it (the evidence the report cites).  Read-only."""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
ROOT = W257.parents[1]
sys.path.insert(0, str(ROOT / 'artifacts/w2_48_web_patrol_closure/tools'))
from cdp_check import CDP  # noqa: E402

OUT = W257 / 'report_assets'
RUNS = {'SCN-B': 'w257_20261121_191646_web38cd',
        'SCN-C': 'w257_20261121_192244_webaaca',
        'SCN-D': 'w257_20261121_192841_web1be2'}


def main():
    c = CDP(port=9334)
    if not c.start():
        raise SystemExit('chrome did not expose CDP')
    c.connect()
    try:
        c.goto('http://127.0.0.1:8807/', wait=8.0)
        c.eval("document.getElementById('btn-last').click()")
        time.sleep(3)
        opts = c.eval("""[...document.querySelectorAll('#run-select option')]
                         .map(o => (o.value||'') + '|' + (o.textContent||''))""") or []
        for scn, rid in RUNS.items():
            idx = next((o.split('|')[0] for o in opts if rid in o), None)
            if idx is None:
                print('missing', scn, rid)
                continue
            c.eval("""(async (idx) => {
                const sel = document.getElementById('run-select');
                sel.value = idx; sel.dispatchEvent(new Event('change'));
                await new Promise(r => setTimeout(r, 2500));
                const d = document.getElementById('run-detail');
                const h = [...d.querySelectorAll('h3')].find(e => e.textContent.includes('异常'));
                const body = d.querySelector('.modal-body') || d;
                d.scrollTop = Math.max(0, h.offsetTop - 40);
                const w = d.closest('.modal-body'); if (w) w.scrollTop = Math.max(0, h.offsetTop - 40);
                return true;
            })(""" + json.dumps(idx) + ')')
            time.sleep(1.0)
            c.screenshot(OUT / f'console_w257_anomaly_{scn}.png')
            print('shot', scn)
        c.drain(1.5)
        (OUT / 'browser_second_pass.json').write_text(json.dumps(
            {'ok': True, 'js_errors': c.errors, 'shots':
             sorted(p.name for p in OUT.glob('console_w257_anomaly_*.png'))},
            ensure_ascii=False, indent=2), encoding='utf-8')
        return 0
    finally:
        c.close()


if __name__ == '__main__':
    raise SystemExit(main())
