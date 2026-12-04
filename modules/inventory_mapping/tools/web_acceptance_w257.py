#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 — real-browser acceptance of the console (Chrome CDP, no Playwright).

Opens http://127.0.0.1:8807/ and asserts what the page actually renders after the
three real runs:
  * scenario picker offers SCN-A/B/C/D;
  * the inventory panel shows the newest run's 16 slots with real states;
  * the run-history modal lists the three runs and, for each, shows the anomaly
    rows / counts the console computed from the run's own files;
  * zero JS errors, all <img> decoded.

Writes report.json + PNG screenshots into modules/inventory_mapping/report_assets/.
Exit 1 on any failed assertion.  It only reads the console; it starts nothing.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
ROOT = W257.parents[1]
sys.path.insert(0, str(ROOT / 'modules/w2_48_web_patrol_closure/tools'))
from cdp_check import CDP  # noqa: E402

EXPECT = {
    'SCN-B': {'anomaly_terms': ['BIN-103', 'A1-L1-C2', 'A1-L2-C2'],
              'counts': {'OCCUPIED': 10, 'EMPTY': 6, 'UNKNOWN': 0}},
    'SCN-C': {'anomaly_terms': ['BIN-109', 'B2-L1-C1'],
              'counts': {'OCCUPIED': 9, 'EMPTY': 7, 'UNKNOWN': 0}},
    'SCN-D': {'anomaly_terms': [],
              'counts': {'OCCUPIED': 8, 'EMPTY': 6, 'UNKNOWN': 2}},
}

PROBE_PAGE = r"""(() => {
  const txt = (el) => el ? el.textContent.replace(/\s+/g, ' ').trim() : '';
  const counts = [...document.querySelectorAll('#inv-counts .count, #inv-counts > *')]
      .map(e => txt(e));
  const slots = [...document.querySelectorAll('#inv-slots .slot')].map(s => ({
    id: txt(s.querySelector('.slot-id') || s.querySelector('b') || s),
    state: (s.dataset.state || '') || txt(s.querySelector('.chip, .slot-state')),
    text: txt(s).slice(0, 220),
  }));
  const anomalies = [...document.querySelectorAll('#inv-anomalies .anomaly, #inv-anomalies > div')]
      .map(e => txt(e));
  return {
    title: document.title,
    scenario_options: [...document.querySelectorAll('#scenario option')]
        .map(o => (o.value || '') + '|' + txt(o)),
    inventory_counts_text: counts,
    slots,
    anomalies,
    anomaly_ok_text: txt(document.querySelector('#inv-anomalies .anomaly-ok')),
    last_run: txt(document.getElementById('last-run') || document.body).slice(0, 800),
    run_select_options: [...document.querySelectorAll('#run-select option')]
        .map(o => (o.value || '') + '|' + txt(o)),
    imgs: [...document.images].map(im => ({src: im.src.split('/').pop(),
                                           nw: im.naturalWidth, nh: im.naturalHeight})),
    js_errors_seen_by_page: (window.__errs || []).length,
  };
})()"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--url', default='http://127.0.0.1:8807/')
    ap.add_argument('--out', default=str(W257 / 'report_assets'))
    ap.add_argument('--port', type=int, default=9333)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    results = []

    def check(name, ok, detail=''):
        results.append({'id': name, 'ok': bool(ok), 'detail': detail})
        print(f"[{'PASS' if ok else 'FAIL'}] {name} {str(detail)[:400]}")

    c = CDP(port=args.port)
    if not c.start():
        raise SystemExit('chrome did not expose CDP')
    c.connect()
    try:
        c.goto(args.url, wait=8.0)
        c.eval("window.__errs=[];window.addEventListener('error',e=>__errs.push(String(e.message)))")
        c.drain(2.0)
        page = c.eval(PROBE_PAGE)
        check('page title', 'W2.57' in (page.get('title') or ''), page.get('title'))
        opts = page.get('scenario_options') or []
        check('scenario picker has SCN-A..D',
              all(any(o.startswith(s + '|') for o in opts)
                  for s in ('SCN-A', 'SCN-B', 'SCN-C', 'SCN-D')), opts)
        check('inventory shows 16 slots', len(page.get('slots') or []) == 16,
              len(page.get('slots') or []))
        imgs = page.get('imgs') or []
        map_img = [i for i in imgs if 'map.png' in i['src'] or i['src'].endswith('.png')]
        check('map <img> decoded', all(i['nw'] > 0 for i in map_img), map_img)
        c.screenshot(out / 'console_w257_latest_run.png')

        # ---- run history: select each of the three runs -------------------
        history = c.eval(r"""(async () => {
          const r = await fetch('/api/runs'); return await r.json();
        })()""")
        runs = [r for r in history.get('runs', []) if r.get('scenario') in EXPECT]
        by_scn = {}
        for r in runs:
            by_scn.setdefault(r['scenario'], r)
        check('history has SCN-B/C/D runs',
              all(s in by_scn for s in EXPECT), sorted(by_scn))

        open_modal = r"""(async () => {
          document.getElementById('btn-last').click();
          await new Promise(r => setTimeout(r, 2500));
          return [...document.querySelectorAll('#run-select option')]
              .map(o => (o.value || '') + '|' + (o.textContent || '').trim());
        })()"""
        opts_run = c.eval(open_modal) or []
        check('run modal lists runs from disk', len(opts_run) >= 3, len(opts_run))

        seen = {}
        for scn, exp in EXPECT.items():
            rid = (by_scn.get(scn) or {}).get('id')
            if not rid:
                check(f'{scn} run present', False)
                continue
            # <option value> is the row index in /api/runs order; pick by run id.
            idx = next((o.split('|')[0] for o in opts_run if rid in o), None)
            if idx is None:
                check(f'{scn} option present', False, rid)
                continue
            detail = c.eval(r"""(async (idx) => {
              const sel = document.getElementById('run-select');
              sel.value = idx;
              sel.dispatchEvent(new Event('change'));
              await new Promise(r => setTimeout(r, 2500));
              const txt = (e) => e ? e.textContent.replace(/\s+/g, ' ').trim() : '';
              return {text: txt(document.getElementById('run-detail')).slice(0, 5000)};
            })(""" + json.dumps(idx) + ')')
            body = (detail or {}).get('text') or ''
            seen[scn] = body
            check(f'{scn} detail shows scenario', scn in body, body[:160])
            check(f'{scn} detail shows anomaly terms',
                  all(t in body for t in exp['anomaly_terms']),
                  [t for t in exp['anomaly_terms'] if t not in body])
            check(f'{scn} detail shows counts',
                  f"{exp['counts']['OCCUPIED']}" in body
                  and f"{exp['counts']['UNKNOWN']}" in body, exp['counts'])
            c.screenshot(out / f'console_w257_run_{scn}.png')

        c.drain(2.0)
        errs = list(c.errors)
        check('no JS errors', not errs, errs[:5])

        report = {'schema': 'w257.browser_acceptance.v1', 'url': args.url,
                  'page': page, 'run_detail_text': seen, 'results': results,
                  'failures': [r['id'] for r in results if not r['ok']],
                  'js_errors': errs, 'console': c.console[-40:]}
        (out / 'browser_acceptance.json').write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
        print(f'-> {len(report["failures"])} failure(s); screenshots in {out}')
        return 0 if not report['failures'] else 1
    finally:
        c.close()


if __name__ == '__main__':
    raise SystemExit(main())
