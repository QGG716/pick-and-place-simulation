"""Summary table of the 2026-12-10 face runs (layer by layer and top-down) for the evidence README."""
import glob
import json
import re
import sys
from pathlib import Path

ROOT = Path(sys.argv[1])
sys.path.insert(0, str(ROOT / 'tools')); sys.path.insert(0, str(ROOT / 'src'))
import view_face_layers_in_sim as fl  # noqa: E402

out = {}
for key in ('new20', 'newfull20'):
    try:
        run = fl.load_run(key)
    except SystemExit as e:
        print(key, e); continue
    rows = []
    for spec in sorted(run['stack'], key=lambda s: (-s['layer'], s['column'])):
        status, short, detail, named = fl.carton_status(run, spec)
        got = run['rows'].get(spec['id'])
        how = ''
        secs = None
        if got and got[0].get('result') == 'UNLOADED':
            a = next(x for x in got[0]['attempts'] if x.get('success'))
            how = fl.success_how(got[1], spec['id'], a)['line']; secs = a.get('motion_s')
        rows.append(dict(id=spec['id'], layer=spec['layer'], column=spec['column'], status=status, label=short.replace('\n', ' '),
                         detail=detail, how=how, motion_s=secs,
                         attempts=[(a['plan'], a['grip'], a['success'], a['seconds']) for a in (got[0].get('attempts') or [])] if got else []))
    out[key] = rows
    counts = {}
    for r in rows: counts[r['status']] = counts.get(r['status'], 0) + 1
    print('==', key, run['title'], counts)
    for L in range(11, 0, -1):
        cells = [r for r in rows if r['layer'] == L]
        if not cells: continue
        print(f'L{L:02d}', ' | '.join(f"C{r['column']} {r['label']}" for r in cells))
    for r in rows:
        if r['status'] in ('TRANSVERSE', 'LONGITUDINAL'):
            print('   ', r['id'], r['status'], r['label'], r['how'], r['motion_s'])
(Path(sys.argv[2])).write_text(json.dumps(out, ensure_ascii=False, indent=1))
