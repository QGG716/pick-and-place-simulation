#!/usr/bin/env python3
"""Summary of the offline batch replays (base = the field record's scene with _direct_edge_nolock, new = scene rebuilt with
_rest_seam): per frame the first-layer queue, how many cartons of it planned in the same frame, why the batch stopped and
each failed carton's first reason. Usage: replay_summary.py OUT_DIR SUMMARY.json"""
import json, re, sys
from pathlib import Path

root = Path(sys.argv[1]); rows = []
for b in sorted((root/'base').glob('*/batch-feasibility.json')):
    fid = b.parent.name; n = root/'new'/fid/'batch-feasibility.json'
    if not n.exists(): continue
    row = dict(frame=fid)
    for name, path in (('base', b), ('new', n)):
        d = json.loads(path.read_text())
        first = lambda e: (re.search(r'首项：([^：；]+(?:：[^；]{0,80})?)', e or '') or re.search(r'(\w+Error: .{0,120})', e or '') or [None, ''])[1] if e else ''
        row[name] = dict(queue=d['queue'], planned=d['batch_size'], stop=d['stop'],
                         cartons=[dict(k=c['carton'], outcome=c['outcome'], target=(c.get('target') or '')[-9:],
                                       planning_s=round(c['planning_s'], 2), reason=first(c.get('error')),
                                       approach_s=(c.get('segments_s') or {}).get('approach')) for c in d['cartons']])
    rows.append(row)
    fmt = lambda r: f"{r['planned']}/{len(r['queue'])}"
    print(f"{fid}: queue {row['base']['queue']} base {fmt(row['base'])} {row['base']['stop']:<40} new {fmt(row['new'])} {row['new']['stop']}")
    for name in ('base', 'new'):
        for c in row[name]['cartons']:
            if c['outcome'] != 'PLAN_READY': print(f"    {name} k={c['k']} {c['reason'][:150]}")
tot = lambda key: (sum(r[key]['planned'] for r in rows), sum(len(r[key]['queue']) for r in rows))
print('TOTAL base %d/%d new %d/%d over %d frames' % (*tot('base'), *tot('new'), len(rows)))
Path(sys.argv[2]).write_text(json.dumps(dict(frames=rows, total=dict(base=tot('base'), new=tot('new'))), ensure_ascii=False, indent=1))
