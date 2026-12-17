"""Release points screened with and without transfer_line_coarse_check on the same frame: the same points pass / fail, the same
point and path are selected. Usage: compare_coarse.py WITH_COARSE_REPLAY FULL_REPLAY"""
import json
import sys
from pathlib import Path

import numpy as np


def plan_of(folder):
    f = Path(folder) / 'complete-plan-NOT-EXECUTABLE.json'
    return json.loads(f.read_text())['plan']


def find(node, key):
    if isinstance(node, dict):
        if key in node and isinstance(node[key], dict) and isinstance(node[key].get('screened'), list): return node[key]
        node = list(node.values())
    if isinstance(node, list):
        for x in node:
            hit = find(x, key)
            if hit is not None: return hit
    return None


def rows(folder):
    region = find(plan_of(folder), 'release_region'); out = {}
    for r in region['screened']:
        line = (r.get('screen') or {}).get('transfer_line')
        out[r['order']] = dict(result=r.get('result'), reason=str(r.get('reason'))[:90], line=line, coarse=(r.get('screen') or {}).get('transfer_line_coarse'))
    return out


a, b = rows(sys.argv[1]), rows(sys.argv[2])
print('points', len(a), len(b), 'same orders', set(a) == set(b))
hits = [k for k in a if isinstance(a[k]['coarse'], dict)]; passed = [k for k in a if a[k]['coarse'] == 'PASS']
print('rejected by the coarse samples', len(hits), '; passed them and went on to the full check', len(passed))
print('different result', [(k, a[k]['result'], b[k]['result']) for k in sorted(set(a) & set(b)) if a[k]['result'] != b[k]['result']])
pairs = [(k, a[k]['coarse'].get('pair'), (b[k]['line'] or {}).get('pair')) for k in hits if isinstance(b.get(k, {}).get('line'), dict)]
print('same colliding pair', sum(x == y for _, x, y in pairs), 'of', len(pairs)); print([p for p in pairs if p[1] != p[2]][:4])
for s, t in zip(plan_of(sys.argv[1])['segments'], plan_of(sys.argv[2])['segments']):
    print(s.get('stage'), 'send s', s['package']['prepared'].get('send_duration_s'), t['package']['prepared'].get('send_duration_s'))
