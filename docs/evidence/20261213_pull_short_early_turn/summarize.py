#!/usr/bin/env python3
"""Summary of the 2026-12-13 pull-short / early-turn replays (run.sh): per carton the outcome, the detach profile used,
the merged segment's turn, motion time, and for failures every rejected profile with its reason (short).
Usage: PYTHONPATH=src python summarize.py [output root] > summary.txt (also writes summary.json next to this file)."""
import json
import re
import sys
from pathlib import Path

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else 'outputs/pull-short-early-turn-20261213')
OUT = Path(__file__).resolve().parent/'summary.json'


def short(text, n=260):
    text = str(text).replace('\\"', '"')
    m = re.search(r'"pair": \["([^"]+)", "([^"]+)"\]', text)
    pair = f' [{m.group(1)[-28:]} vs {m.group(2)[-28:]}]' if m else ''
    f = re.search(r'"fraction": ([0-9.]+)', text)
    return text[:n]+pair+(f' @{float(f.group(1)):.2f}' if f else '')


def profiles_of(reason):
    out = []
    for m in re.finditer(r'"profile": "([A-Z_0-9]+)", "reason": "((?:[^"\\]|\\.)*)', str(reason)):
        out.append(dict(profile=m.group(1), reason=short(m.group(2), 200)))
    return out


def plan_info(d):
    f = d/'complete-plan.json'
    if not f.exists():
        return {}
    p = json.loads(f.read_text())['plan']
    for s in p['segments']:
        ev = s['package']['evidence']
        if 'detach_profile' in ev:
            lm = ev['planner'].get('loaded_motion') or {}
            turn = lm.get('turn') or {}
            return dict(profile=ev['detach_profile'], rejected=[dict(profile=x['profile'], reason=short(x['reason'], 200))
                                                              for x in ev.get('rejected_detach_profiles') or []],
                        turn={k: turn.get(k) for k in ('back_m', 'tail_m', 'straight_m', 'turn_tcp_further_out_m', 'turn_angle_deg')
                              if turn.get(k) is not None},
                        joined_at_rest=lm.get('joined_at_rest'),
                        tries=[{k: v for k, v in t.items() if k in ('back_m', 'tail_m', 'conclusion', 'screen', 'failure')}
                               for t in lm.get('tries') or []],
                        pull=(lm.get('detach_pull_extent') or {}).get('extent_m'),
                        pull_rule=(lm.get('detach_pull_extent') or {}).get('rule'))
    return {}


rows = []
for batch in sorted(p for p in ROOT.glob("*/*/batch") if (p/"batch-feasibility.json").exists()):
    b = json.loads((batch/'batch-feasibility.json').read_text())
    for c in b['cartons']:
        d = batch/f"carton-{c['carton']}"
        row = dict(run=str(batch.parent.relative_to(ROOT)), carton=c['carton'], det=c.get('detection_index'), outcome=c['outcome'],
                   planning_s=round(c.get('planning_s') or 0, 1), motion_s=round(sum((c.get('segments_s') or {}).values()), 1),
                   segments_s={k: round(v, 2) for k, v in (c.get('segments_s') or {}).items()})
        row.update(plan_info(d))
        f = d/'planning-failures.json'
        if f.exists():
            row['failures'] = [dict(target=t['target'][-9:], reason=short(t['reason'], 160), profiles=profiles_of(t['reason']))
                               for t in json.loads(f.read_text())]
        rows.append(row)
        print(f"{row['run']:22s} carton {row['carton']} det {row['det']} {row['outcome']:10s} planning {row['planning_s']} s motion {row['motion_s']} s"
              + (f" profile {row.get('profile')} pull {row.get('pull')} turn {row.get('turn')} at_rest {row.get('joined_at_rest')}" if row.get('profile') else ''))
        for x in row.get('rejected', []):
            print('    rejected', x['profile'], x['reason'][:220])
        for t in row.get('tries', []):
            print('    turn try', t)
        for fl in row.get('failures', []):
            print('    failed', fl['target'], fl['reason'][:200])
            for x in fl['profiles']:
                print('       ', x['profile'], x['reason'][:220])
OUT.write_text(json.dumps(rows, ensure_ascii=False, indent=1, default=str)+'\n')
