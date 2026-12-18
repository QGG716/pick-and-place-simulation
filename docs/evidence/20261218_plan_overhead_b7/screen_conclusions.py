#!/usr/bin/env python3
"""B7 statistics (read only, offline diagnostic, enters no configuration): for every screened candidate of the replays
(ROOT/LABEL/<frame>/carton-k/<target>-<index>/endpoint-precheck.json) its screen conclusion, grouped as
  IK_NOT_FOUND      no IK solution at the approach pose (65 seeds, 0 solutions)
  SELF              an endpoint state fails on a robot / tool / carried-carton pair only (scene-independent)
  WORLD             an endpoint state fails on a pair with a scene object
  GATE              every IK branch removed by a posture gate (upper arm / arm facing)
  PATH              the endpoints pass, the approach line and every via fail
  CLEAR             passed the screen
  STOPPED           the screen stopped after the posture gates (not concluded: not needed, cancelled or out of time)
and the screen time per candidate (search.screen_candidate spans of timing-events.json, ECO65_TIMING=1 replays), so
that a map rejecting only provably infeasible poses (IK_NOT_FOUND and SELF, which do not depend on the scene) can be
priced.

    python3 screen_conclusions.py ROOT LABEL [LABEL ...] [--json OUT]
"""
import argparse
import collections
import json
from pathlib import Path

ROBOT_PREFIXES = ('link_', 'base_link', 'part_', 'eco65_', 'flange', 'tool')


def robotish(name, box_ids):
    return str(name).startswith(ROBOT_PREFIXES) or name in box_ids


def classify(record, box_ids):
    if not record:
        return 'STOPPED', 'empty record (screen not started before it was stopped)'
    stages = {}
    for e in record:
        if isinstance(e, dict) and e.get('stage'):
            stages.setdefault(e['stage'], []).append(e)
    for stage in ('approach', 'contact', 'detach'):
        for e in stages.get(stage, []):
            c = e.get('conclusion') or ''
            if c.startswith('IK_NOT_FOUND'):
                return 'IK_NOT_FOUND', c
            if e.get('native_valid') is False or (c and c not in ('PASS',)):
                pair = list((e.get('failure') or {}).get('pair') or []) if isinstance(e.get('failure'), dict) else []
                if pair and all(robotish(p, box_ids) for p in pair):
                    return 'SELF', f"{stage}:{'/'.join(pair)}"
                if pair:
                    return 'WORLD', f"{stage}:{'/'.join(pair)}"
                return 'OTHER', f'{stage}:{c}'
    gates = [e for e in record if isinstance(e, dict) and str(e.get('stage', '')).endswith('_gate')]
    if gates and any(e.get('kept') == 0 and e.get('conclusion') == 'GATE_APPLIED' and e.get('removed') for e in gates):
        return 'GATE', 'all branches removed by a gate'
    vias = [e for e in record if isinstance(e, dict) and e.get('stage') in ('approach_via', 'approach_line')]
    if vias and not any(e.get('conclusion') == 'PASS' or e.get('clear') for e in vias):
        return 'PATH', 'approach line and every via rejected'
    if any(isinstance(e, dict) and e.get('conclusion') == 'PASS' for e in record):
        return 'CLEAR', ''
    last = record[-1] if record and isinstance(record[-1], dict) else {}
    if str(last.get('stage', '')).endswith('_gate') and (last.get('kept') or 0) > 0:
        # The record ends after the posture gates with branches left: the screen of this candidate was stopped (an
        # earlier candidate was accepted, the placement cap was reached, the deadline) before any endpoint state.
        return 'STOPPED', 'screen stopped after the posture gates'
    return 'OTHER', (record[-1] or {}).get('conclusion') if record and isinstance(record[-1], dict) else ''


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('root', type=Path)
    ap.add_argument('labels', nargs='+')
    ap.add_argument('--json', type=Path)
    a = ap.parse_args()
    rows = []
    for label in a.labels:
        for carton in sorted((a.root/label).glob('*/carton-*')):
            if '.' in carton.parent.name:     # a replay moved aside (input changed while it ran, or killed)
                continue
            timing = carton/'timing-events.json'
            spans = collections.defaultdict(list)
            if timing.exists():
                for e in json.loads(timing.read_text()).get('events') or []:
                    if e.get('name') == 'search.screen_candidate' and e.get('candidate') is not None:
                        spans[int(e['candidate'])].append(float(e.get('duration_s') or 0.))
            box_ids = set()
            for f in carton.glob('*-candidates.json'):
                box_ids.add(f.name[:-len('-candidates.json')])
            top = {}
            for f in carton.glob('*-top-grip-screening.json'):
                for c in json.loads(f.read_text()).get('candidates') or []:
                    top[c['index']] = c
            for pre in sorted(carton.glob('*/endpoint-precheck.json')):
                try:
                    record = json.loads(pre.read_text())
                except Exception:
                    continue
                if not isinstance(record, list):
                    continue
                folder = pre.parent.name
                index = int(folder.rsplit('-', 1)[1]) if folder.rsplit('-', 1)[-1].isdigit() else None
                kind, detail = classify(record, box_ids)
                # A carton searched twice (the other face after the first face failed: 06e49d08 carton 2) reuses the
                # candidate indices and folder names; its spans cannot be told apart by index, so they are not assigned.
                found = spans.get(index) or []
                rows.append(dict(label=label, frame=carton.parent.name, carton=carton.name, folder=folder, candidate=index,
                                 top_grip=index in top if top else None, kind=kind, detail=detail,
                                 screen_s=found[0] if len(found) == 1 and folder.startswith(tuple(box_ids)) else None,
                                 screen_s_ambiguous=found if len(found) > 1 else None))
    total = collections.Counter(r['kind'] for r in rows)
    time = collections.defaultdict(float)
    for r in rows:
        time[r['kind']] += r['screen_s'] or 0.
    print('kind          n   screen_s (sum of candidate screen spans; lanes run in parallel; spans of a carton searched twice not assigned)')
    for k, n in total.most_common():
        print(f'{k:12s} {n:4d} {time[k]:8.1f}')
    details = collections.Counter((r['kind'], r['detail']) for r in rows if r['kind'] in ('SELF', 'WORLD', 'OTHER'))
    for (k, d), n in details.most_common(25):
        print(f'  {k:6s} {n:3d} {d}')
    if a.json:
        a.json.write_text(json.dumps(dict(schema='eco65_plan_overhead_b7_screen_conclusions_v1', totals=total,
                                          screen_s=time, rows=rows), ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
