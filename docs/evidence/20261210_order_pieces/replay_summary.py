#!/usr/bin/env python3
"""Offline batch replays, same rebuilt scenes (rest_seam), before = neighbour_detach variant, after = order_pieces
variant (both dev21): per frame the first-layer queue, the cartons planned in the same frame, each unplanned target's
reason, whether a plan's approach went through a via (none expected: approach_via_point stays off) and the taken
cartons' seam pieces removed from the predicted scene.
Usage: replay_summary.py BEFORE_DIR AFTER_DIR SUMMARY.json"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src'))
from unloading_sim.workbench import plan_record  # noqa: E402

before, after, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])


def unplanned(folder, d):
    rows = []
    for c in d['cartons']:
        if c['outcome'] == 'PLAN_READY':
            continue
        f = folder / ('carton-%s' % c['carton']) / 'planning-failures.json'
        for e in (json.loads(f.read_text()) if f.exists() else []):
            rows.append(dict(target=e['target'][-9:], reason=e['reason'][:220]))
    return rows


def plans(folder, d):
    rows = []
    for c in d['cartons']:
        if c['outcome'] != 'PLAN_READY':
            continue
        p = folder / ('carton-%s' % c['carton']) / 'complete-plan.json'
        plan = plan_record.load(p)
        approach = next(s for s in plan['segments'] if s['stage'] == 'approach')
        via = ((approach['package'].get('evidence') or {}).get('planner') or {}).get('approach_via')
        row = dict(carton=c['carton'], detection_index=c['detection_index'], planning_s=round(c['planning_s'], 2),
                   approach_via=None)
        if via:
            q0 = plan['q_start']; vq = via.get('via') or via.get('q_via') or (via.get('points') or [None])[0]
            row['approach_via'] = dict(keys=sorted(via)[:12], **({} if vq is None else dict(
                via_deg=[round(math.degrees(x), 2) for x in vq], back_tilt_deg=round(math.degrees(vq[1] - q0[1]), 2))))
        removed = ((c.get('predicted_scene') or {}).get('taken_carton_pieces') or {}).get('removed') or []
        if removed:
            row['taken_pieces_removed'] = [dict(id=r['id'], taken=r['taken_carton'][-9:], mm=round(1000 * r['distance_m'], 1)) for r in removed]
        rows.append(row)
    return rows


rows = []
for a in sorted(after.glob('*/batch-feasibility.json')):
    fid = a.parent.name; b = before / fid / 'batch-feasibility.json'
    row = dict(frame=fid)
    for name, path in (('before', b), ('after', a)):
        if not path.exists():
            row[name] = None; continue
        d = json.loads(path.read_text())
        row[name] = dict(queue=d['queue'], planned=d['batch_size'], stop=d['stop'], unplanned=unplanned(path.parent, d),
                         plans=plans(path.parent, d), order_rule=(d['order']['layers'][0].get('middle_rule') or {}).get('rule'))
    rows.append(row)
    bp = row['before']; ap = row['after']
    print(f"{fid}: before {bp['queue'] if bp else '-'} {bp['planned'] if bp else '-'}  after {ap['queue']} {ap['planned']}/{len(ap['queue'])} "
          f"({ap['order_rule']})")
    for p in ap['plans']:
        if p['approach_via'] or p.get('taken_pieces_removed'):
            print('    plan', p['carton'], p['detection_index'], 'via', (p['approach_via'] or {}).get('back_tilt_deg'), 'pieces',
                  [x['id'][-22:] for x in p.get('taken_pieces_removed') or []])
    for e in ap['unplanned']:
        print('    unplanned', e['target'], e['reason'][:160])
tot = lambda key: (sum(r[key]['planned'] for r in rows if r[key]), sum(len(r[key]['queue']) for r in rows if r[key]))
print('TOTAL before %d/%d after %d/%d over %d frames' % (*tot('before'), *tot('after'), len(rows)))
out.write_text(json.dumps(dict(frames=rows, total=dict(before=tot('before'), after=tot('after'))), ensure_ascii=False, indent=1))
