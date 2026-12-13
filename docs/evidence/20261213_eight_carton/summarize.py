#!/usr/bin/env python3
"""Per carton of the offline runs (tools/batch_feasibility.py outputs): outcome, grip face, sealing cups, long side, holding
record, motion time, detach profile, release point. Usage: summarize.py <run dir>... (each with batch/batch-feasibility.json)"""
import glob, json, os, sys

rows = []
for run in sys.argv[1:]:
    b = json.load(open(f'{run}/batch/batch-feasibility.json'))
    for c in b['cartons']:
        k_dir = f"{run}/batch/carton-{c['carton']}"; row = dict(run=os.path.relpath(run), k=c['carton'], outcome=c['outcome'],
                                                                 target=(c.get('target') or '').split('-carton-')[-1],
                                                                 planning_s=round(c.get('planning_s') or 0, 1))
        p = f'{k_dir}/complete-plan.json'
        if c['outcome'] == 'PLAN_READY' and os.path.exists(p):
            plan = json.load(open(p))['plan']; target = plan['binding']['physical_cycle']['target']['id']
            cand = next(x for x in json.load(open(f'{k_dir}/{target}-candidates.json')) if x['index'] == plan['candidate_index'])
            top = (cand.get('contact_search') or {}).get('top_contact') or {}
            hold = cand.get('holding_capacity') or {}
            seg = c.get('segments_s') or {}
            grip_top = top.get('grip') == 'TOP_FACE'; top = top if grip_top else {}
            row.update(grip='TOP' if grip_top else 'FRONT', candidate=plan['candidate_index'],
                       cups=len(cand['active_ids']), long_side=top.get('long_side_toward'),
                       tcp_from_j1_m=round((top.get('placement') or {}).get('tcp_from_j1_axis_m', float('nan')), 3) if top else None,
                       holding=dict(result=hold.get('result') or hold.get('status'), margin=hold.get('margin') or hold.get('worst_margin')),
                       motion_s=round(sum(seg.values()), 2), segments_s=seg,
                       release_point_m=c.get('release_point_m'))
            row['detach_profile'] = next(((s.get('package') or {}).get('evidence') or {}).get('detach_profile')
                                         for s in plan['segments'] if ((s.get('package') or {}).get('evidence') or {}).get('detach_profile'))
        else:
            err = c.get('error') or ''
            row['error'] = err[:300]
        rows.append(row); print(json.dumps(row, ensure_ascii=False))
json.dump(rows, open(os.environ.get('OUT', '/dev/null'), 'w'), ensure_ascii=False, indent=1)
