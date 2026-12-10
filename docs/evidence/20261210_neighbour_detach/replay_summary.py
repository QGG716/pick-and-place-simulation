#!/usr/bin/env python3
"""Offline batch replays, same rebuilt scenes (rest_seam), before = rest_seam variant (dev20), after = neighbour_detach
variant (dev21): per frame the first-layer queue, cartons planned in the same frame, each unplanned target's reason, and
the record-only findings of payload_neighbour_contact (at-rest overlaps allowed, detach re-check without the permission).
Usage: replay_summary.py BEFORE_DIR AFTER_DIR SUMMARY.json"""
import json, sys
from pathlib import Path

before, after, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])


def failures(folder, d):
    rows = []
    for c in d['cartons']:
        if c['outcome'] == 'PLAN_READY':
            continue
        f = folder / ('carton-%s' % c['carton']) / 'planning-failures.json'
        for e in (json.loads(f.read_text()) if f.exists() else []):
            rows.append(dict(target=e['target'][-9:], reason=e['reason'][:220]))
    return rows


def neighbour_records(folder):
    rows = []
    for p in sorted(folder.glob('carton-*/*payload-rest-check.json')):
        r = json.loads(p.read_text()).get('payload_neighbour_contact')
        if r:
            rows.append(dict(kind='AT_REST', file=str(p.relative_to(folder)),
                             overlaps=[dict(id=o['id'][-24:], mm=round(o['overlap_depth_m'] * 1000, 1)) for o in r['overlaps']]))
    for p in sorted(folder.glob('carton-*/**/*-payload-neighbour-contact.json')):
        r = json.loads(p.read_text())
        rows.append(dict(kind='DETACH_RECHECK', file=str(p.relative_to(folder)), status=r.get('status'), any_contact=r.get('any_contact'),
                         neighbours=[i[-24:] for i in r.get('neighbour_ids') or []],
                         first=[dict(pair=[x[-24:] for x in (c['first'] or {}).get('pair') or []],
                                     mm=None if (c['first'] or {}).get('surface_distance_m') is None else round(c['first']['surface_distance_m'] * 1000, 2))
                                for c in r.get('chunks') or [] if c['first']]))
    return rows


rows = []
for b in sorted(before.glob('*/batch-feasibility.json')):
    fid = b.parent.name; a = after / fid / 'batch-feasibility.json'
    if not a.exists():
        continue
    row = dict(frame=fid)
    for name, path in (('before', b), ('after', a)):
        d = json.loads(path.read_text())
        row[name] = dict(queue=d['queue'], planned=d['batch_size'], stop=d['stop'], unplanned=failures(path.parent, d),
                         planning_s=[round(c['planning_s'], 2) for c in d['cartons']])
    row['neighbour_records'] = neighbour_records(a.parent)
    rows.append(row)
    print(f"{fid}: queue {row['before']['queue']} before {row['before']['planned']}/{len(row['before']['queue'])} "
          f"after {row['after']['planned']}/{len(row['after']['queue'])}")
    for e in row['after']['unplanned']:
        print('    after unplanned', e['target'], e['reason'][:150])
    for r in row['neighbour_records']:
        print('    record', r['kind'], r.get('overlaps') or (r.get('any_contact'), r.get('first')))
tot = lambda key: (sum(r[key]['planned'] for r in rows), sum(len(r[key]['queue']) for r in rows))
print('TOTAL before %d/%d after %d/%d over %d frames' % (*tot('before'), *tot('after'), len(rows)))
out.write_text(json.dumps(dict(frames=rows, total=dict(before=tot('before'), after=tot('after'))), ensure_ascii=False, indent=1))
