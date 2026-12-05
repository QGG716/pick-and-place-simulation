"""Round 2 2.4: waits and pool starts of the pseudo-batch runs, per record-worker mode.
Usage: summarize_2_4.py ROOT --output OUT.json   (ROOT/<mode>/<frame>/batch-feasibility.json)"""
import argparse, json, statistics
from pathlib import Path
ap = argparse.ArgumentParser(); ap.add_argument('root'); ap.add_argument('--output', required=True); a = ap.parse_args()
out = {}
for mode in sorted(p.name for p in Path(a.root).iterdir() if p.is_dir()):
    rows = []
    for f in sorted((Path(a.root) / mode).glob('*/batch-feasibility.json')):
        j = json.loads(f.read_text()); s = j.get('scheduling_spans') or {}
        rows.append(dict(frame=f.parent.name, plans=len(j['cartons']), planned=sum(c['outcome'] == 'PLAN_READY' for c in j['cartons']),
                         planning_s=[round(c['planning_s'], 2) for c in j['cartons']],
                         resident_wait_ready_s=s.get('native.resident_wait_ready', {}).get('each_s'),
                         wait_previous_record_audits_s=s.get('plan_cycle.wait_previous_record_audits', {}).get('each_s'),
                         resident_pools_created=s.get('native.resident_pool_created', {}).get('count'),
                         record_worker_pools_created=s.get('native.record_worker_pool_created', {}).get('count')))
    tot = lambda k: sum(sum(r[k] or []) for r in rows)
    out[mode] = dict(rows=rows, total_resident_wait_ready_s=tot('resident_wait_ready_s'),
                     total_wait_previous_record_audits_s=tot('wait_previous_record_audits_s'),
                     total_resident_pools_created=sum(r['resident_pools_created'] or 0 for r in rows),
                     median_planning_s_after_head=statistics.median([x for r in rows for x in r['planning_s'][1:]]) if rows else None)
Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False)); print(json.dumps({k: {x: v[x] for x in v if x != 'rows'} for k, v in out.items()}))
