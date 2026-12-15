"""Summary of replay.sh: planning time, plan, selected candidate's sealing cups, envelope above the face."""
import json, sys
from pathlib import Path
OUT = Path(sys.argv[1]); rows = {}
for d in sorted(p for p in OUT.iterdir() if p.is_dir()):
    r = json.loads((d/'replay-report.json').read_text()) if (d/'replay-report.json').is_file() else {}
    t = (r.get('planning_budget') or {}).get('targets') or [{}]
    cp = r.get('complete_plan') or {}
    cups = None
    if cp.get('candidate_index') is not None:
        c = json.loads(next(d.glob('*-candidates.json')).read_text())
        cups = len(next(x for x in c if x['index'] == cp['candidate_index'])['active_ids'])
    g = json.loads((d/'grip-face-policy.json').read_text())['records'] if (d/'grip-face-policy.json').is_file() else []
    env = [round(1e3*x['rebinding']['envelope_top_above_face_m'], 2) for x in g if x['result'].startswith('REBOUND')]
    rows[d.name] = dict(planning_s=r.get('planning_s'), plan_ready=cp.get('status', '').startswith('COMPLETE'),
                        target_status=t[0].get('status'), searched=t[0].get('searched'), candidate=cp.get('candidate_index'),
                        sealing_cups=cups, rebound_envelope_above_face_mm=env)
print(json.dumps(rows, indent=1, ensure_ascii=False))
