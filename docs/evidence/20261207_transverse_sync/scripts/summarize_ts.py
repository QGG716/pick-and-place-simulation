"""Summary of the task 2026-12-07 offline replays (queue_ts.sh): plan A / plan B per record, reasons, durations, drops;
and the deterministic plan B identity check (DB = current V3 configuration, DV = field variant with release_strategy).
Usage: summarize_ts.py QUEUE_DIR OUT_DIR"""
import glob, hashlib, json, re, sys
from collections import Counter
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'src'))
from unloading_sim.workbench import plan_record  # noqa: E402

Q, OUT = Path(sys.argv[1]), Path(sys.argv[2]); OUT.mkdir(parents=True, exist_ok=True)
V3 = Path('/home/jd/下载/code/eco65 pick and place/outputs/software-gap-20261203/q20261207sfp-1a9d172/V3/rep1')
PAIR = re.compile(r"""["']pair["']:\s*\[\s*["']([^"']+)["']\s*,\s*["']([^"']+)["']\s*\]""")
RAISED = ('LIFT_TOP', 'BELT_INCLINED', 'BELT_SLIDER', 'LIFT_INTERIOR')


def load_plan(d):
    f = d / 'complete-plan-NOT-EXECUTABLE.json'
    return plan_record.load(f) if f.exists() else None


def raised_ids(folder):
    f = glob.glob(str(folder / 'native-scene-*-plan-a.json'))
    if not f: return set()
    return {o['id'] for o in json.loads(Path(f[0]).read_text())['world'] if o.get('role') in RAISED}


def screen_pairs(folder):
    pairs = []
    for f in sorted(glob.glob(str(folder / '*-[0-9]*' / 'endpoint-precheck*.json'))):
        for r in json.loads(Path(f).read_text()):
            if isinstance(r, dict) and (r.get('failure') or {}).get('pair'):
                pairs.append(dict(stage=r.get('stage'), conclusion=r.get('conclusion'), pair=r['failure']['pair']))
    return pairs


def classify(record_dir, strategy):
    a = strategy['plan_a']; rows = []
    for k, g in enumerate(a.get('groups') or []):
        folder = record_dir / g['folder']; ids = raised_ids(folder); screen = screen_pairs(folder)
        screen_raised = [s for s in screen if set(s['pair']) & ids]
        for r in g.get('failures') or []:
            m = PAIR.search(r['reason']); pair = list(m.groups()) if m else None
            if pair and set(pair) & ids: cause = 'RAISED_TRANSVERSE_BELT'
            elif screen_raised and ('POSTURE_GATE' in r['reason'] or not pair): cause = 'RAISED_TRANSVERSE_BELT_AT_ENDPOINT_SCREEN'
            elif r['code'] != 'PLAN_A_NO_SEGMENT': cause = r['code']
            else: cause = 'OTHER'
            rows.append(dict(code=r['code'], stage=r.get('stage'), cause=cause, pair=pair, screen_raised=screen_raised[:3], reason=r['reason'][:300]))
    for r in a.get('reasons') or []:
        if r['code'] in ('LIFT_OUT_OF_RANGE', 'RECEIVER_FIT_FAILED') and r.get('stage') == 'release':
            rows.append(dict(code=r['code'], stage='release', cause=r['code'], pair=None, reason=r['reason'][:300]))
    return rows


def seg_durations(plan):
    return {s['stage']: s['package']['prepared']['send_duration_s'] for s in plan['segments']}


records = []
for d in sorted(p for p in (Q / 'VA').iterdir() if p.is_dir()):
    rep = json.loads((d / 'replay-report.json').read_text()); pce = rep.get('plan_cycle_entry') or {}
    f = glob.glob(str(d / '*-release-strategy.json'))
    strategy = json.loads(Path(f[0]).read_text()) if f else None
    plan = load_plan(d); v3 = load_plan(V3 / d.name)
    row = dict(record=d.name, outcome=pce.get('outcome'), plan=pce.get('release_strategy_plan'), entry_to_return_s=pce.get('entry_to_return_s'),
               plan_a_status=None if strategy is None else strategy['plan_a'].get('status'),
               plan_a_search_s=None if strategy is None else strategy['plan_a'].get('search_s'),
               plan_b_search_s=None if strategy is None or not strategy.get('plan_b') else strategy['plan_b'].get('search_s'),
               groups=None if strategy is None else [dict(h_m=g['h_m'], top_plate_above_ground_mm=g['top_plate_above_ground_mm']) for g in strategy['plan_a'].get('groups') or []],
               reasons=[] if strategy is None else classify(d, strategy))
    if plan is not None:
        durs = seg_durations(plan); row.update(duration_s=plan['duration_s'], segments=durs)
        loaded = sum(v for k, v in durs.items() if k in ('detach', 'transfer', 'detach_transfer'))
        row['loaded_s'] = loaded
        if row['plan'] == 'TRANSVERSE_SYNC_KEEP_GRASP':
            rel = plan['release_strategy']['plan_a_plan']['release']
            row['release'] = dict(kind=rel['fit']['kind'], extra_pull_m=rel['fit']['extra_pull_m'], shift_y_m=rel['fit']['shift_y_m'],
                                  drop_envelope_m=rel['drop_envelope_m'], drop_measured_m=rel.get('drop_measured_m'),
                                  attitude_change_rad=rel['attitude_change_rad'], support_id=rel['support_id'], h_m=rel['h_m'])
            seg = {s['stage']: s for s in plan['segments']}
            row['contact_q_deg'] = np.round(np.rad2deg(seg['contact']['package']['prepared']['points'][-1]['q']), 2).tolist()
    if v3 is not None:
        d3 = seg_durations(v3); row['v3'] = dict(duration_s=v3['duration_s'], loaded_s=d3.get('detach_transfer'),
            contact_q_deg=np.round(np.rad2deg({s['stage']: s for s in v3['segments']}['contact']['package']['prepared']['points'][-1]['q']), 2).tolist())
    records.append(row)

causes = Counter(); first = Counter()
for r in records:
    if r['plan'] == 'TRANSVERSE_SYNC_KEEP_GRASP' or not r['reasons']: continue
    first[r['reasons'][0]['cause']] += 1
    for x in {(x['stage'], x['cause']) for x in r['reasons']}: causes[x] += 1
summary = dict(records=len(records), plan_a=sum(r['plan'] == 'TRANSVERSE_SYNC_KEEP_GRASP' for r in records),
               plan_b=sum(r['plan'] == 'LONGITUDINAL_TOOL_DOWN_AT_HOME_LIFT' for r in records),
               no_plan=sum(r['outcome'] == 'NO_PLAN' for r in records), first_cause_of_fallback=dict(first),
               stage_cause_counts={f'{k[0]}|{k[1]}': v for k, v in causes.items()})

# deterministic plan B identity
def motion_digest(plan):
    def h(o): return hashlib.sha256(json.dumps(o, sort_keys=True, default=float).encode()).hexdigest()
    return dict(stages=[s['stage'] for s in plan['segments']],
                segments=[h(dict(points=s['package']['prepared']['points'], path=s['package']['prepared']['collision_path'])) for s in plan['segments']],
                target=plan['target']['id'], candidate_index=plan['candidate_index'], q_release=plan.get('q_release'),
                release_point=(plan.get('release_pose') or {}).get('evidence', {}).get('release_point_m'))
identity = []
for d in sorted(p for p in (Q / 'DB').iterdir() if p.is_dir()) if (Q / 'DB').exists() else []:
    b, v = load_plan(d), load_plan(Q / 'DV' / d.name)
    if b is None or v is None:
        identity.append(dict(record=d.name, status='MISSING', base=b is not None, variant=v is not None)); continue
    mb, mv = motion_digest(b), motion_digest(v)
    identity.append(dict(record=d.name, identical=mb == mv, differing=[k for k in mb if mb[k] != mv[k]],
                         variant_release_strategy=(v.get('release_strategy') or {}).get('plan_a')))
summary['plan_b_identity'] = dict(records=len(identity), identical=sum(1 for x in identity if x.get('identical')))
(OUT / 'VA-records.json').write_text(json.dumps(records, ensure_ascii=False, indent=1, default=float))
(OUT / 'B-identity.json').write_text(json.dumps(identity, ensure_ascii=False, indent=1, default=float))
(OUT / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=1))
print(json.dumps(summary, ensure_ascii=False, indent=1))
for r in records:
    print(r['record'], r['outcome'], r['plan'], r.get('duration_s'), (r.get('v3') or {}).get('duration_s'),
          [(x['stage'], x['cause']) for x in r['reasons']][:2], r.get('release', {}).get('kind'))
for x in identity: print(x)
