"""Summary of run.sh: per record and variant, outcome, planning time, segment send durations,
the turn chosen and the send time scales (python summary.py [merged,separate])."""
import json, glob, sys, statistics as st
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'src'))
from unloading_sim.workbench import plan_record as pr
O = Path(__file__).resolve().parents[3]/'outputs/single_carton_development/merge-20261202'
variants = sys.argv[1].split(',') if len(sys.argv) > 1 else ['merged', 'separate']
rows = {}
for v in variants:
    for rep in sorted(glob.glob(str(O/v/'*'/'replay-report.json'))):
        d = Path(rep).parent; r = json.load(open(rep)); e = r.get('plan_cycle_entry') or {}
        row = dict(outcome=e.get('outcome') or 'ERROR', plan=e.get('entry_to_plan_ready_s') or e.get('entry_to_return_s') or 0.)
        if row['outcome'] == 'PLAN_READY':
            p = pr.load(d/'complete-plan-NOT-EXECUTABLE.json')
            pk = {s['stage']: s['package'] for s in p['segments']}
            row['seg'] = {k: x['prepared']['send_duration_s'] for k, x in pk.items()}
            row['scale'] = {k: x['prepared']['time_scale'] for k, x in pk.items()}
            row['motion'] = sum(row['seg'].values())
            row['loaded'] = row['seg'].get('detach_transfer') or row['seg']['detach']+row['seg']['transfer']
            row['detach'] = p['segments'][2]['package']['evidence'].get('detach_profile')
            lm = (pk.get('detach_transfer') or {}).get('evidence', {}).get('planner', {}).get('loaded_motion')
            row['turn'] = None if lm is None else ('AT_REST' if lm['joined_at_rest'] else f"{lm['turn']['back_m']*100:g}cm")
            row['tries'] = None if lm is None else [t.get('conclusion') for t in lm['tries']]
            reg = (p['release_pose']['evidence'].get('release_region') or {}).get('chosen') or {}
            row['point'] = reg.get('point'); row['target'] = p['target']['id'][-8:]
        else:
            row['why'] = (r.get('plan_cycle_entry_error') or '')[:160]+' | '+' || '.join(f.get('reason', '')[:160] for f in r.get('failures', [])[:3])
        rows.setdefault(d.name, {})[v] = row
for t, vs in sorted(rows.items()):
    line = t
    for v in variants:
        x = vs.get(v)
        if x is None:
            line += f' | {v}: -'; continue
        if x['outcome'] != 'PLAN_READY':
            line += f" | {v}: {x['outcome']} {x['plan']:4.1f}s {x['why'][:200]}"; continue
        short = dict(approach='appr', contact='cont', detach='det', transfer='trf', detach_transfer='det+trf', return_empty='ret')
        segs = ' '.join(f"{short.get(k, k)} {s:4.1f}" for k, s in x['seg'].items())
        line += (f" | {v}: OK {x['plan']:4.1f}s loaded {x['loaded']:5.1f} motion {x['motion']:5.1f} [{segs}] "
                 f"{x['target']} {x['detach']} pt {x['point']}" + (f" turn {x['turn']}" if x['turn'] else ''))
    print(line)
for v in variants:
    ok = [x[v] for x in rows.values() if v in x and x[v]['outcome'] == 'PLAN_READY']; n = sum(v in x for x in rows.values())
    if ok:
        print(f"{v}: {len(ok)}/{n} PLAN_READY; plan median {st.median([x['plan'] for x in ok]):.1f} s max {max(x['plan'] for x in ok):.1f} s; "
              f"loaded median {st.median([x['loaded'] for x in ok]):.1f} s; motion median {st.median([x['motion'] for x in ok]):.1f} s")
    turns = [x[v]['turn'] for x in rows.values() if v in x and x[v].get('turn')]
    if turns:
        print(v, 'turns', {k: turns.count(k) for k in sorted(set(turns))})
both = [(x['merged'], x['separate']) for x in rows.values() if all(k in x and x[k]['outcome'] == 'PLAN_READY' for k in ('merged', 'separate'))]
if both:
    print(f"paired {len(both)}: loaded saved median {st.median([s['loaded']-m['loaded'] for m, s in both]):.1f} s "
          f"(min {min(s['loaded']-m['loaded'] for m, s in both):.1f}, max {max(s['loaded']-m['loaded'] for m, s in both):.1f}); "
          f"planning merged-separate median {st.median([m['plan']-s['plan'] for m, s in both]):+.1f} s; "
          f"same target {sum(m['target'] == s['target'] for m, s in both)}/{len(both)}, same detach profile {sum(m['detach'] == s['detach'] for m, s in both)}, "
          f"same release point {sum(m['point'] == s['point'] for m, s in both)}")
