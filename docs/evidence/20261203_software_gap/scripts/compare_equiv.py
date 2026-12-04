"""Batch-off equivalence (2026-12-04): compare the registered plans of two 0a replay sets record by record.

Per record and repetition: target id, candidate index and identity, and per segment the stage, the prepared send
(points table, collision path sha256, time scale, durations) and the audit conclusions (native_plan,
sent_path_collision, collision native_valid, holding valid, record-only contact flags). Bookkeeping that differs
between runs by design (request ids, wall times, session/plan ids) is not compared.
Usage: compare_equiv.py REFERENCE_ROOT CANDIDATE_ROOT --output OUT.json   (roots hold repN/<record>/)
"""
import argparse, hashlib, json
from pathlib import Path


def digest(o):
    return hashlib.sha256(json.dumps(o, sort_keys=True, default=str).encode()).hexdigest()


def plan_key(folder):
    f = folder / 'complete-plan-NOT-EXECUTABLE.json'
    if not f.exists():
        return None
    p = json.loads(f.read_text())['plan']; pc = p['binding']['physical_cycle']
    segs = []
    for s in p['segments']:
        pk = s['package']; pr = pk['prepared']; ev = pk.get('evidence') or {}
        cr = ev.get('collision_result') or {}
        segs.append(dict(
            stage=s['stage'],
            points=digest(pr.get('points')), source_points=digest(pr.get('source_points')),
            collision_path=(pr.get('collision_path') or {}).get('$array', {}).get('sha256'),
            time_scale=pr.get('time_scale'), send_duration_s=pr.get('send_duration_s'),
            native_plan=ev.get('native_plan'), sent_path_collision=ev.get('sent_path_collision'),
            native_valid=cr.get('native_valid'), path_failure=cr.get('path_failure'),
            holding_valid=(ev.get('holding_capacity') or {}).get('valid'),
            mast_any=(ev.get('mast_contact') or {}).get('any_contact'),
            target_cup_any=(ev.get('target_cup_approach_contact') or {}).get('any_contact')))
    tgt = pc.get('target') or {}
    return dict(target=tgt.get('id') or tgt.get('target_id') or digest(tgt)[:16], candidate_index=p.get('candidate_index'),
                candidate=digest(pc.get('candidate')), q_release=p.get('q_release'), q_return=p.get('q_return'), segments=segs)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('reference'); ap.add_argument('candidate'); ap.add_argument('--output', required=True)
    a = ap.parse_args()
    ref = {}
    for rep in sorted(Path(a.reference).glob('rep*')):
        for d in sorted(x for x in rep.iterdir() if x.is_dir()):
            ref.setdefault(d.name, []).append((rep.name, plan_key(d)))
    rows = []
    for rep in sorted(Path(a.candidate).glob('rep*')):
        for d in sorted(x for x in rep.iterdir() if x.is_dir()):
            c = plan_key(d); refs = ref.get(d.name, [])
            same = [r for r, k in refs if k == c]
            first = refs[0][1] if refs else None
            diff = None
            if not same and first and c:
                diff = sorted(k for k in c if k != 'segments' and c[k] != first[k])
                diff += [f"{i}:{s['stage']}:{k}" for i, (s, t) in enumerate(zip(c['segments'], first['segments'])) for k in s if s[k] != t.get(k)]
                if len(c['segments']) != len(first['segments']):
                    diff.append('segment_count')
            ref_reps_identical = len({digest(k) for _, k in refs}) == 1 if refs else None
            rows.append(dict(record=d.name, rep=rep.name, identical_to=same, reference_reps=len(refs),
                             reference_reps_identical_to_each_other=ref_reps_identical, first_difference_vs_rep1=diff))
    out = dict(schema='eco65_batch_off_equivalence_v1', reference=a.reference, candidate=a.candidate,
               records=len(rows), identical=sum(1 for r in rows if r['identical_to']), rows=rows)
    Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(out['records'], 'records,', out['identical'], 'identical to a reference repetition')
    for r in rows:
        if not r['identical_to']:
            print(r['record'], 'ref reps identical among themselves:', r['reference_reps_identical_to_each_other'], r['first_difference_vs_rep1'])


if __name__ == '__main__':
    main()
