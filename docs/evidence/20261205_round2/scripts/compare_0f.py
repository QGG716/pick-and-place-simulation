"""Compare two 0f runs (tools/batch_feasibility.py outputs) frame by frame and carton by carton (round 2, 2.7).

Per frame: batch size, stop; per carton: outcome, target, candidate index, and per segment the stage, the sent
points, the probe path, time scale and durations and the audit conclusions (bit patterns via SHA-256 of the
arrays). Usage: compare_0f.py REFERENCE_0F CANDIDATE_0F --output OUT.json
"""
import argparse, hashlib, json, sys
from pathlib import Path
import numpy as np


def digest(o):
    h = hashlib.sha256()
    def walk(x):
        if isinstance(x, np.ndarray):
            h.update(str(x.dtype).encode()); h.update(str(x.shape).encode()); h.update(np.ascontiguousarray(x).tobytes())
        elif isinstance(x, dict):
            for k in sorted(x):
                h.update(str(k).encode()); walk(x[k])
        elif isinstance(x, (list, tuple)):
            h.update(b'['); [walk(v) for v in x]; h.update(b']')
        else:
            h.update(repr(x).encode())
    walk(o)
    return h.hexdigest()


def plan_key(folder, load):
    f = folder / 'complete-plan.json'
    if not f.exists():
        return None
    p = load(f)
    segs = []
    for s in p['segments']:
        pr = s['package']['prepared']; ev = s['package'].get('evidence') or {}; cr = ev.get('collision_result') or {}
        segs.append(dict(stage=s['stage'], points=digest(pr.get('points')), collision_path=digest(pr.get('collision_path')),
                         time_scale=pr.get('time_scale'), send_duration_s=pr.get('send_duration_s'), native_plan=ev.get('native_plan'),
                         sent_path_collision=ev.get('sent_path_collision'), native_valid=cr.get('native_valid'),
                         detach_profile=ev.get('detach_profile')))
    return dict(target=p['target']['id'], candidate_index=p.get('candidate_index'), q_release=digest(p.get('q_release')), segments=segs)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('reference'); ap.add_argument('candidate'); ap.add_argument('--output', required=True)
    ap.add_argument('--src', default=None, help='src directory for plan_record (default: this tree)')
    a = ap.parse_args()
    sys.path.insert(0, a.src or str(Path(__file__).resolve().parents[4] / 'src'))
    from unloading_sim.workbench import plan_record
    rows = []
    for ref in sorted(Path(a.reference).glob('*/batch-feasibility.json')):
        frame = ref.parent.name; cand = Path(a.candidate) / frame / 'batch-feasibility.json'
        r = json.loads(ref.read_text()); c = json.loads(cand.read_text()) if cand.exists() else None
        row = dict(frame=frame, reference=dict(batch_size=r['batch_size'], stop=r['stop']),
                   candidate=None if c is None else dict(batch_size=c['batch_size'], stop=c['stop']), cartons=[])
        n = max(len(r['cartons']), len(c['cartons']) if c else 0)
        for k in range(1, n + 1):
            kr = plan_key(ref.parent / f'carton-{k}', plan_record.load); kc = plan_key(cand.parent / f'carton-{k}', plan_record.load) if c else None
            diff = None
            if kr != kc and kr and kc:
                diff = [x for x in ('target', 'candidate_index', 'q_release') if kr[x] != kc[x]]
                diff += [f"{i}:{s['stage']}:{x}" for i, (s, t) in enumerate(zip(kc['segments'], kr['segments'])) for x in s if s[x] != t.get(x)]
                if len(kc['segments']) != len(kr['segments']):
                    diff.append('segment_count')
            row['cartons'].append(dict(carton=k, identical=kr == kc, reference_planned=kr is not None, candidate_planned=kc is not None,
                                       differences=diff, reference_profile=None if not kr else [s['detach_profile'] for s in kr['segments'] if s['detach_profile']],
                                       candidate_profile=None if not kc else [s['detach_profile'] for s in kc['segments'] if s['detach_profile']]))
        row['identical'] = all(x['identical'] for x in row['cartons'])
        rows.append(row)
    summary = dict(frames=len(rows), identical_frames=sum(r['identical'] for r in rows),
                   reference_batch2=sum(r['reference']['batch_size'] >= 2 for r in rows),
                   candidate_batch2=sum((r['candidate'] or {}).get('batch_size', 0) >= 2 for r in rows),
                   differing=[r['frame'] for r in rows if not r['identical']])
    Path(a.output).write_text(json.dumps(dict(summary=summary, rows=rows), indent=1, ensure_ascii=False, default=str))
    print(json.dumps(summary))


if __name__ == '__main__':
    main()
