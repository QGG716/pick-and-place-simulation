import sys, json, re
import numpy as np
from lib import *

def main():
    name = 'trace-'+sys.argv[1]; task = sys.argv[1]
    pl, model, conf = build(make_config(name, dict(DIRECT_ONLY, pilz_sent_path_ompl_fallback=False)))
    rec, boxes, scene, q0 = load_record(task)
    S = np.radians([92.4, 60, -110, 30, 90, -87.3])
    pol = {k: v for k, v in pl.release_policy.items() if k not in ('j1', 'j1_basis')}
    pl.release_policy = dict(pol, position_xy_m=[-0.13, -0.28], start_height_m=0.20); pl.release_for = None; pl.q_release = None
    orig = pl.checked_segment if False else pl.plan_segment
    def wrapped(context, goal, stage, *a, **k):
        g = np.asarray(goal, float)
        try:
            r = orig(context, goal, stage, *a, **k)
            print('  PLAN', stage, 'goal', deg(g) if g.shape == (6,) else 'pose', 'OK', flush=True); return r
        except Exception as e:
            m = str(e).replace('\\', ''); pair = re.search(r"'pair': \[([^\]]*)\]", m)
            print('  PLAN', stage, 'goal', deg(g) if g.shape == (6,) else 'pose', 'FAIL', m[:90], pair.group(1)[-80:] if pair else '', flush=True); raise
    pl.plan_segment = wrapped
    orig_sc = pl.sent_check
    def sc(segment, folder, progress, *a, **k):
        try:
            r = orig_sc(segment, folder, progress, *a, **k); return r
        except Exception as e:
            m = str(e).replace('\\', ''); pair = re.search(r"'pair': \[([^\]]*)\]", m); fq = re.search(r"'q_rad': \[([^\]]*)\]", m)
            print('  AUDIT', segment.get('stage'), 'FAIL', m[:70], pair.group(1)[-80:] if pair else '', 'at q', np.degrees(np.array(fq.group(1).split(','), float)).round(0).tolist() if fq else '', flush=True); raise
    pl.sent_check = sc
    world = base_world(scene, boxes)
    cap = Capture(pl)
    found, box, failures, sec = plan(pl, S, world, boxes, scene, OUT/name/'plan', budget=90., verbose=False)
    print('found', bool(found), f'{sec:.1f}s')
    for f in failures: print('  FAILURE', str(f.get('reason')).replace('\\', '')[:700])
    rows = [r for r in cap.rows if r['stage'] == 'return' and r['attachment'] is not None and r['box']['id'].endswith('carton-1')]
    seen = []
    folder = OUT/name/'lines'; folder.mkdir(exist_ok=True)
    R = np.radians([54.1, 30.1, -111.8, -8.3, 90.0, -87.4])
    for r in rows:
        if any(np.allclose(r['q'], s) for s in seen): continue
        seen.append(r['q'])
    r = rows[-1] if rows else None
    if r is not None:
        qs = [x for x in seen if abs(np.degrees(x[4])) > 30 and x[4] > 0 and np.degrees(x[3]) > 90]
        qe = qs[-1] if qs else seen[-1]
        w = r['world']; pl.deadline = None
        pl.start_task_services(w, folder); pl.start_main_worker(folder); pl.acquire_workers(folder, [r['box']])
        try:
            c = cap.orig(qe, w, r['box'], r['candidate'], 'return', r['attachment'], r['supports'])
            print('qe', deg(qe), 'supports', len(r['supports']))
            for i in range(10):
                x = pl.joint_line_check(c, qe+(R-qe)*i/10, qe+(R-qe)*(i+1)/10, folder, f'bin{i}')
                print('  bin', i, 'CLEAR' if x['clear'] else (x['failure']['pair'][0][-26:], x['failure']['pair'][1][-40:], x['failure'].get('reason'), round(x['failure'].get('surface_distance_m') or 0, 4)))
            line = [dict(q=(qe+(R-qe)*s).tolist()) for s in np.linspace(0, 1, 300)]
            v = pl.payload_layout_verdict(dict(points=line), dict(c, world=w)); print('  payload', v['status'], v['min_lower_bound_m'], (v.get('nearest') or {}).get('id'))
        finally: pl.release_workers(folder)
    pl.close()

if __name__ == '__main__':
    main()
