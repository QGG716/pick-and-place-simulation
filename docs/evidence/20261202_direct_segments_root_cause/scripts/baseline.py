import sys, json, time
import numpy as np
from lib import *
def main():
    task = sys.argv[1]; name = sys.argv[2]
    pl, model, conf = build(make_config(name))
    rec, boxes, scene, q = load_record(task)
    print('record', rec.name, 'q_start', deg(q), 'boxes', [(b['id'][-8:], np.round(b['size_m'], 3).tolist()) for b in boxes])
    cap = Capture(pl)
    world = base_world(scene, boxes)
    found, box, failures, sec = plan(pl, q, world, boxes, scene, OUT/name/'plan')
    print('planned', bool(found), f'{sec:.1f}s', [f.get('reason', '')[:200] for f in failures][:5])
    if found:
        for r in describe(found): print('  ', r['stage'], r['send_s'], 's vias', r['vias'], deg(r['q0']), '->', deg(r['q1']), r['keys'])
        segs = {s['stage']: s for s in found['segments']}
        qa = np.asarray(segs['approach']['prepared']['points'][-1]['q']); qe = np.asarray(segs['detach']['prepared']['points'][-1]['q'])
        qr = np.asarray(segs['return']['prepared']['points'][-1]['q'])
        ret = cap.last('return', True)
        np.savez(OUT/name/'endpoints.npz', q=q, qa=qa, qe=qe, qr=qr, attachment=ret['attachment'])
        json.dump(dict(supports=ret['supports'], candidate=ret['candidate'], box=ret['box']), open(OUT/name/'ctx.json', 'w'), default=lambda x: x.tolist() if hasattr(x, 'tolist') else str(x))
        json.dump(ret['world'], open(OUT/name/'world.json', 'w'))
        # direct lines in a fresh task lifecycle on the same world
        folder = OUT/name/'lines'; folder.mkdir(exist_ok=True)
        w = ret['world']
        pl.deadline = None
        pl.start_task_services(w, folder); pl.start_main_worker(folder); pl.acquire_workers(folder, [ret['box']])
        try:
            ca = cap.orig(q, w, ret['box'], ret['candidate'], 'approach')
            print('approach direct line', json.dumps(pl.joint_line_check(ca, q, qa, folder, 'approach-direct'), default=str)[:600])
            cr = cap.orig(qe, w, ret['box'], ret['candidate'], 'return', ret['attachment'], ret['supports'])
            print('return direct line  ', json.dumps(pl.joint_line_check(cr, qe, qr, folder, 'return-direct'), default=str)[:600])
            line = [dict(q=(qe+(qr-qe)*s).tolist()) for s in np.linspace(0, 1, 400)]
            v = pl.payload_layout_verdict(dict(points=line), dict(cr, world=w))
            print('return direct payload-layout', {k: v[k] for k in ('status', 'min_lower_bound_m', 'nearest') if k in v})
        finally:
            pl.release_workers(folder)
    pl.close()

if __name__ == '__main__':
    main()
