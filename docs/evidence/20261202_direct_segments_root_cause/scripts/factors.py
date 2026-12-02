import sys, json, time, copy
import numpy as np
from lib import *

def main():
    name = sys.argv[1]; src = OUT/sys.argv[2]
    pl, model, conf = build(make_config(name))
    E = np.load(src/'endpoints.npz'); ctx = json.load(open(src/'ctx.json')); world0 = json.load(open(src/'world.json'))
    q, qa, qe, qr, att = E['q'], E['qa'], E['qe'], E['qr'], E['attachment']
    box, cand, sup = ctx['box'], ctx['candidate'], ctx['supports']
    n = [0]
    def session(world):
        folder = OUT/name/f'w{n[0]}'; n[0] += 1; folder.mkdir(parents=True, exist_ok=True)
        pl.deadline = None
        pl.start_task_services(world, folder); pl.start_main_worker(folder); pl.acquire_workers(folder, [box])
        return folder
    def approach(world, folder, a=0., b=1., tag='a'):
        c = pl.context(q, world, box, cand, 'approach')
        return pl.joint_line_check(c, q+(qa-q)*a, q+(qa-q)*b, folder, f'{tag}-{a:.3f}-{b:.3f}')
    def ret(world, folder, a=0., b=1., tag='r'):
        c = pl.context(qe, world, box, cand, 'return', att, sup)
        return pl.joint_line_check(c, qe+(qr-qe)*a, qe+(qr-qe)*b, folder, f'{tag}-{a:.3f}-{b:.3f}')
    def payload(world, a=0., b=1.):
        c = pl.context(qe, world, box, cand, 'return', att, sup)
        line = [dict(q=(qe+(qr-qe)*s).tolist()) for s in np.linspace(a, b, 600)]
        v = pl.payload_layout_verdict(dict(points=line), dict(c, world=world))
        return v['status'], v['min_lower_bound_m'], (v.get('nearest') or {}).get('id')
    short = lambda f: None if f is None else (f['pair'][0][-14:], f['pair'][1][-24:], round(f['fraction'], 3), f.get('reason'))
    # A. blockers in order
    for label, fn in (('approach', approach), ('return', ret)):
        world = copy.deepcopy(world0); removed = []
        for _ in range(12):
            folder = session(world)
            try: r = fn(world, folder)
            finally: pl.release_workers(folder)
            if r['clear']: break
            f = r['failure']; ids = {o['id'] for o in world}
            hit = [p for p in f['pair'] if p in ids and p != box['id']]
            removed.append(short(f))
            if not hit: break
            world = [o for o in world if o['id'] != hit[0]]
        print(f'A {label}: blockers in order', removed, 'clear after removal' if r['clear'] else 'STOPPED')
    # C. where along the line (20 bins), current world
    folder = session(world0)
    try:
        for label, fn in (('approach', approach), ('return', ret)):
            row = ''
            for i in range(20):
                r = fn(world0, folder, i/20, (i+1)/20, label[0]+'bin'); row += '.' if r['clear'] else 'X'
            print(f'C {label} bins of 5%: {row}')
        print('C return payload-layout on direct line', payload(world0))
    finally: pl.release_workers(folder)
    # B. left panel moved outward by d (others unchanged)
    for d in (0.02, 0.04, 0.06, 0.08, 0.10, 0.12, 0.15, 0.20):
        world = copy.deepcopy(world0)
        for o in world:
            if o['id'].endswith('layout_part_072'): o['pose'][1][3] -= d
        folder = session(world)
        try:
            ra = approach(world, folder); rr = ret(world, folder); pv = payload(world)
        finally: pl.release_workers(folder)
        print(f'B panel072 moved {d*100:4.0f} cm outward: approach', 'CLEAR' if ra['clear'] else short(ra['failure']), '| return', 'CLEAR' if rr['clear'] else short(rr['failure']), '| payload', pv)
    pl.close()

if __name__ == '__main__':
    main()
