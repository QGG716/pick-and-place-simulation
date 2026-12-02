"""Search an observation pose S_obs (J1 ~ 92 deg, camera on the stack) with clear direct joint lines
R -> S_obs (empty) and S_obs -> each approach endpoint, on the field record world (offline diagnostic)."""
import sys, json, time, itertools
import numpy as np
from lib import *
V, A, SC = 0.1, 0.2, 1.25
def ptp(dq):
    d = float(np.max(np.abs(dq))); return (2*np.sqrt(d/A) if d <= V*V/A else d/V+V/A)*SC

def main():
    name = sys.argv[1]; src = OUT/sys.argv[2]
    pl, model, conf = build(make_config(name))
    E = np.load(src/'endpoints.npz'); ctx = json.load(open(src/'ctx.json')); world = json.load(open(src/'world.json'))
    M = float(sys.argv[3]) if len(sys.argv) > 3 else 0.
    for o in world:
        if o['id'].endswith('part_341'): o['pose'][1][3] -= M
        if o['id'].endswith('part_072'): o['pose'][1][3] += M
    box, cand = ctx['box'], ctx['candidate']
    QA = [np.radians(x) for x in ([12.1, -24.7, -90.7, 114.5, 75.4, -89.6], [-5., -18., -102., 120., 89., -90.])]
    RS = [np.radians(x) for x in ([54.7, 24.8, -109.1, -5.7, 90.0, -87.3], [54.9, 30.0, -111.6, -8.4, 90.0, -87.3])]
    folder = OUT/name/'w'; folder.mkdir(parents=True, exist_ok=True)
    pl.deadline = None
    pl.start_task_services(world, folder); pl.start_main_worker(folder); pl.acquire_workers(folder, [box])
    c = pl.context(E['q'], world, box, cand, 'approach'); n = [0]
    def line(a, b):
        n[0] += 1; r = pl.joint_line_check(c, a, b, folder, f'l{n[0]}')
        return r['clear'], (None if r['clear'] else (r['failure']['pair'][0][-12:], r['failure']['pair'][1][-10:], round(r['failure'].get('fraction', -1), 2)))
    rows = []
    try:
        for j1 in (92.4,):
            for j2, j3, j4 in itertools.product(range(30, 71, 10), range(-150, -99, 10), range(0, 61, 10)):
                S = np.radians([j1, j2, j3, j4, 90., -87.3])
                T = np.asarray(model.tcp(S), float)
                ok0, f0 = line(S, S)
                if not ok0: continue
                res = [line(S, qa) for qa in QA]
                if not all(r[0] for r in res): rows.append(dict(S=[j1, j2, j3, j4], ok=False, why=[r[1] for r in res])); continue
                back = [line(R, S) for R in RS]
                t_app = [ptp(qa-S) for qa in QA]; t_back = [ptp(S-R) for R in RS]
                row = dict(S=[j1, j2, j3, j4], ok=all(b[0] for b in back), back=[b[1] for b in back], t_app=[round(x, 1) for x in t_app],
                           t_back=[round(x, 1) for x in t_back], tcp=T[:3, 3].round(3).tolist(), tool_z=T[:3, 2].round(2).tolist())
                rows.append(row)
                if row['ok'] or any(b[0] for b in back): print(json.dumps(row), flush=True)
        json.dump(rows, open(OUT/name/'rows.json', 'w'))
        good = [r for r in rows if r.get('ok')]
        print('candidates checked', len(rows), 'approach-clear', sum('t_app' in r for r in rows), 'fully clear', len(good))
        for r in sorted(good, key=lambda r: max(r['t_app'])+min(r['t_back']))[:12]: print('BEST', json.dumps(r))
    finally:
        pl.release_workers(folder); pl.close()

if __name__ == '__main__':
    main()
