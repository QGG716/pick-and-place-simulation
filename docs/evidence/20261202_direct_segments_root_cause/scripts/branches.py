"""All IK branch pairs (start/release option x grasp branch): direct joint lines on the field record world."""
import sys, json, time, copy
import numpy as np
from lib import *
V, A, SC = 0.1, 0.2, 1.25
def ptp(dq):
    d = float(np.max(np.abs(dq))); return (2*np.sqrt(d/A) if d <= V*V/A else d/V+V/A)*SC

def main():
    name = sys.argv[1]; src = OUT/sys.argv[2]
    pl, model, conf = build(make_config(name))
    E = np.load(src/'endpoints.npz'); ctx = json.load(open(src/'ctx.json')); world = json.load(open(src/'world.json'))
    S, qa0, qe0, qr0, att = E['q'], E['qa'], E['qe'], E['qr'], E['attachment']
    box, cand, sup = ctx['box'], ctx['candidate'], ctx['supports']
    folder = OUT/name/'w'; folder.mkdir(parents=True, exist_ok=True)
    pl.deadline = None
    pl.start_task_services(world, folder); pl.start_main_worker(folder); pl.acquire_workers(folder, [box])
    lower, upper, _, _ = pl.limits.arrays()
    def uniq(sols):
        out = []
        for s in sols:
            s = np.asarray(s, float)
            if np.all(s >= lower) and np.all(s <= upper) and not any(np.max(np.abs(s-o)) < 1e-3 for o in out): out.append(s)
        return out
    def all_ik(T, ref, tag):
        sols, _ = pl.endpoint_ik(T, [list(ref)]+pl.spread_seeds(), folder, tag, None, list(ref))
        return uniq(sols)
    def near_ik(T, ref, tag):
        sols, _ = pl.endpoint_ik(T, [list(ref)], folder, tag, None, list(ref))
        sols = uniq(sols)
        return min(sols, key=lambda x: float(np.abs(x-ref).max())) if sols else None
    try:
        Ts, Ta, Tc, Te = (np.asarray(model.tcp(x), float) for x in (S, qa0, None if False else qa0, qe0))
        Tc = np.asarray(cand['tcp_pose'], float)
        starts = all_ik(np.asarray(model.tcp(S), float), S, 'ik-start')
        grasps = all_ik(Ta, qa0, 'ik-pre')
        print('start/release options', len(starts)); [print('  S%d'%i, deg(s)) for i, s in enumerate(starts)]
        chains = []
        for j, qa in enumerate(grasps):
            qc = near_ik(Tc, qa, f'ik-c{j}'); qe = None if qc is None else near_ik(Te, qc, f'ik-e{j}')
            ok = qc is not None and qe is not None and np.max(np.abs(qc-qa)) < 0.6 and np.max(np.abs(qe-qc)) < 1.2
            chains.append((qa, qc, qe, ok)); print('  G%d'%j, deg(qa), 'detach end', deg(qe) if qe is not None else None, '' if ok else 'CHAIN_JUMP')
        ca = pl.context(S, world, box, cand, 'approach')
        rows = []
        for i, s in enumerate(starts):
            for j, (qa, qc, qe, ok) in enumerate(chains):
                if not ok: continue
                ra = pl.joint_line_check(ca, s, qa, folder, f'a-{i}-{j}')
                cr = pl.context(qe, world, box, cand, 'return', att, sup)
                rr = pl.joint_line_check(cr, qe, s, folder, f'r-{i}-{j}')
                f = lambda r: 'CLEAR' if r['clear'] else '%s|%s@%.2f' % (r['failure']['pair'][0][-12:], r['failure']['pair'][1][-8:], r['failure'].get('fraction', -1))
                row = dict(S=i, G=j, approach=f(ra), ret=f(rr), ta=round(ptp(qa-s), 1), tr=round(ptp(s-qe), 1)); rows.append(row)
                print(f"S{i} G{j}: approach {row['approach']:34s} {row['ta']:5.1f}s | return {row['ret']:34s} {row['tr']:5.1f}s", flush=True)
        json.dump(dict(starts=[s.tolist() for s in starts], grasps=[[x.tolist() if x is not None else None for x in c[:3]] for c in chains], rows=rows), open(OUT/name/'matrix.json', 'w'))
    finally:
        pl.release_workers(folder); pl.close()

if __name__ == '__main__':
    main()
