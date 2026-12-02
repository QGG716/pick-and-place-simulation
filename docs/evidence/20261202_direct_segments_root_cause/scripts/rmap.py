"""Map of release points (tool down over the belt) whose direct loaded-return joint line is clear, per field record."""
import sys, json, glob, os
import numpy as np
from lib import *
from scan import tool_down_q, S_NOW
V, A, SC = 0.1, 0.2, 1.25
def ptp(dq):
    d = float(np.max(np.abs(dq))); return (2*np.sqrt(d/A) if d <= V*V/A else d/V+V/A)*SC

def main():
    name = sys.argv[1]; cases = sys.argv[2].split(',')
    pl, model, conf = build(make_config(name))
    from unloading_sim.workbench.single_carton.planner import rigid
    for case in cases:
        D = OUT/'replay-obs'/case; task = case.split('-')[0]
        rec, boxes, scene, q0 = load_record(task)
        box = boxes[0] if not any('carton-1' in b['id'] for b in boxes) else next(b for b in boxes if b['id'].endswith('carton-1'))
        sub = next(p for p in D.iterdir() if p.is_dir() and p.name.endswith('carton-1-0'))
        from unloading_sim.workbench.single_carton.geometry import contact_candidates
        cand = contact_candidates(box, pl.source['tool'], pl.site['topology'], pl.site.get('contact_search'))[0]
        tw = D/('native-scene-'+box['id']+'.json'); world = json.load(open(tw if tw.exists() else D/'native-scene.json'))['world']
        det = json.load(open(sub/'detach-native.json')); det = det.get('result', det)
        pts = det['points']; qc = np.asarray(pts[0]['q'], float); qe = np.asarray(pts[-1]['q'], float)
        flange = np.asarray(model.tcp(qc), float)@np.linalg.inv(model.tool.matrix)
        att = np.linalg.inv(flange)@rigid(box['pose'])
        folder = OUT/name/case; folder.mkdir(parents=True, exist_ok=True)
        pl.deadline = None
        pl.start_task_services(world, folder); pl.start_main_worker(folder); pl.acquire_workers(folder, [box])
        print('##', case, 'envelope', np.round(box['size_m'], 3).tolist(), 'detach end', deg(qe), flush=True)
        n = 0
        try:
            c = pl.context(qe, world, box, cand, 'return', att, [])
            for z in (0.20, 0.26, 0.32):
                for y in (-0.33, -0.30, -0.27, -0.24):
                    row = f'  z {z:.2f} y {y:+.2f}: '
                    for x in (0.07, 0.03, -0.01, -0.04, -0.07, -0.10, -0.13, -0.16):
                        R, ok = tool_down_q(model, np.array([x, y, z]), S_NOW); n += 1
                        if not ok: row += ' noIK  '; continue
                        end = pl.native_call(dict(dict(c, q_start=list(map(float, R))), op='validate'), folder, f'e{n}', 60)
                        if not (end.get('native_valid') and end.get('legacy_intersection_valid')): row += ' endX  '; continue
                        r = pl.joint_line_check(c, qe, R, folder, f'l{n}')
                        if r['clear']:
                            line = [dict(q=(qe+(R-qe)*s).tolist()) for s in np.linspace(0, 1, 300)]
                            v = pl.payload_layout_verdict(dict(points=line), dict(c, world=world))
                            row += f' {ptp(R-qe):4.1f}{"*" if v["status"] == "PREFERRED" else "m" if v["status"] == "MINIMUM_ONLY" else "p"} '
                        else:
                            a, b = r['failure']['pair']; tag = ('pan' if 'part_072' in b or 'part_072' in a else 'slf' if a.startswith('link') and b.startswith('part_') else 'oth')
                            row += f' {tag}{r["failure"].get("fraction", 0):.1f} '
                    print(row, flush=True)
        finally:
            pl.release_workers(folder)
    pl.close()

if __name__ == '__main__':
    main()
