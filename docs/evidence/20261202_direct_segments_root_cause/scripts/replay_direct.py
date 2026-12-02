"""Field records (frozen scene) re-planned with direct segments only, start/release moved along the belt."""
import sys, json, time, copy
import numpy as np
from lib import *
from scan import tool_down_q, S_NOW

def main():
    name = sys.argv[1]; tasks = sys.argv[2].split(','); points = json.loads(sys.argv[3])
    OBS = np.radians(json.loads(sys.argv[4])) if len(sys.argv) > 4 else None
    ZS = json.loads(sys.argv[5]) if len(sys.argv) > 5 else [0.20]
    import os
    pl, model, conf = build(make_config(name, dict(DIRECT_ONLY, pilz_sent_path_ompl_fallback=False, **json.loads(os.environ.get('EXTRA', '{}')))))
    pol0 = dict(pl.release_policy); out = open(OUT/name/'results.jsonl', 'a')
    for task in tasks:
        rec, boxes, scene, q0 = load_record(task)
        for p in points:
            if p is None: S = q0.copy(); xy = np.asarray(model.tcp(S), float)[:2, 3]; z = float(np.asarray(model.tcp(S))[2, 3])
            else:
                z = float(p[2]) if len(p) > 2 else 0.20; xy = np.asarray(p[:2], float); S, ok = tool_down_q(model, np.r_[xy, z], S_NOW)
                if not ok: print(task[:8], p, 'NO_START'); continue
            if OBS is not None:
                S = OBS.copy(); z = float(p[2]) if len(p) > 2 else 0.20
                pol = {k: v for k, v in pol0.items() if k not in ('j1', 'j1_basis')}
                pl.release_policy = dict(pol, position_xy_m=[float(xy[0]), float(xy[1])], start_height_m=z)
            else:
                pl.release_policy = dict(pol0, position_xy_m=[float(xy[0]), float(xy[1])], start_height_m=z)
            pl.release_for = None; pl.q_release = None
            world = base_world(scene, boxes)
            folder = OUT/name/f'{task[:8]}-{"field" if p is None else "x%+.2fy%+.2fz%.2f" % (xy[0], xy[1], z)}'
            found, box, failures, sec = plan(pl, S, world, boxes, scene, folder, budget=90., verbose=False)
            row = dict(task=task[:8], release_xy=[round(float(v), 3) for v in xy], S_deg=np.degrees(S).round(1).tolist(), ok=bool(found), plan_s=round(sec, 1))
            if found:
                segs = {s['stage']: s for s in found['segments']}
                row['send'] = {s: round(v['prepared']['send_duration_s'], 1) for s, v in segs.items()}
                row['target'] = box['id'][-8:]
                lay = (segs['return']['evidence']['planner'].get('loaded_payload_layout_clearance') or {})
                row['payload'] = [lay.get('status'), lay.get('min_lower_bound_m')]
                row['qa'] = np.degrees(segs['approach']['prepared']['points'][-1]['q']).round(1).tolist(); row['qr'] = np.degrees(segs['return']['prepared']['points'][-1]['q']).round(1).tolist()
            else: row['why'] = [str(f.get('reason'))[:300] for f in failures][:4]
            out.write(json.dumps(row, ensure_ascii=False)+'\n'); out.flush()
            print(json.dumps(row, ensure_ascii=False)[:520], flush=True)
    pl.close()

if __name__ == '__main__':
    main()
