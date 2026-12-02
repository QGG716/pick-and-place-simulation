"""Scenario scan with the real planner restricted to direct segments (offline diagnostic)."""
import sys, json, time, copy
import numpy as np
from lib import *
BOX = np.array([0.113, 0.134, 0.177])       # depth (base X), width (Y), height (Z): field carton standing
S_NOW = np.radians([92.4, 29.2, -111.3, -7.8, 90.0, -87.3])

def face(centre, n, u, v, size):
    a = np.arange(-size[0]/2+.001, size[0]/2, .002); b = np.arange(-size[1]/2+.001, size[1]/2, .002)
    uv = np.stack(np.meshgrid(a, b, indexing='ij'), -1).reshape(-1, 2)
    return dict(center_m=list(map(float, centre)), normal=list(n), u=list(u), v=list(v), size_m=list(map(float, size)),
                observed=True, face='sim_known_face', support_points_uv_m=uv.tolist(), support_radius_m=.002)

def sim_box(name, c, index):
    c = np.asarray(c, float); u, v, n = np.eye(3)[1], np.eye(3)[2], np.eye(3)[0]
    R = np.column_stack((u, v, n)); size = np.abs(R.T@BOX); T = np.eye(4); T[:3, :3] = R; T[:3, 3] = c; h = BOX/2
    corners = [(c+np.array([sx, sy, sz])*h).tolist() for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    geom = dict(pose=T.tolist(), size_m=size.tolist(), corners_m=corners, faces=[face(c+n*size[2]/2, n, u, v, size[:2])])
    return dict(id=name, detection_index=index, **copy.deepcopy(geom), measured_box=copy.deepcopy(geom), measured_size_m=size.tolist(),
                collision_envelope={k: geom[k] for k in ('pose', 'size_m', 'corners_m')}, observed_faces=['sim_known_front'], inferred_faces=[],
                dimension_source='SIMULATION_KNOWN_CUBOID', quality=dict(simulation=True, full_extent_bounded=True, depth_measured=True),
                size_policy='SIMULATION_KNOWN', prior_applied=False)

def cuboid(name, lo, hi, category='carton'):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float); T = np.eye(4); T[:3, 3] = (lo+hi)/2
    return dict(id=name, pose=T.tolist(), size=(hi-lo).tolist(), category=category)

def tool_down_q(model, p, seed):
    """Tool-down configuration at TCP p, J5/J6 of the seed (numeric, FK-checked)."""
    from scipy.optimize import least_squares
    seed = np.asarray(seed, float)
    def res(x):
        q = seed.copy(); q[:4] = x; T = np.asarray(model.tcp(q), float)
        return np.r_[T[:3, 3]-p, T[:2, 2]*0.3]
    best = None
    for j1 in (seed[0], seed[0]-0.5, seed[0]+0.5):
        x0 = seed[:4].copy(); x0[0] = j1
        r = least_squares(res, x0, xtol=1e-12, ftol=1e-12)
        if best is None or r.cost < best.cost: best = r
    q = seed.copy(); q[:4] = best.x; T = np.asarray(model.tcp(q), float)
    ok = np.linalg.norm(T[:3, 3]-p) < 1e-5 and T[2, 2] < -0.99999
    return q, bool(ok)

def main():
    name = sys.argv[1]; scenarios = json.load(open(sys.argv[2]))
    direct = dict(DIRECT_ONLY, pilz_sent_path_ompl_fallback=False)
    pl, model, conf = build(make_config(name, direct))
    layout0 = [o for o in json.load(open(OUT/'base-ffbc/world.json')) if o['category'] in ('site_layout_cad', 'workspace_boundary')]
    out = open(OUT/name/'results.jsonl', 'a')
    for k, sc in enumerate(scenarios):
        d = sc.get('robot_dy', 0.); sx, sy = sc.get('stack_dx', 0.), sc.get('stack_dy', 0.)
        rel = np.array(sc.get('release_xy', [0.0719, -0.3042])) + [0., -d]     # release point is fixed in the layout
        height = sc.get('release_z', 0.20)
        world = copy.deepcopy(layout0)
        for o in world:
            if o['category'] == 'site_layout_cad' and not o['id'].endswith('part_006'): o['pose'][1][3] -= d
        for o in world:
            if o['id'].endswith('part_072'): o['pose'][1][3] -= sc.get('left_panel_out', 0.)
        off = np.array([sx, sy-d, 0.])
        ys = sc.get('columns_y', [-0.13, 0.02]); front = -0.665
        world.append(cuboid('sim_support', np.array([-0.99, -0.48, -0.14])+[0, off[1], 0], np.array([-0.62+off[0], 0.19+off[1], 0.30])))
        boxes = [sim_box(f'sim_c{i}', np.array([front-BOX[0]/2, y, 0.30+BOX[2]/2])+off, i) for i, y in enumerate(ys)]
        S, ok = tool_down_q(model, np.r_[rel, height], np.asarray(sc.get('seed_deg') and np.radians(sc['seed_deg']) or S_NOW))
        if 'j6_deg' in sc: S[5] = np.radians(sc['j6_deg'])
        row = dict({kk: vv for kk, vv in sc.items() if kk != 'targets'}, k=k, S_deg=np.degrees(S).round(1).tolist(), S_ok=ok, targets=[])
        if not ok:
            out.write(json.dumps(row)+'\n'); out.flush(); print(k, sc, 'NO_TOOL_DOWN_START'); continue
        pol = dict(pl.release_policy, position_xy_m=[float(rel[0]), float(rel[1])], start_height_m=float(height))
        if 'obs_deg' in sc:
            S = np.radians(sc['obs_deg']); pol = {kk: vv for kk, vv in pol.items() if kk not in ('j1', 'j1_basis')}; row['S_deg'] = sc['obs_deg']
        for i in sc.get('targets', [0]):
            box = boxes[i]
            world_t = world + [dict(id=b['id'], size=b['size_m'], pose=b['pose'], category='carton') for b in boxes]
            folder = OUT/name/f's{k:03d}-c{i}'; folder.mkdir(parents=True, exist_ok=True)
            failures = []; found = None; err = None; t0 = time.monotonic()
            pl.release_policy = dict(pol); pl.release_for = None; pl.q_release = None
            try:
                pl.deadline = t0+60.; pl.deadline_reference = t0
                pl.start_task_services(world_t, folder); pl.start_main_worker(folder); pl.acquire_workers(folder, [box])
                found = pl.bounded_search(S, world_t, box, folder, lambda t: None, lambda: False, failures, None)
                if pl.evidence is not None: pl.evidence.flush(timeout=60.)
            except Exception as e:
                err = f'{type(e).__name__}: {e}'[:300]
            finally:
                try: pl.release_workers(folder)
                except Exception as e: err = (err or '')+' | release '+str(e)[:100]
            t = dict(col=i, y=float(ys[i]+off[1]), ok=bool(found), s=round(time.monotonic()-t0, 1), err=err)
            if found:
                segs = {s['stage']: s for s in found['segments']}
                t['send'] = {s: round(v['prepared']['send_duration_s'], 1) for s, v in segs.items()}
                t['qa'] = np.degrees(segs['approach']['prepared']['points'][-1]['q']).round(1).tolist()
                t['qe'] = np.degrees(segs['detach']['prepared']['points'][-1]['q']).round(1).tolist()
                t['qr'] = np.degrees(segs['return']['prepared']['points'][-1]['q']).round(1).tolist()
                lay = (segs['return']['evidence']['planner'].get('loaded_payload_layout_clearance') or {})
                t['payload'] = [lay.get('status'), lay.get('min_lower_bound_m')]
            else:
                t['why'] = [str(f.get('reason'))[:260] for f in failures][:4]
            row['targets'].append(t)
            print(k, json.dumps(sc), 'col', i, 'OK' if found else 'FAIL', t.get('send') or t.get('why'), flush=True)
        out.write(json.dumps(row, ensure_ascii=False)+'\n'); out.flush()
    pl.close()

if __name__ == '__main__':
    main()
