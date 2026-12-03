"""0e (2026-12-03): is the previous carton's drop envelope in the camera view at the observation pose?

For each saved plan (field complete-plan.json or replay complete-plan-NOT-EXECUTABLE.json + its observation):
the released carton object of the empty-return world (the drop envelope the return is planned with), and the
union over every release-region grid point of the same carton dropped straight down onto the record's world
(cycle_structure.landing_pose, the planner's own rule). Dense surface samples of each box are projected with the
record's own T_world_camera (camera on link_1: the next observation at the same J1 sees the same view) and the
colour/depth intrinsics (aligned to colour). Classes: NOT_VISIBLE (no sample in front of the camera inside the
image), PARTIALLY_VISIBLE, VISIBLE (every sample inside). Also counts samples not occluded by the recorded depth
(measured depth >= predicted - 2 cm or no return). Read-only; no device.
Usage: python drop_visibility.py RECORD_DIR [...] --output OUT.json
"""
import argparse, json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'src'))
from unloading_sim.workbench.single_carton import cycle_structure


def resolve(doc, node):
    if isinstance(node, dict) and set(node) == {'$same_as'}:
        cur = doc
        for part in node['$same_as'].strip('/').split('/'):
            cur = cur[int(part)] if isinstance(cur, list) else cur[part]
        return resolve(doc, cur)
    return node


def box_samples(pose, size, n=9):
    T = np.asarray(pose, float); h = np.asarray(size, float) / 2
    g = np.linspace(-1, 1, n); pts = []
    for axis in range(3):
        for s in (-1, 1):
            a, b = [i for i in range(3) if i != axis]
            for u in g:
                for v in g:
                    p = np.zeros(3); p[axis] = s; p[a] = u; p[b] = v; pts.append(p * h)
    pts = np.array(pts)
    return (T[:3, :3] @ pts.T).T + T[:3, 3]


def project(points, T_wc, intr, depth):
    P = (np.linalg.inv(np.asarray(T_wc, float)) @ np.c_[points, np.ones(len(points))].T).T[:, :3]
    z = P[:, 2]; front = z > 0.05
    u = np.where(front, intr['fx'] * P[:, 0] / np.where(front, z, 1) + intr['ppx'], -1)
    v = np.where(front, intr['fy'] * P[:, 1] / np.where(front, z, 1) + intr['ppy'], -1)
    inside = front & (u >= 0) & (u < intr['width']) & (v >= 0) & (v < intr['height'])
    unoccluded = np.zeros(len(points), bool)
    if depth is not None:
        for i in np.flatnonzero(inside):
            d = float(depth[int(v[i]), int(u[i])]) * 0.001
            unoccluded[i] = d == 0 or d >= z[i] - 0.02
    return dict(samples=int(len(points)), in_front=int(front.sum()), in_image=int(inside.sum()),
                in_image_not_occluded=int(unoccluded.sum()),
                pixel_bbox=None if not inside.any() else [float(u[inside].min()), float(v[inside].min()),
                                                          float(u[inside].max()), float(v[inside].max())],
                camera_z_m=[float(z.min()), float(z.max())])


def classify(p):
    if p['in_image'] == 0: return 'NOT_VISIBLE'
    return 'VISIBLE' if p['in_image'] == p['samples'] else 'PARTIALLY_VISIBLE'


def one(folder):
    folder = Path(folder)
    plan_file = next((folder / n for n in ('complete-plan.json', 'complete-plan-NOT-EXECUTABLE.json') if (folder / n).exists()), None)
    if plan_file is None: return dict(record=str(folder), error='NO_COMPLETE_PLAN')
    doc = json.loads(plan_file.read_text()); plan = doc['plan']
    obs_dir = folder
    if not (folder / 'observation.json').exists():
        rep = json.loads((folder / 'replay-report.json').read_text()) if (folder / 'replay-report.json').exists() else {}
        src = rep.get('record')
        obs_dir = Path(src) if src else folder
    obs = json.loads((obs_dir / 'observation.json').read_text())
    depth = np.load(obs_dir / 'observation.npz')['depth'] if (obs_dir / 'observation.npz').exists() else None
    seg = [s for s in plan['segments'] if s['stage'] == 'return_empty'][0]
    world = [resolve(doc['plan'], o) for o in seg['package']['evidence']['context']['world']]
    carton = [o for o in world if o.get('category') == 'released_carton'][0]
    T_wc = obs['T_world_camera']; intr = obs['intrinsics']
    out = dict(record=str(folder), observation_id=obs['observation_id'], camera_position_m=np.asarray(T_wc)[:3, 3].round(4).tolist(),
               q_start_j1_deg=float(np.rad2deg(obs['q_start'][0])))
    p = project(box_samples(carton['pose'], carton['size']), T_wc, intr, depth)
    out['planned_drop_envelope'] = dict(pose_xyz_m=np.asarray(carton['pose'])[:3, 3].round(4).tolist(), size_m=carton['size'],
                                        projection=p, visibility=classify(p))
    rp = plan['release_pose']; region = rp['position_region']
    others = [o for o in world if o.get('category') != 'released_carton']
    used = seg_point = None
    for s_ in plan['segments']:
        rr = ((s_['package'].get('evidence') or {}).get('planner') or {}).get('release_region')
        if rr: used = rr['point']
    if used is None: used = rp['evidence']['release_region']['configured_point']
    drop = seg['package']['evidence']['released_carton']['released_carton_in_return_world']['drop_m']
    xs = np.arange(region['x_m'][0], region['x_m'][1] + 1e-9, region['step_m']); ys = np.arange(region['y_m'][0], region['y_m'][1] + 1e-9, region['step_m'])
    union = []; heights = []
    for x in xs:
        for y in ys:
            T = np.asarray(carton['pose'], float).copy(); T[0, 3] += x - used[0]; T[1, 3] += y - used[1]; T[2, 3] += drop
            union.append(box_samples(T, carton['size']))          # at the release, before the drop
            try: L, ev = cycle_structure.landing_pose(T, carton['size'], others)
            except ValueError: continue
            union.append(box_samples(L, carton['size'])); heights.append(ev['drop_m'])
    out['release_point_used'] = used
    if union:
        p = project(np.vstack(union), T_wc, intr, depth)
        out['region_drop_union'] = dict(grid_points=int(len(xs) * len(ys)), includes='carton at the release pose and after the drop, every grid point', drop_m=[min(heights), max(heights)], projection=p, visibility=classify(p))
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('records', nargs='+'); ap.add_argument('--output')
    a = ap.parse_args()
    res = [one(r) for r in a.records]
    text = json.dumps(dict(schema='eco65_drop_visibility_0e_v1', results=res), ensure_ascii=False, indent=1)
    if a.output: Path(a.output).write_text(text)
    for r in res:
        print(r.get('record')[-40:], r.get('error') or (r['planned_drop_envelope']['visibility'], r['planned_drop_envelope']['projection']['in_image'],
              r.get('region_drop_union', {}).get('visibility'), r.get('region_drop_union', {}).get('projection', {}).get('in_image'),
              r['planned_drop_envelope']['projection']['camera_z_m']))
