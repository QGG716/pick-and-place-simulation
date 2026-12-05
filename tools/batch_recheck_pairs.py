"""Batch recheck on saved frame pairs (task 2026-12-05 round 2, section 2.1).

For each pair (batch-head record, a later frame of the same site after the head's
first carton was picked, the next carton's saved plan, the taken carton id):

- the free-space item of the local depth recheck with the 12-03 rule (taken space =
  the taken carton's padded collision envelope) and with the round-2 rule (taken
  space = the nominal measured box shrunk 10 mm, outside every remaining envelope);
- the complete recheck (every item) with the round-2 rule;
- synthetic changes rendered into the later frame (z-buffer, nearer wins): every
  remaining carton within 5 cm of the taken one moved 5 / 10 / 20 mm towards the
  vacated slot (its observed points shifted; the old surface stays as a ghost, so
  nothing becomes free), and a carton of the taken nominal size dropped into the
  slot (flush, recessed 20 mm, protruding 20 mm, tilted 10 deg, lowered onto the slot
  floor and turned 15 deg).

Offline only: no device, no worker, no plan, nothing executable.
Usage: PYTHONPATH=<tree>/src python -I tools/batch_recheck_pairs.py --config CFG --output OUT.json \
           --pair HEAD_DIR LATER_DIR PLAN_DIR TAKEN_ID [--pair ...]
"""
import argparse
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

from unloading_sim.workbench.single_carton import batch as B  # noqa: E402

DISTANCES_M = (.005, .010, .020)
ADJACENT_M = .05


def frame(folder):
    obs = json.loads((folder / 'observation.json').read_text())
    with np.load(folder / 'observation.npz', allow_pickle=False) as saved:
        rgb, depth = saved['rgb'], saved['depth']
    f = SimpleNamespace(observation_id=obs['observation_id'], rgb=rgb, depth=depth, intrinsics=obs['intrinsics'],
                        depth_scale_m=obs['depth_scale_m'])
    return SimpleNamespace(frame=f, q_start=tuple(obs['q_start']), world_camera=obs['T_world_camera']), obs


def masks(folder):
    with np.load(folder / 'segmentation.npz', allow_pickle=False) as saved:
        return [saved[f'mask_{i}'].astype(bool) for i in range(len(saved.files))]


def with_depth(observation, depth):
    f = SimpleNamespace(**vars(observation.frame)); f.depth = depth
    return SimpleNamespace(frame=f, q_start=observation.q_start, world_camera=observation.world_camera)


def render_points(observation, points):
    """Later frame with ``points`` (world) z-buffered in (nearer wins)."""
    f = observation.frame; d = f.depth.copy()
    u, v, z, inside = B.project(points, observation.world_camera, f.intrinsics, d.shape)
    raw = np.round(z[inside] / f.depth_scale_m).astype(np.int64)
    for uu, vv, zz in zip(u[inside], v[inside], raw):
        if zz > 0 and (d[vv, uu] == 0 or zz < d[vv, uu]):
            d[vv, uu] = zz
    return with_depth(observation, d)


def box_depth(observation, pose, size):
    """(raw depth (h, w) int64, hit mask) of an OBB ray-cast into the frame's camera."""
    f = observation.frame; h, w = f.depth.shape; i = f.intrinsics
    vv, uu = np.mgrid[0:h, 0:w]
    rays = np.stack([(uu - i['ppx']) / i['fx'], (vv - i['ppy']) / i['fy'], np.ones_like(uu, float)], -1).reshape(-1, 3)
    T = np.asarray(observation.world_camera, float); P = np.asarray(pose, float); half = np.asarray(size, float) / 2
    R = P[:3, :3].T @ T[:3, :3]                    # camera -> box frame
    o = P[:3, :3].T @ (T[:3, 3] - P[:3, 3])
    dirs = rays @ R.T
    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (-half - o) / dirs; t2 = (half - o) / dirs
    near = np.nanmax(np.minimum(t1, t2), axis=1); far = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (far >= near) & (near > 0)
    z = near * 1.0                                 # ray z component is 1 in the camera frame
    raw = np.where(hit, np.round(np.where(hit, z, 0.) / f.depth_scale_m), 0).astype(np.int64)
    return raw.reshape(h, w), hit.reshape(h, w)


def render_box(observation, pose, size, only=None):
    """Later frame with an OBB ray-cast in (nearer wins), optionally only inside the mask ``only``."""
    f = observation.frame
    raw, hit = box_depth(observation, pose, size)
    if only is not None:
        hit = hit & only
    d = f.depth.astype(np.int64)
    better = hit & ((d == 0) | (raw < d))
    d[better] = raw[better]
    return with_depth(observation, d.astype(f.depth.dtype)), int(hit.sum())


def synthetic_pick(head, mask, remaining):
    """The batch-head frame after the carton under ``mask`` was taken, as far as the frame can tell:
    its pixels (mask dilated 2 px) show the remaining cartons' NOMINAL measured boxes where a ray
    meets one (the exposed neighbour side face), else no return. Same camera as the head."""
    import cv2
    m = cv2.dilate(mask.astype('uint8'), np.ones((5, 5), 'uint8')) > 0
    f = head.frame; d = f.depth.copy(); d[m] = 0
    later = with_depth(head, d)
    for b in remaining:
        nominal = b.get('measured_box') or b
        later, _ = render_box(later, nominal['pose'], nominal['size_m'], only=m)
    return later, int(m.sum())


def rotate_about(pose, axis_world, angle, point):
    c, s = np.cos(angle), np.sin(angle); a = np.asarray(axis_world, float) / np.linalg.norm(axis_world)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    Rm = np.eye(3) + s * K + (1 - c) * K @ K
    out = np.asarray(pose, float).copy(); out[:3, :3] = Rm @ out[:3, :3]
    out[:3, 3] = Rm @ (out[:3, 3] - point) + point
    return out


def free_space(head, later, ctx, rule):
    rec, new = B.free_space_check(head, later, head.world_camera, later.world_camera, ctx['sweep'], ctx['world'],
                                  ctx['removed'], ctx['filter'], later.q_start, remaining=ctx['remaining'], taken_rule=rule)
    return {k: rec[k] for k in ('status', 'largest_new_region_px', 'new_pixels', 'sweep_points', 'taken_space_pixels',
                                'taken_space_largest_px', 'seen_free_pixels', 'seen_free_largest_px')}


def full(head, later, ctx):
    rec, _ = B.recheck(head, later, T_head=head.world_camera, T_current=later.world_camera, cycle_ok=dict(ok=True),
                       mask_next=ctx['mask_next'], taken_masks=ctx['taken_masks'], sweep=ctx['sweep'], predicted_world=ctx['world'],
                       removed=ctx['removed'], q_plan_start=later.q_start, q_current=later.q_start,
                       start_tolerance_rad=np.deg2rad(.02), start_hard_cap_rad=np.deg2rad(.5), self_filter=ctx['filter'],
                       remaining=ctx['remaining'])
    return dict(result=rec['result'], failed=rec['failed'], comparison=rec['items']['camera_pose']['comparison'],
                free_space=rec['items']['free_space']['status'], target_unchanged=rec['items']['target_unchanged']['status'])


def evaluate(head, later, ctx):
    return dict(legacy=free_space(head, later, ctx, B.TAKEN_RULE_LEGACY), new=free_space(head, later, ctx, B.TAKEN_RULE),
                recheck_new=full(head, later, ctx))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', required=True); ap.add_argument('--output', required=True)
    ap.add_argument('--pair', nargs=4, action='append', default=[], metavar=('HEAD', 'LATER', 'PLAN', 'TAKEN_ID'))
    ap.add_argument('--from-0f', help='0f output directory: every frame with a second carton planned, synthetic pick of the first')
    a = ap.parse_args()
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.single_carton.self_filter import RobotSelfFilter
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench import plan_record
    config = load(Path(a.config))
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    planner.build()
    self_filter = RobotSelfFilter(planner.init['parameters']['robot_description'], model)
    jobs = [(Path(h), Path(l), Path(p), i) for h, l, p, i in a.pair]
    if a.from_0f:
        for f in sorted(Path(a.from_0f).glob('*/batch-feasibility.json')):
            j = json.loads(f.read_text()); cartons = [c for c in j.get('cartons', []) if c.get('outcome') == 'PLAN_READY']
            if len(cartons) >= 2 and (f.parent / 'carton-2' / 'complete-plan.json').is_file():
                jobs.append((Path(j['record']), None, f.parent / 'carton-2', cartons[0]['target']))
    rows = []
    for head_dir, later_dir, plan_dir, taken_id in jobs:
        head, _ = frame(head_dir)
        boxes = json.loads((head_dir / 'geometry.json').read_text())['boxes']
        scene = json.loads((head_dir / 'site-scene.json').read_text())
        plan = plan_record.load(plan_dir / 'complete-plan.json')
        removed = [b for b in boxes if b['id'] == taken_id]
        if len(removed) != 1:
            raise SystemExit('TAKEN_ID_NOT_IN_HEAD_BOXES:' + taken_id)
        remaining = [b for b in boxes if b['id'] != taken_id]
        world = list(((plan.get('binding') or {}).get('physical_cycle') or {}).get('site_scene', {}).get('world') or scene['world'])
        world += [dict(id=b['id'], pose=b['pose'], size=b['size_m']) for b in remaining]
        mk = masks(head_dir)
        if later_dir is None:
            later, masked = synthetic_pick(head, mk[removed[0]['detection_index']], remaining)
        else:
            later, _ = frame(later_dir); masked = None
        nxt = plan['target']['detection_index']
        ctx = dict(sweep=B.plan_sweep(plan, self_filter, model), world=world, removed=removed, remaining=remaining, filter=self_filter,
                   mask_next=mk[nxt] if nxt < len(mk) else np.zeros(head.frame.depth.shape, bool),
                   taken_masks=[mk[removed[0]['detection_index']]] if removed[0]['detection_index'] < len(mk) else [])
        row = dict(head=head_dir.name, later='SYNTHETIC_PICK_OF_THE_HEAD_FRAME' if later_dir is None else later_dir.name,
                   synthetic_pick_pixels=masked, plan=str(plan_dir), taken=taken_id, next_target=plan['target']['id'],
                   j1_difference_deg=float(np.rad2deg(abs(later.q_start[0] - head.q_start[0]))),
                   observed=evaluate(head, later, ctx), synthetic=[])
        taken = removed[0]; nominal = taken.get('measured_box') or taken
        Tn = np.asarray(nominal['pose'], float); size = np.asarray(nominal['size_m'], float)
        pts, _, _ = B.backproject(later.frame, later.world_camera)
        centre = Tn[:3, 3]
        for b in remaining:
            # adjacent: the neighbour envelope's interval on every axis of the taken nominal box is within 5 cm of it
            local = (B._obb_corners(b['pose'], b['size_m']) - Tn[:3, 3]) @ Tn[:3, :3]
            gaps = np.maximum(0., np.maximum(local.min(axis=0) - size / 2, -size / 2 - local.max(axis=0)))
            if np.any(gaps > ADJACENT_M):
                continue
            own = B.inside_objects(pts, [dict(pose=b['pose'], size=b['size_m'])])
            direction = centre - np.asarray(b['pose'], float)[:3, 3]; direction[2] = 0.; direction /= max(1e-9, np.linalg.norm(direction))
            for d in DISTANCES_M:
                moved = render_points(later, pts[own] + direction * d)
                row['synthetic'].append(dict(kind='NEIGHBOUR_MOVED_TOWARDS_SLOT', neighbour=b['id'], distance_m=d,
                                             neighbour_is_next_target=b['id'] == plan['target']['id'], points=int(own.sum()),
                                             **evaluate(head, moved, ctx)))
        cam = np.asarray(later.world_camera, float)[:3, 3]
        normal_axis = int(np.argmax(np.abs(Tn[:3, :3].T @ (cam - centre))))
        toward = Tn[:3, normal_axis] * np.sign(Tn[:3, normal_axis] @ (cam - centre))
        lateral = np.cross([0., 0., 1.], toward); lateral /= max(1e-9, np.linalg.norm(lateral))
        drops = [('FLUSH', Tn), ('RECESSED_20MM', None), ('PROTRUDING_20MM', None), ('TILTED_10DEG', None), ('LOWERED_TURNED_15DEG', None)]
        for name, pose in drops:
            if name == 'RECESSED_20MM':
                pose = Tn.copy(); pose[:3, 3] -= toward * .02
            elif name == 'PROTRUDING_20MM':
                pose = Tn.copy(); pose[:3, 3] += toward * .02
            elif name == 'TILTED_10DEG':
                pose = rotate_about(Tn, lateral, np.deg2rad(10.), centre)
            elif name == 'LOWERED_TURNED_15DEG':
                pose = rotate_about(Tn, [0., 0., 1.], np.deg2rad(15.), centre); pose[:3, 3] -= np.array([0., 0., .01])
            dropped, hits = render_box(later, pose, size)
            row['synthetic'].append(dict(kind='CARTON_DROPPED_INTO_SLOT', variant=name, rendered_pixels=hits, **evaluate(head, dropped, ctx)))
        rows.append(row)
    real = [r for r in rows if r['synthetic_pick_pixels'] is None]; picks = [r for r in rows if r['synthetic_pick_pixels'] is not None]
    def counts(sel):
        out = dict(rows=len(sel), observed_legacy_fail=sum(r['observed']['legacy']['status'] == 'FAIL' for r in sel),
                   observed_new_fail=sum(r['observed']['new']['status'] == 'FAIL' for r in sel),
                   observed_new_recheck_fail=sum(r['observed']['recheck_new']['result'] == 'FAIL' for r in sel))
        by = {}
        for r in sel:
            if r['observed']['new']['status'] == 'FAIL':
                continue                                   # detection is judged only on a passing baseline
            for s in r['synthetic']:
                key = s['kind'] + ':' + str(s.get('variant') or s.get('distance_m')) + (':NEXT_TARGET' if s.get('neighbour_is_next_target') else '')
                c = by.setdefault(key, dict(cases=0, new_free_space_fail=0, new_recheck_fail=0, legacy_fail=0))
                c['cases'] += 1; c['new_free_space_fail'] += s['new']['status'] == 'FAIL'
                c['new_recheck_fail'] += s['recheck_new']['result'] == 'FAIL'; c['legacy_fail'] += s['legacy']['status'] == 'FAIL'
        out['synthetic_on_passing_baseline'] = by
        return out
    summary = dict(real_pairs=counts(real), synthetic_pick=counts(picks), pairs=len(rows),
                   observed_legacy_fail=sum(r['observed']['legacy']['status'] == 'FAIL' for r in rows),
                   observed_new_fail=sum(r['observed']['new']['status'] == 'FAIL' for r in rows),
                   synthetic=len([s for r in rows for s in r['synthetic']]),
                   synthetic_new_free_space_fail=sum(s['new']['status'] == 'FAIL' for r in rows for s in r['synthetic']),
                   synthetic_new_recheck_fail=sum(s['recheck_new']['result'] == 'FAIL' for r in rows for s in r['synthetic']),
                   synthetic_legacy_fail=sum(s['legacy']['status'] == 'FAIL' for r in rows for s in r['synthetic']))
    out = dict(schema='eco65_batch_recheck_pairs_v1', taken_rule=B.TAKEN_RULE, legacy_rule=B.TAKEN_RULE_LEGACY,
               shrink_m=B.TAKEN_INNER_SHRINK_M, summary=summary, rows=rows, scope='OFFLINE_SAVED_FRAMES_NOT_EXECUTABLE',
               physical_result='NOT_RUN')
    Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False, default=str))
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    main()
