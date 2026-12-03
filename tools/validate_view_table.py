"""Offline validation of the user's observation view table (task 2026-12-03 step 6f, B4/B8).

Every check is planning or geometry only: no device, nothing executable. A view
that fails any check is reported and must not be enabled.

Per view:
  1. format and official joint bounds (single_carton.view_table.load);
  2. left/right labels against "facing the stack" (view_table.left_right_check;
     a mismatch stops: ask the user);
  3. the arm in the camera image: robot and tool collision solids (world AABBs at
     the view pose, a conservative over-estimate) projected into the camera,
     fraction of the image they may cover;
  4. clearance to the static layer: native validate of the view pose in the
     record's frozen world (STEP layout, side panels, workspace, observed objects);
  5. the stack area the camera sees: lateral span of the image on the stack
     front plane (``--stack-plane-x``) between ``--stack-z`` limits;
  6. approach and loaded transfer from the view: a full plan of every measured
     box of the record from this view (the record's frozen scene); reports
     whether the approach and the loaded segment are direct (Pilz, no via, no OMPL);
  7. empty moves between views: native joint-line checks in the record's world.

Usage: python tools/validate_view_table.py TABLE.json --config CFG --record RECORD --output OUT.json
       [--facing -1 0] [--stack-plane-x -0.6] [--stack-z 0 0.8] [--skip-plans]
"""
import argparse
import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

from unloading_sim.workbench.contracts import Stamp  # noqa: E402
from unloading_sim.workbench.controlled.trajectory import Authority  # noqa: E402
from unloading_sim.workbench.coordinates import Installation, CoordinateModel, Extrinsics, apply_field_correction  # noqa: E402
from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA  # noqa: E402
from unloading_sim.workbench.single_carton.config import load  # noqa: E402
from unloading_sim.workbench.single_carton.planner import SinglePlanner  # noqa: E402
from unloading_sim.workbench.single_carton.self_filter import RobotSelfFilter  # noqa: E402
from unloading_sim.workbench.single_carton import view_table as V  # noqa: E402


def image_cover(solids, T_wc, intr):
    """Fraction of the image possibly covered by the solids' world AABBs (convex hull of projected corners)."""
    import cv2
    h, w = int(intr['height']), int(intr['width'])
    mask = np.zeros((h, w), np.uint8)
    Tc = np.linalg.inv(np.asarray(T_wc, float))
    for s in solids:
        lo, hi = np.asarray(s['lower']), np.asarray(s['upper'])
        corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        P = (Tc[:3, :3] @ corners.T).T + Tc[:3, 3]
        if np.all(P[:, 2] <= 1e-3):
            continue
        P = P[P[:, 2] > 1e-3]
        uv = np.c_[intr['fx'] * P[:, 0] / P[:, 2] + intr['ppx'], intr['fy'] * P[:, 1] / P[:, 2] + intr['ppy']]
        hull = cv2.convexHull(np.clip(uv, -1e5, 1e5).astype(np.float32)).astype(np.int32)
        cv2.fillConvexPoly(mask, hull, 1)
    return float(mask.mean())


def stack_span(T_wc, intr, left_axis, plane_x, z_lo, z_hi):
    """Lateral (left-positive) span of the image rays hitting the plane x = plane_x between z_lo and z_hi."""
    T = np.asarray(T_wc, float); o = T[:3, 3]; spans = []
    for u in np.linspace(0, intr['width'] - 1, 33):
        for v in np.linspace(0, intr['height'] - 1, 25):
            d = T[:3, :3] @ np.array([(u - intr['ppx']) / intr['fx'], (v - intr['ppy']) / intr['fy'], 1.])
            if abs(d[0]) < 1e-9:
                continue
            t = (plane_x - o[0]) / d[0]
            if t <= 0:
                continue
            p = o + t * d
            if z_lo <= p[2] <= z_hi:
                spans.append(float(np.dot(p[:2], left_axis)))
    return None if not spans else [min(spans), max(spans)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('table'); ap.add_argument('--config', required=True); ap.add_argument('--record', required=True)
    ap.add_argument('--output', required=True); ap.add_argument('--facing', type=float, nargs=2, default=[-1., 0.])
    ap.add_argument('--stack-plane-x', type=float, default=-0.6); ap.add_argument('--stack-z', type=float, nargs=2, default=[0., .8])
    ap.add_argument('--skip-plans', action='store_true')
    a = ap.parse_args()
    out = Path(a.output); work = out.parent / (out.stem + '-work'); work.mkdir(parents=True, exist_ok=True)
    config = load(Path(a.config)); config['record_root'] = str(work / 'workers')
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    calibration = apply_field_correction(Extrinsics.load(config['camera_extrinsics']), config.get('camera_extrinsics_field_correction'))
    bounds = [tuple(x) for x in np.asarray(model.robot.joint_limits, float)]
    report = dict(schema='eco65_view_table_validation_v1', table=str(Path(a.table).resolve()), record=str(Path(a.record).resolve()),
                  scope='OFFLINE_PLANNING_AND_GEOMETRY_ONLY_NOT_EXECUTABLE', views=[])
    try:
        table = V.load(Path(a.table), bounds)
    except ValueError as e:
        report.update(result='FAIL', format=str(e)); out.write_text(json.dumps(report, indent=1, ensure_ascii=False)); print(e); return
    camera_at = lambda q: model.camera(q, calibration)['T_world_camera']
    try:
        report['left_right'] = V.left_right_check(table, camera_at, a.facing)
    except ValueError as e:
        report['left_right'] = dict(result='FAIL_ASK_USER', reason=str(e))
    record = Path(a.record)
    obs = json.loads((record / 'observation.json').read_text()); intr = obs['intrinsics']
    geometry = json.loads((record / 'geometry.json').read_text()); boxes = geometry['boxes']
    scene = json.loads((record / 'site-scene.json').read_text())
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    planner.build()
    self_filter = RobotSelfFilter(planner.init['parameters']['robot_description'], model)
    left = np.array([-a.facing[1], a.facing[0]]) / np.linalg.norm(a.facing)
    world = json.loads(json.dumps(scene['world'])) + [dict(id=b['id'], size=b['size_m'], pose=b['pose'], category='carton') for b in boxes]
    try:
        planner.start_task_services(world, work); planner.start_main_worker(work); planner.acquire_workers(work, boxes[:1])
        from unloading_sim.workbench.single_carton.geometry import contact_candidates
        box = boxes[0]; candidate = contact_candidates(box, planner.source['tool'], config['topology'], config.get('contact_search'))[0]
        for v in table['views']:
            q = np.asarray(v['q_rad'], float); T = camera_at(q); row = dict(name=v['name'], label=v['label'], q_deg=v['q_deg'])
            row['arm_image_cover_fraction'] = image_cover(self_filter.world_solids(q), T, intr)
            check = planner.native_call(dict(planner.context(list(q), world, box, candidate, 'return_empty'), op='validate'), work,
                                        'view-' + v['name'] + '-static', 120)
            row['static_clearance'] = dict(valid=bool(check.get('native_valid') and check.get('legacy_intersection_valid')),
                                           failure=check.get('failure'))
            row['stack_lateral_span_m'] = stack_span(T, intr, left, a.stack_plane_x, *a.stack_z)
            row['result'] = 'PASS' if row['static_clearance']['valid'] and row['arm_image_cover_fraction'] < .05 else 'FAIL'
            report['views'].append(row)
        moves = []
        for i, va in enumerate(table['views']):
            for vb in table['views'][i + 1:]:
                line = planner.joint_line_check(planner.context(va['q_rad'], world, box, candidate, 'return_empty'),
                                                np.asarray(va['q_rad']), np.asarray(vb['q_rad']), work, f"view-move-{va['name']}-{vb['name']}")
                moves.append(dict(a=va['name'], b=vb['name'], direct=bool(line['clear']), failure=None if line['clear'] else line.get('failure')))
        report['view_moves'] = moves
    finally:
        planner.release_workers(work)
    if not a.skip_plans:
        for row, v in zip(report['views'], table['views']):
            plans = []
            for b in boxes:
                folder = work / f"plan-{v['name']}-{b['detection_index']}"; folder.mkdir(exist_ok=True)
                q = list(v['q_rad'])
                observation = SimpleNamespace(q_start=tuple(q), world_tcp_start=model.tcp(np.asarray(q)).tolist(),
                                              frame=SimpleNamespace(stamp=Stamp.receive(), observation_id=scene['observation_id']),
                                              robot_sample={'source': 'LIVE'},
                                              metadata=lambda: dict(observation_id=scene['observation_id'], source='OFFLINE_VIEW_TABLE_VALIDATION'))
                started = time.monotonic()
                try:
                    plan = planner.plan_cycle(observation, boxes, folder, lambda _: None, [b['detection_index']], lambda: False, scene=scene)
                    segs = {s['stage']: s['package']['evidence'].get('planner', {}) for s in plan['segments']}
                    direct = lambda p: p.get('pipeline_id') != 'ompl' and not p.get('approach_via') and not p.get('via')
                    plans.append(dict(box=b['detection_index'], result='PLAN_READY', planning_s=time.monotonic() - started,
                                      approach_direct=direct(segs.get('approach', {})),
                                      loaded_direct=all(direct(segs[k]) for k in segs if k in ('transfer', 'detach_transfer'))))
                except Exception as e:
                    plans.append(dict(box=b['detection_index'], result='NO_PLAN', reason=f'{type(e).__name__}: {e}'[:400],
                                      planning_s=time.monotonic() - started))
                finally:
                    planner.authority.invalidate()
            row['plans'] = plans
    planner.close()
    report['result'] = 'PASS' if all(r['result'] == 'PASS' for r in report['views']) and 'result' not in report.get('left_right', {}) else 'FAIL'
    out.write_text(json.dumps(report, indent=1, ensure_ascii=False, default=str))
    print(json.dumps(dict(result=report['result'], views=[{k: r.get(k) for k in ('name', 'label', 'result', 'arm_image_cover_fraction', 'stack_lateral_span_m')}
                                                           for r in report['views']]), ensure_ascii=False))


if __name__ == '__main__':
    main()
