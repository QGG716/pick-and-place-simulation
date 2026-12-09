"""Offline simulation: unload one full face with the current field cycle, top suction added and the release
destination chosen per carton (transverse belt first, longitudinal belt as fallback). User 2026-12-09:
"一是加入顶吸，二是按'改正后的分层大致是这样'，看能否把一面箱子都卸完".

User decisions of 2026-12-09 used here:
* "CAD 底脚底面": the ground (and the stack's floor) is the CAD feet bottom, CAD Y -0.111 = base z -0.789; the lift
  range "顶板离地 400-1000 mm" is measured from it (``release_strategy.transverse.lift_range.ground_cad_y_m``).
* "夹到行程内": a top-face grip released onto the transverse belt takes the belt at its rest bottom - 5 cm, clamped
  into the lift range (``release_strategy.transverse.top_suction.lift = CLAMP_TO_RANGE``); a front grip keeps the
  unchanged synchronisation (belt = bottom after the pull - 5 cm, never clamped).

Everything else comes from the configuration given (default: the offline plan A variant of task 2026-12-07), i.e.
the field cycle: observation start, approach / contact / straight detach, plan A (lift at H_sync, carton slid or
carried onto the transverse belt, attitude kept) or plan B (lift home, tool-down release in the longitudinal region),
empty return to the observation start with the round's J1. Every check, clearance and limit is the planner's.

Scene: the field STEP layer as planning loads it (no belt flattened or raised; the lift at the configured home
height, plan A moves it), workspace lower bound at the floor; the stack is the 2026-12-07 field carton
175 x 133 x 113 mm, length-width face toward the robot (``simulate_eco65_face_unloading.stack_specs``,
LONG_HORIZONTAL: 3 columns between the side panels, layers from the floor to under the top cover), its front face
``--gap-m`` in front of the scissor lift's -X end (user minimum 20 mm, 2026-11-27). Each carton is a fully known
cuboid (no camera); its box is framed on the gripped face (front: +X face, top: +Z face; the native binding needs the
gripped face as the box's local +Z).

Per carton (order: highest layer first, middle, left, right, the continuous-job order; a carton with another one still
on top of it is not attempted; a carton that cannot be planned stays as an obstacle):
  1. plan A with the preferred grip, 2. plan A with the other grip, 3. plan B preferred, 4. plan B other.
Grip preference as the user's 2026-11-27 rule "上层优先正吸，中下层优先顶吸，不行再正吸" (upper third of the layers
front first, others top first; the implementer's split of "上层 / 中下层" as in 2026-11-28).

Offline only: no device, no permit, no motion or valve command; plan A results stay not executable (no lift command).
"""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(ROOT / 'tools'))
from unloading_sim.workbench.single_carton.config import load  # noqa: E402
import simulate_eco65_face_unloading as face  # noqa: E402

REQUEST = '一是加入顶吸，二是按"改正后的分层大致是这样"，看能否把一面箱子都卸完（2026-12-09）'
GROUND_CAD_Y_M = -0.111          # user decision 2026-12-09 "CAD 底脚底面" (= face.FLOOR_Z -0.789 in base)
GROUND_BASIS = ('User decision 2026-12-09 "CAD 底脚底面" (full-face simulation): the ground is the CAD feet bottom, CAD Y '
                '-0.111 = base z -0.789, where the first CAD revision also stood its cartons; not measured')
TOP_SUCTION = dict(lift='CLAMP_TO_RANGE',
                   basis='User decision 2026-12-09 "夹到行程内": a top-face grip is lifted straight up and carried onto the '
                         'transverse belt; the belt takes the rest bottom - 5 cm, clamped into the lift range; released 5 cm '
                         'above the belt')
TOP_CONTACT = dict(mode='TOP_FACE_CENTER_LONG_SIDE_ALONG_FACE_LENGTH', long_side_toward=['+Y', '-Y', '+X', '-X'],
                   max_normal_from_z_deg=20.,
                   basis='User decision 2026-12-09 "加入顶吸": top-face grip, array centre at the face centre, its long side '
                         'along the carton length (2026-11-28 simulation rule); both directions of the long side tried')


def sim_box(spec, grip, index):
    """face.sim_box with the grip named as the planner names it."""
    return face.sim_box(spec, 'FRONT' if grip == 'FRONT' else 'TOP', index)


def preference(spec, layers):
    return list(face.preference(spec, layers))


def bottom_z(spec):
    return float(spec['centre'][2] - face.extent_of(spec)[2] / 2)


def build_parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default='outputs/workbench/single_carton.offline_transverse_sync_plan_a_20261208.json')
    p.add_argument('--gap-m', type=float, default=0.020, help='stack front to scissor -X end (user minimum 0.020)')
    p.add_argument('--budget-s', type=float, default=180., help='planning deadline per attempt (plan x grip)')
    p.add_argument('--ompl-budget-s', type=float, default=5., help='OMPL fallback budget (field file 5 s)')
    p.add_argument('--only', help='comma-separated carton ids (others stay as obstacles; on-top rule still applies)')
    p.add_argument('--layer', type=int, help='plan only this layer')
    p.add_argument('--start-layer', type=int, help='cartons above this layer count as already unloaded')
    p.add_argument('--max-cartons', type=int)
    p.add_argument('--grips', default='FRONT,TOP', help='grips tried (FRONT, TOP); order per carton by the layer rule')
    p.add_argument('--plans', default='A,B', help='release plans in order (A = transverse, B = longitudinal)')
    p.add_argument('--output', required=True)
    return p


def site_config(a, out):
    """The configuration of the simulation: the given file with the two 2026-12-09 decisions and the sim scene bounds."""
    cfg = json.loads(Path(a.config).read_text(encoding='utf-8'))
    bounds = [[-1.0, -0.8, face.FLOOR_Z - 0.001], [0.8, 0.8, 1.3]]
    site = json.loads((ROOT / cfg['site_scene']).read_text(encoding='utf-8'))
    site.update(workspace_bounds_m=bounds, workspace_bounds_source=cfg['site_scene'],
                workspace_bounds_basis='SIMULATION 2026-12-09: field x / y bounds, lower bound at the floor (CAD feet '
                                       'bottom, user decision 2026-12-09) so the full face from the floor up is inside')
    site_path = out / 'sim-site.json'; site_path.write_text(json.dumps(site, ensure_ascii=False, indent=1), encoding='utf-8')
    cfg['site_scene'] = str(site_path.relative_to(ROOT))
    cfg.pop('debug_near_target_obstacles', None)
    rs = cfg['release_strategy']
    rs['transverse']['lift_range'] = dict(rs['transverse']['lift_range'], ground_cad_y_m=GROUND_CAD_Y_M, ground_basis=GROUND_BASIS)
    rs['transverse']['top_suction'] = dict(TOP_SUCTION)
    cfg['contact_search'] = dict(cfg['contact_search'], top_contact=dict(TOP_CONTACT))
    cfg['native_ompl_budget_s'] = a.ompl_budget_s
    cfg['native_ompl_budget_basis'] = f'SIMULATION 2026-12-09: OMPL fallback budget {a.ompl_budget_s} s (a search setting only)'
    path = out / 'sim-config.json'; path.write_text(json.dumps(cfg, ensure_ascii=False, indent=1), encoding='utf-8')
    return path, bounds, cfg


def strategy_summary(folder, box_id):
    """Plan A / plan B status and reasons from the attempt's release-strategy record."""
    try:
        d = json.loads((folder / (box_id + '-release-strategy.json')).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None
    a = d.get('plan_a') or {}; b = d.get('plan_b') or {}
    groups = [dict(h_m=g.get('h_m'), belt_top_z_m=g.get('belt_top_z_m'), z_b_m=g.get('z_b_release_m'), grasp=g.get('grasp'),
                   lift=g.get('lift'), top_plate_above_ground_mm=g.get('top_plate_above_ground_mm')) for g in a.get('groups') or []]
    reasons = [dict(code=r.get('code'), stage=r.get('stage'), cause=r.get('cause'), pair=r.get('pair'), reason=str(r.get('reason'))[:240])
               for r in (a.get('reasons') or [])][:6]
    return dict(plan_a=dict(status=a.get('status'), groups=groups, reasons=reasons, release=a.get('release')),
                plan_b=dict(status=b.get('status')))


def main():
    a = build_parser().parse_args()
    if a.gap_m < .020 - 1e-9: raise SystemExit('GAP_BELOW_USER_MINIMUM_20_MM')
    grips = [g for g in a.grips.split(',') if g]; plans = [p for p in a.plans.split(',') if p]
    if not set(grips) <= {'FRONT', 'TOP'} or not grips: raise SystemExit('GRIPS: FRONT, TOP')
    if not set(plans) <= {'A', 'B'} or not plans: raise SystemExit('PLANS: A, B')
    out = Path(a.output).resolve(); out.mkdir(parents=True, exist_ok=False)
    path, bounds, cfg = site_config(a, out)
    conf = load(path)
    from unloading_sim.workbench.single_carton.site_layout import load_layout
    world0 = deepcopy(load_layout(conf, ROOT)['world'])
    end_x = face.scissor_end_x(world0); front_x = end_x - a.gap_m
    specs, grid = face.stack_specs(front_x, 0, 'LONG_HORIZONTAL', face.CARTON_SIZE_LWH, face.MIN_COLUMN_GAP_M)
    blocked = {}
    for s in specs:
        lo = np.asarray(s['centre']) - face.extent_of(s) / 2; hi = np.asarray(s['centre']) + face.extent_of(s) / 2
        hits = [o['id'] for o in world0 if np.all(face.extent(o)[1] > lo + 1e-6) and np.all(face.extent(o)[0] < hi - 1e-6)]
        if hits: blocked[s['id']] = hits
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    inst = Installation.load(conf['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
    pl = SinglePlanner(conf, load_mapping(conf['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    pl.build()
    q0 = np.deg2rad(np.asarray(cfg['observation_start']['q_deg'], float)); q = q0.copy()
    remaining = {s['id']: s for s in specs if s['id'] not in blocked and (a.start_layer is None or s['layer'] <= a.start_layer)}
    todo = face.order([s for s in specs if s['id'] in remaining])
    if a.only: todo = [s for s in todo if s['id'] in a.only.split(',')]
    if a.layer: todo = [s for s in todo if s['layer'] == a.layer]
    if a.max_cartons: todo = todo[:a.max_cartons]
    print(json.dumps(dict(scissor_end_x_m=end_x, stack_front_x_m=front_x, grid={k: grid[k] for k in ('columns', 'layers', 'column_gap_m')},
                          cartons=len(specs), blocked=sorted(blocked), todo=len(todo)), ensure_ascii=False), flush=True)
    summary = []; started = time.monotonic(); search_contact = deepcopy(pl.site['contact_search'])
    try:
        for n, spec in enumerate(todo):
            row = dict(id=spec['id'], layer=spec['layer'], column=spec['column'], centre=spec['centre'], extent_m=face.extent_of(spec).tolist(),
                       bottom_z_m=bottom_z(spec), bottom_above_ground_mm=round((bottom_z(spec) - face.FLOOR_Z) * 1000, 1),
                       q_start=q.tolist(), attempts=[])
            above = face.on_top(spec, remaining)
            if above:
                row.update(result='NOT_ATTEMPTED_CARTON_ON_TOP', on_top=above); summary.append(row)
                print(f'[{n + 1}/{len(todo)}] {spec["id"]} skipped: {above} on top', flush=True)
                (out / 'progress.json').write_text(json.dumps(summary, ensure_ascii=False, indent=1), encoding='utf-8'); continue
            order = [g for g in preference(spec, grid['layers']) if g in grips]
            row['grip_preference'] = order
            others = [face.obstacle(o) for o in remaining.values() if o['id'] != spec['id']]
            world = deepcopy(world0) + face.walls(bounds) + others
            found = None
            for plan in plans:
                for grip in order:
                    box = sim_box(spec, grip, n)
                    world_t = world + [dict(id=box['id'], size=box['size_m'], pose=box['pose'], category='carton')]
                    folder = out / f'{n:02d}-{spec["id"]}-{plan.lower()}-{grip.lower()}'; folder.mkdir()
                    pl.site['contact_search'] = deepcopy(search_contact)
                    pl.strategy_plans = (plan,); pl.q_release = None; pl.release_for = None
                    failures = []; t0 = time.monotonic(); error = None; got = None
                    print(f'[{n + 1}/{len(todo)}] {spec["id"]} plan {plan} {grip} (bottom {row["bottom_above_ground_mm"]:.0f} mm above ground)', flush=True)
                    progress = lambda text, t0=t0: print(f'  [{time.monotonic() - t0:6.1f}s] {text}', flush=True)
                    try:
                        pl.deadline = time.monotonic() + a.budget_s; pl.deadline_reference = time.monotonic()
                        pl.start_task_services(world_t, folder); pl.start_main_worker(folder); pl.acquire_workers(folder, [box])
                        got = pl.bounded_search(q, world_t, box, folder, progress, lambda: False, failures, None)
                        if pl.evidence is not None: pl.evidence.flush(timeout=60.)
                    except Exception as e:   # recorded; the next attempt / carton continues
                        import traceback
                        error = f'{type(e).__name__}: {e}'[:800]; (folder / 'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
                    finally:
                        try: pl.release_workers(folder)
                        except Exception as e: error = (error or '') + f' | release_workers {type(e).__name__}: {e}'[:300]
                    (folder / 'planning-failures.json').write_text(json.dumps(failures, ensure_ascii=False, indent=1, default=str), encoding='utf-8')
                    attempt = dict(plan=plan, grip=grip, seconds=round(time.monotonic() - t0, 2), success=got is not None, error=error,
                                   strategy=strategy_summary(folder, box['id']),
                                   failures=[dict(candidate=f.get('candidate'), reason=str(f.get('reason'))[:400]) for f in failures][:8])
                    try:
                        cands = json.loads((folder / (box['id'] + '-candidates.json')).read_text(encoding='utf-8'))
                        attempt['contacts'] = [dict(index=c.get('index'), sealing=len(c.get('active_ids') or []),
                                                    tcp_m=np.asarray(c['tcp_pose'])[:3, 3].round(4).tolist()) for c in cands]
                    except (OSError, ValueError, KeyError): pass
                    if got is not None:
                        segs = got['segments']
                        attempt['motion_s'] = round(sum(len(s['prepared']['points']) for s in segs) * 0.005, 2)
                        attempt['segments'] = [dict(stage=s['stage'], seconds=round(len(s['prepared']['points']) * 0.005, 2)) for s in segs]
                        try: attempt['posture'] = face.plan_posture(pl, got)
                        except Exception as e: attempt['posture_error'] = f'{type(e).__name__}: {e}'
                        (folder / 'plan.json').write_text(json.dumps({k: v for k, v in got.items() if k != 'plan_a'} | dict(
                            plan_a={k: v for k, v in (got.get('plan_a') or {}).items() if k != 'world'}),
                            default=lambda x: x.tolist() if hasattr(x, 'tolist') else str(x)), encoding='utf-8')
                        attempt['plan_file'] = str((folder / 'plan.json').relative_to(out))
                        found = (plan, grip, got)
                    row['attempts'].append(attempt)
                    print(f'  -> plan {plan} {grip}: {"OK" if got is not None else "no plan"} ({attempt["seconds"]} s)', flush=True)
                    if found: break
                if found: break
            if found:
                plan, grip, got = found
                q = np.asarray(got['segments'][-1]['prepared']['points'][-1]['q'], float); remaining.pop(spec['id'])
                row.update(result='UNLOADED', plan=plan, grip=grip, release_to='TRANSVERSE' if plan == 'A' else 'LONGITUDINAL')
            else:
                row.update(result='NOT_UNLOADED')
            summary.append(row)
            (out / 'progress.json').write_text(json.dumps(summary, ensure_ascii=False, indent=1, default=str), encoding='utf-8')
    finally:
        try: pl.close()
        except Exception: pass
    counts = {}
    for r in summary:
        key = r['result'] if r['result'] != 'UNLOADED' else f"UNLOADED_{r['release_to']}_{r['grip']}"
        counts[key] = counts.get(key, 0) + 1
    report = dict(scope='OFFLINE_SIMULATION_NOT_EXECUTABLE', hardware_execution='NOT_RUN', user_request=REQUEST, config=a.config,
                  decisions=dict(ground=GROUND_BASIS, top_suction=TOP_SUCTION, top_contact=TOP_CONTACT),
                  gap_m=a.gap_m, scissor_end_x_m=end_x, stack_front_x_m=front_x, floor_z_m=face.FLOOR_Z, grid=grid,
                  carton_size_lwh_m=list(face.CARTON_SIZE_LWH), budget_s=a.budget_s, ompl_budget_s=a.ompl_budget_s,
                  grips=grips, plans=plans, blocked_by_fixed_structure=blocked, order=[s['id'] for s in todo], results=summary,
                  counts=counts, unloaded=sum(r['result'] == 'UNLOADED' for r in summary), attempted=len(summary), total=len(specs),
                  seconds=round(time.monotonic() - started, 1), stack=specs)
    (out / 'simulation-report.json').write_text(json.dumps(report, ensure_ascii=False, indent=1, default=str), encoding='utf-8')
    print(json.dumps({k: report[k] for k in ('unloaded', 'attempted', 'total', 'counts', 'seconds')}, ensure_ascii=False))


if __name__ == '__main__':
    main()
