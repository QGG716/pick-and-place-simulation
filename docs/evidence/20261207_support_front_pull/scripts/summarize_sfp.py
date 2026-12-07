"""Task 2026-12-07 support_front_pull: one row per replay folder (V0-V3), JSON + markdown tables.
Usage: summarize_sfp.py OUT.json FOLDER [FOLDER ...]   (FOLDER = a replay --output folder)
Reads replay-report.json, geometry.json, site-scene.json, complete-plan-NOT-EXECUTABLE.json and the
release-region-*.json screens of every candidate folder; the carried carton's distance to its own support
bodies over the transfer part of detach_transfer is computed from the sent points (source-URDF FK, the
plan's attachment and world, payload_clearance.convex_distance on the cuboid corners)."""
import glob, json, os, sys
from pathlib import Path
import numpy as np

ROOT = Path(os.environ.get('ECO65_TREE', '.')).resolve()
sys.path.insert(0, str(ROOT/'src'))
from unloading_sim.workbench.single_carton.payload_clearance import convex_distance, box_corners  # noqa: E402

_MODEL = None


def model():
    global _MODEL
    if _MODEL is None:
        from unloading_sim.workbench.ui import URDF, URDF_SHA
        from unloading_sim.workbench.coordinates import Installation, CoordinateModel
        from unloading_sim.workbench.single_carton.config import load
        c = load(ROOT/'outputs/workbench/single_carton.field_obsR_20261207_default_size.json')
        inst = Installation.load(c['execution']['installation'])
        _MODEL = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
    return _MODEL


def resolve(x, root, depth=0):
    """Follow {'$same_as': '/json/pointer'} references of a complete plan (pointers from the plan root)."""
    if isinstance(x, dict) and '$same_as' in x and depth < 20:
        node = root
        for k in x['$same_as'].strip('/').split('/'):
            node = node[int(k)] if isinstance(node, list) else node[k.replace('~1', '/').replace('~0', '~')]
        return resolve(node, root, depth+1)
    if isinstance(x, dict):return {k: resolve(v, root, depth) for k, v in x.items()}
    if isinstance(x, list):return [resolve(v, root, depth) for v in x]
    return x


def load_array(base, ref):
    return np.load(base/ref['$array']['file']) if isinstance(ref, dict) and '$array' in ref else np.asarray(ref)


def table(base, ref):
    if isinstance(ref, dict) and '$table' in ref:
        return {k: np.load(base/v['file']) for k, v in ref['$table']['columns'].items()}
    return {k: np.asarray([p[k] for p in ref]) for k in ref[0]}


def own_support(x, target):
    if not isinstance(x, str) or not x.startswith('rgbd_resting_support_'):return False
    end = '_for_'+target
    return x.endswith(end) or x.endswith(end+'_top') or x.endswith(end+'_body')


def classify(reason, target):
    reason = str(reason or '')
    if reason.startswith('TRANSFER_LINE:'):
        try:pair = json.loads(reason.split(':', 1)[1]).get('pair') or []
        except ValueError:pair = []
        if target in pair and any(own_support(p, target) for p in pair):return 'own_support'
    if 'layout_part_072' in reason:return 'layout_072'
    return 'other'


def thickness_source(box):
    u = box.get('uncertainty') or {}
    tc = u.get('thickness_check')
    if tc:return {'THICKNESS_GREW_TO_TYPE_EDGE': '校核放大', 'DEFAULT_ASSIGNMENT': '默认值', 'CARTON_SIZE_MISMATCH': '退回最大尺寸',
                  'CLOSEST_CONSISTENT_ASSIGNMENT': '默认值'}.get(tc['result'], tc['result'])
    back = next((i for i in u.get('intervals', []) if (i['axis'], i['side']) == (2, -1)), None)
    if back is None:return '?'
    if back.get('own_surface_extension'):return '实测(自身回波撑大)'
    return {'MISSING_BOUNDARY_DEFAULT_SIZE': '默认值', 'MISSING_BOUNDARY_MAXIMUM_EXTENT': '最大尺寸',
            'DIRECT_DEPTH_BOUNDARY': '实测'}.get(back['method'], back['method'])


def row(folder):
    f = Path(folder); out = dict(folder=str(f), record=f.name)
    rep = json.loads((f/'replay-report.json').read_text()) if (f/'replay-report.json').exists() else {}
    pc = rep.get('plan_cycle_entry') or {}
    out.update(outcome=pc.get('outcome') or ('NO_REPORT' if not rep else 'NO_PLAN'), plan_ready_s=pc.get('entry_to_plan_ready_s'),
               entry_s=pc.get('entry_to_return_s'), error=rep.get('plan_cycle_entry_error'))
    plan_file = f/'complete-plan-NOT-EXECUTABLE.json'
    plan = json.loads(plan_file.read_text())['plan'] if plan_file.exists() else None
    if plan is not None:
        try:plan = resolve(plan, plan)
        except (KeyError, IndexError, ValueError):
            whole = json.loads(plan_file.read_text());plan = resolve(whole['plan'], whole)
    geometry = json.loads((f/'geometry.json').read_text()) if (f/'geometry.json').exists() else {}
    scene = json.loads((f/'site-scene.json').read_text()) if (f/'site-scene.json').exists() else {}
    target = plan['binding']['physical_cycle']['target'] if plan else None
    tid = target['id'] if target else None
    out['target'] = tid
    # release region screens of every candidate folder
    counts = dict(own_support=0, layout_072=0, other=0); chosen = None; profiles_screened = []
    for g in sorted(glob.glob(str(f/'*-*-*-*-*-carton-*-*'))):
        for scr in sorted(glob.glob(g+'/release-region-*.json')):
            name = os.path.basename(scr)
            if name.count('-') != 2 and not name.startswith('release-region-outward') and not name.startswith('release-region-vertical') \
                    and not name.startswith('release-region-lift') and not name.startswith('release-region-diag'):
                continue
            try:r = json.loads(Path(scr).read_text())
            except ValueError:continue
            if 'screened' not in r:continue
            carton = os.path.basename(g).rsplit('-', 1)[0]
            profiles_screened.append(dict(candidate_folder=os.path.basename(g), profile=r.get('profile'), result=r.get('result'),
                                          screened=len(r['screened'])))
            for x in r['screened']:
                if x.get('result') == 'REJECTED':counts[classify(x.get('reason'), carton)] += 1
                if x.get('result') == 'CHOSEN' and tid and carton == tid and os.path.basename(g) == f'{tid}-{plan.get("candidate_index")}':
                    chosen = dict(order=int(x['order']), point=x['point'], profile=r.get('profile'))
    out.update(rejected_release_points=counts, chosen_release=chosen, region_screens=profiles_screened)
    if target:
        size = np.asarray(target['size_m'], float); R = np.asarray(target['pose'], float)[:3, :3]
        n = np.asarray(plan['binding']['physical_cycle']['candidate']['face']['normal'], float); n /= np.linalg.norm(n)
        out.update(envelope_m=size.round(4).tolist(), measured_m=np.asarray(target.get('measured_size_m') or target['measured_box']['size_m']).round(4).tolist(),
                   extent_along_pull_m=float(np.sum(np.abs(n@R)*size)), largest_extent_m=float(size.max()),
                   thickness_source=thickness_source(target), thickness_check=(target.get('uncertainty') or {}).get('thickness_check', {}).get('result'))
        seg = next(s for s in plan['segments'] if s['stage'] == 'detach_transfer')
        ev = seg['package']['evidence']; lm = ev['planner']['loaded_motion']; prof = ev.get('detach_profile')
        pull = lm.get('detach_pull_extent')
        clr = {'OUTWARD': None}
        out.update(detach_profile=prof, detach_transfer_s=seg['package']['prepared']['send_duration_s'],
                   split_time_s=lm['timing'].get('split_time_s'), time_scale=seg['package']['prepared'].get('time_scale'),
                   joined_at_rest=lm.get('joined_at_rest'), pull_record=pull)
        lay = ev['planner'].get('loaded_payload_layout_clearance') or {}
        out.update(layout_min_m=lay.get('min_lower_bound_m'), layout_status=lay.get('status'),
                   layout_nearest=((lay.get('nearest') or {}).get('id') or '')[-24:])
        ext = pull['extent_m'] if pull else float(size.max())
        c = 0.06 if prof == 'OUTWARD' else 0.10 if prof == 'OUTWARD_100MM' else None
        out['straight_pull_m'] = None if c is None else ext+c
        # carried carton vs own support bodies over the transfer part (sent points from the split on)
        try:
            base = f; pts = table(base, seg['package']['prepared']['points'])
            att = plan['binding']['physical_cycle']['attachment']
            A = np.asarray(att['pose'] if isinstance(att, dict) and 'pose' in att else att, float)
            wf = f/f'native-scene-{tid}.json'
            world = json.loads((wf if wf.exists() else f/'native-scene.json').read_text())['world']
            sup = [o for o in world if o.get('supports_target_id') == tid and o.get('category') == 'confirmed_stack_support']
            own = [o for o in sup if own_support(o['id'], tid)]
            t_split = float(lm['timing']['split_time_s'])*float(seg['package']['prepared']['time_scale'])
            k = np.flatnonzero(pts['t'] >= t_split-1e-12)[::4]
            m = model(); W = np.asarray(getattr(m, 'world_from_base', np.eye(4)), float)
            dmin_own = np.inf; dmin_all = np.inf; where = None
            def solid(o):
                if 'size' in o:return box_corners(o['pose'], o['size'])
                T = np.asarray(o['pose'], float);V = np.asarray(o['convex_mesh']['vertices'], float)
                return V@T[:3, :3].T+T[:3, 3]
            corners_all = [(o['id'], solid(o)) for o in sup]
            for i in k:
                P = W@m.frames(pts['q'][i])['link_6']@A
                C = box_corners(P, target['size_m'])
                for oid, B in corners_all:
                    d = convex_distance(C, B)
                    if d < dmin_all:dmin_all = d
                    if own_support(oid, tid) and d < dmin_own:dmin_own, where = d, (oid[-40:], float(pts['t'][i]))
            out.update(transfer_min_to_own_support_m=None if not np.isfinite(dmin_own) else float(dmin_own),
                       transfer_min_to_any_own_support_piece_m=None if not np.isfinite(dmin_all) else float(dmin_all),
                       transfer_min_at=where, own_support_objects=[o['id'][-45:] for o in own])
        except Exception as e:  # recorded, never hidden
            out['transfer_distance_error'] = repr(e)[:300]
    sf = []
    for r in scene.get('confirmed_stack_support', []):
        if r.get('status') != 'APPLIED' or (tid and r.get('upper_id') != tid):continue
        front = r.get('support_front')
        sf.append(dict(object=r['object_id'][-48:], **({} if not front else dict(
            applied=front.get('applied'), aligned=front.get('aligned'), status=front.get('status'),
            original_overhang_mm=round(front['original_top_front_overhang_m']*1e3, 1) if front.get('applied') else None,
            shift_mm=round(front['applied_shift_m']*1e3, 1) if front.get('applied') else None,
            lower_minus_upper_mm=round(front['lower_front_bound_minus_upper_m']*1e3, 1) if front.get('applied') else None,
            residual_mm=round(front['top_front_edge_residual_m']*1e3, 2) if front.get('applied') else None,
            slab_mm=round(front['top_slab_thickness_m']*1e3, 1) if front.get('applied') else None,
            beyond_original_mm={k: round(v['max_m']*1e3, 1) for k, v in front.get('parts_beyond_original_cuboid_m', {}).items()},
            lean_points=(front.get('lower_returns_in_removed_front_lean') or {}).get('points'),
            lean_max_ahead_mm=None if (front.get('lower_returns_in_removed_front_lean') or {}).get('max_in_front_of_front_plane_m') is None
            else round(front['lower_returns_in_removed_front_lean']['max_in_front_of_front_plane_m']*1e3, 1)))))
    out['supports'] = sf
    out['payload_support_penetration_files'] = sum(1 for p in f.rglob('*.json') if b'SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION' in p.read_bytes())
    out['scene_objects'] = len(scene.get('world', []))
    return out


if __name__ == '__main__':
    rows = [row(x) for x in sys.argv[2:]]
    Path(sys.argv[1]).write_text(json.dumps(rows, ensure_ascii=False, indent=1, default=str))
    for r in rows:
        print(r['record'][:8], r['outcome'], r.get('plan_ready_s') and round(r['plan_ready_s'], 1), r.get('target', '')[-8:] if r.get('target') else None,
              r.get('envelope_m'), r.get('thickness_source'), r.get('detach_profile'), r.get('straight_pull_m') and round(r['straight_pull_m'], 3),
              r.get('detach_transfer_s'), r.get('split_time_s') and round(r['split_time_s'], 2), r.get('chosen_release'), r['rejected_release_points'],
              r.get('transfer_min_to_own_support_m') and round(r['transfer_min_to_own_support_m']*1e3, 1), r.get('transfer_distance_error'))
