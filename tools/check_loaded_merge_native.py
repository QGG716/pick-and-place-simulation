"""Bitwise check of the C++ detach+transfer geometry and timing (loaded_merge.h through lane_capi.cpp,
libm710_kernels interface 6) against workbench/single_carton/loaded_merge.py on saved field plans
(round 2 section 4 step 1, slice DETACH_TRANSFER of the in-process lane).

Per saved record with a detach_transfer segment: the detach LIN waypoints (the detach record's final
native result), q_release and the carton's largest extent; for every BLEND_BACK_M value and a few extra
ones, blended_path + retime (plan_detach_transfer's tcp_many: the posture chain's batched FK) and
joined_at_rest by both implementations. Path samples, knots and every info field must be bitwise
equal, or both must give the same MergeUnavailable reason.
Usage: M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev16 python tools/check_loaded_merge_native.py RUN_ROOT --config CFG --output OUT.json
"""
import argparse, json, sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))


def field_model():
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.ui import URDF, URDF_SHA
    from unloading_sim.workbench.single_carton.config import load
    path = Path(load(ROOT / 'configs/workbench/single_carton.example.json', code_defaults=False)['execution']['installation'])
    installation = Installation.load(path)
    return CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)


def bits_equal(a, b):
    a = np.asarray(a, float); b = np.asarray(b, float)
    return a.shape == b.shape and np.array_equal(a.view(np.uint64), b.view(np.uint64))


def same_json(a, b):
    return json.dumps(a, sort_keys=True) == json.dumps(b, sort_keys=True)


def knots_equal(a, b):
    if len(a) != len(b):
        return f'knots {len(a)} != {len(b)}'
    for key in ('t', 'q', 'v', 'a'):
        if not bits_equal([p[key] for p in a], [p[key] for p in b]):
            return f'knot field {key}'
    return None


def jsonable(info):
    return json.loads(json.dumps(info, default=lambda o: o.tolist() if hasattr(o, 'tolist') else float(o)))


def compare_case(model, policy, waypoints, q_release, back, straight_min, cartesian, with_joined=True):
    from unloading_sim.workbench.single_carton import loaded_merge as lm
    from unloading_sim.workbench.single_carton import posture
    from unloading_sim.workbench.single_carton import native_kernels as NK
    tcp = model.tcp
    W = np.asarray(getattr(model, 'world_from_base', np.eye(4)), float); tool = np.asarray(model.tool.matrix, float)

    def tcp_many(Q):
        frames = posture._batch_transforms(policy, np.asarray(Q, float)).get('link_6')
        return np.array([tcp(q) for q in Q]) if frames is None else W[None] @ frames @ tool[None]
    vmax = np.full(6, .1); amax = np.full(6, .2)
    payload = dict(chain=NK.lane_chain(model), posture=NK.lane_posture(policy), waypoints=np.asarray(waypoints, float).tolist(),
                   q_release=list(map(float, q_release)), back_m=float(back), straight_min_m=float(straight_min), step=float(lm.SAMPLE_STEP_RAD),
                   velocity=vmax.tolist(), acceleration=amax.tolist(), cartesian=cartesian, fraction=.95)
    out = {}
    # blended_path + retime
    try:
        path = lm.blended_path(waypoints, tcp, q_release, back, straight_min)
        knots, info = lm.retime(path, tcp, vmax, amax, cartesian, .95, tcp_many=tcp_many, implementation='NATIVE_LIBRARY')
        ref = ('OK', path, knots, jsonable(info))
    except lm.MergeUnavailable as e:
        ref = (str(e), None, None, None)
    got = NK.lane_json(dict(payload, op='retime_blended'))
    status = got['status'] if got['status'] != 'UNAVAILABLE' else got['reason']
    if got['status'] == 'DELEGATED':
        out['blended'] = 'DELEGATED'
    elif ref[0] != status:
        out['blended'] = f'DIFFERENT reason {ref[0]} != {status}'
    elif ref[0] != 'OK':
        out['blended'] = 'SAME_REASON'
    else:
        p, g = ref[1], got['path']
        diff = None
        if not bits_equal(p['samples'], g['samples']):
            diff = 'path samples'
        for k in ('split', 'turn_end', 'back_m', 'straight_m', 'pull_m', 'line_start', 'line_axis', 'joint_turn_rad', 'corner_offset_deg', 'turn_angle_deg'):
            if diff is None and not same_json(jsonable(p[k]), g[k]):
                diff = f'path {k}: {p[k]} != {g[k]}'
        diff = diff or knots_equal(ref[2], got['knots'])
        if diff is None and not same_json(ref[3], got['timing']):
            diff = 'timing ' + ','.join(k for k in ref[3] if not same_json(ref[3].get(k), got['timing'].get(k)))
        out['blended'] = diff or 'BITWISE_EQUAL'
    if not with_joined:
        return out
    # joined_at_rest
    try:
        knots, info = lm.joined_at_rest(waypoints, tcp, q_release, vmax, amax, cartesian, .95, tcp_many=tcp_many, implementation='NATIVE_LIBRARY')
        ref = ('OK', knots, jsonable(info))
    except lm.MergeUnavailable as e:
        ref = (str(e), None, None)
    got = NK.lane_json(dict(payload, op='joined_at_rest'))
    status = got['status'] if got['status'] != 'UNAVAILABLE' else got['reason']
    if got['status'] == 'DELEGATED':
        out['joined'] = 'DELEGATED'
    elif ref[0] != status:
        out['joined'] = f'DIFFERENT reason {ref[0]} != {status}'
    elif ref[0] != 'OK':
        out['joined'] = 'SAME_REASON'
    else:
        diff = knots_equal(ref[1], got['knots'])
        if diff is None and not same_json(ref[2], got['timing']):
            diff = 'timing ' + ','.join(k for k in ref[2] if not same_json(ref[2].get(k), got['timing'].get(k)))
        out['joined'] = diff or 'BITWISE_EQUAL'
    return out


def cases(run_root):
    for rec in sorted(Path(run_root).glob('rep*/*')):
        f = rec / 'complete-plan-NOT-EXECUTABLE.json'
        if not f.exists():
            continue
        plan = json.loads(f.read_text())['plan']
        q_release = plan.get('q_release')
        target = (plan['binding']['physical_cycle'].get('target') or {})
        size = target.get('size_m') or target.get('collision_envelope_size_m')
        for folder in sorted(x for x in rec.iterdir() if x.is_dir()):
            for native in sorted(folder.glob('detach*-native.json')):
                name = native.name[:-len('-native.json')]
                if name.count('-') > 1 and not name.startswith('detach-outward_'):
                    continue
                if any(s in name for s in ('pilz', 'precheck', 'transfer', 'ik', 'turn', 'verify')):
                    continue
                d = json.loads(native.read_text())
                res = d.get('result') or {}
                if res.get('status') != 'SUCCESS' or not res.get('points'):
                    continue
                yield rec.name, name, res['points'], q_release, size


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_root')
    ap.add_argument('--config', required=True)
    ap.add_argument('--output', required=True)
    ap.add_argument('--limit', type=int, default=0)
    a = ap.parse_args()
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton import posture
    from unloading_sim.workbench.single_carton.planner import merge_coincident_knots
    from unloading_sim.workbench.single_carton import loaded_merge as lm
    model = field_model()
    policy = posture.bind(load(a.config), model)
    cartesian = dict(velocity_m_s=.1, acceleration_m_s2=.2, rotation_rad_s=.3)
    rows = []; counts = {}
    for k, (rec, name, points, q_release, size) in enumerate(cases(a.run_root)):
        if a.limit and k >= a.limit:
            break
        if q_release is None or size is None:
            continue
        waypoints = [list(map(float, p['q'])) for p in merge_coincident_knots(points)[0]]
        for back in tuple(lm.BLEND_BACK_M) + (.03, .015):
            r = compare_case(model, policy, waypoints, q_release, back, float(max(size)), cartesian, back == tuple(lm.BLEND_BACK_M)[0])
            for key, value in r.items():
                tag = key + ':' + (value if value in ('BITWISE_EQUAL', 'SAME_REASON', 'DELEGATED') else 'DIFFERENT')
                counts[tag] = counts.get(tag, 0) + 1
                if tag.endswith('DIFFERENT'):
                    rows.append(dict(record=rec, detach=name, back_m=back, part=key, detail=value))
    out = dict(schema='eco65_loaded_merge_native_check_v1', run_root=a.run_root, counts=counts, rows=rows)
    Path(a.output).write_text(json.dumps(out, indent=1))
    print(json.dumps(counts))
    for r in rows[:20]:
        print(r)


if __name__ == '__main__':
    main()
