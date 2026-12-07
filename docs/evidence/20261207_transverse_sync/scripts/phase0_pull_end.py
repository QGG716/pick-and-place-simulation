"""Phase 0, items 3 and 7 continued (task 2026-12-07): the arm at the pull end and at the release point of plan A,
and the next layer's front behind the raised belt.

Per record of phase0_geometry.json:
- the straight pull end of the replayed plan (detach_transfer sent point at its split time) and, by a damped
  least-squares IK on the source-URDF FK from there (orientation kept, position only moved), the TCP at
  (a) the full straight pull (thickness + 6 cm + 10 mm rise), (b) that pull extended along the face normal until the
  carton's X extent is inside the transverse belt's effective rectangle, (c) (b) plus the lateral +Y shift;
- GJK distances of tool / wrist / forearm / link_2 to the moving lift boxes with the lift at H_sync, at each of them;
- the front faces of the record's confirmed stack supports (the next layer below the target) seen from the
  observation camera with the lift at H_sync of the target: samples whose camera ray passes through a lift box.
Read-only; no worker, no device.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import phase0_geometry as P0  # noqa: E402
from unloading_sim.workbench import plan_record  # noqa: E402


def rot_err(Ra, Rb):
    R = Ra.T @ Rb
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    return Ra @ w


def ik(model, q0, goal, lower, upper, iters=200):
    q = np.array(q0, float)
    for _ in range(iters):
        T = model.tcp(q); e = np.r_[goal[:3, 3] - T[:3, 3], rot_err(T[:3, :3], goal[:3, :3])]
        if np.linalg.norm(e[:3]) < 1e-7 and np.linalg.norm(e[3:]) < 1e-7:
            return q, float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:]))
        J = np.zeros((6, 6)); eps = 1e-7
        for i in range(6):
            dq = np.zeros(6); dq[i] = eps; Ti = model.tcp(q + dq)
            J[:3, i] = (Ti[:3, 3] - T[:3, 3]) / eps; J[3:, i] = rot_err(T[:3, :3], Ti[:3, :3]) / eps
        lam = 1e-4
        q = q + J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), e)
        if np.any(q < lower - 1e-9) or np.any(q > upper + 1e-9):
            return None, None, None
    return None, None, None


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--phase0', required=True); ap.add_argument('--output', required=True)
    a = ap.parse_args()
    base = json.loads(Path(a.phase0).read_text())
    import json as _j
    manifest = _j.loads(P0.MANIFEST.read_text()); roles = P0.load_roles(P0.ROLES); cls = P0.classify(manifest, roles)
    T = P0.cad_robot_base(roles); mech = P0.LiftMechanism(manifest, roles, cls)
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    config = load(P0.ROOT / 'outputs/workbench/single_carton.field_obsR_20261208_support_front_pull.json')
    inst = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    planner.build()
    solids, fixed = P0.robot_solids(planner.init['parameters']['robot_description'])
    lower, upper = (np.asarray(x, float) for x in zip(*model.robot.joint_limits))
    out = []
    for r in base['records']:
        d = P0.REPLAYS / r['task']
        plan = plan_record.load(d / 'complete-plan-NOT-EXECUTABLE.json')
        seg = {s['stage']: s for s in plan['segments']}
        pts = seg['detach_transfer']['package']['prepared']['points']
        split_t = seg['detach_transfer']['package']['evidence']['planner']['loaded_motion']['timing']['split_time_s']
        k = int(np.argmin([abs(p['t'] - split_t) for p in pts])); q_split = np.asarray(pts[k]['q'], float)
        qc = np.asarray(seg['contact']['package']['prepared']['points'][-1]['q'], float)
        Tc = model.tcp(qc); n = np.asarray(r['face_normal'], float)
        rise = np.asarray(seg['detach_transfer']['package']['evidence']['detach_outward_rise']['direction_world'], float)
        pull = n * (r['thickness_along_pull_m'] + P0.PULL_CLEARANCE_M) + rise * 0.01
        goals = dict(straight_pull_end=pull, extended_into_belt_x=pull + n * (r['extra_pull_to_enter_x_m'] or 0.),
                     extended_and_shifted_y=pull + n * (r['extra_pull_to_enter_x_m'] or 0.) + np.array([0., r['lateral_shift_y_m'], 0.]))
        boxes = P0.box_rows(mech, T, r['h_sync_m'])
        row = dict(task=r['task'], h_sync_m=r['h_sync_m'], split_state=k, configs={})
        verts = P0.world_vertices(model, solids, fixed, q_split)
        row['configs']['replayed_split_state'] = dict(clearance_m=P0.clearances(verts, boxes, cutoff=0.15, skip_groups=('mast_camera',)), lowest_z_m=P0.lowest(verts))
        q_prev = q_split
        for name, delta in goals.items():
            G = Tc.copy(); G[:3, 3] += delta
            q, pe, re_ = ik(model, q_prev, G, lower, upper)
            if q is None:
                row['configs'][name] = dict(ik='NO_CONVERGENCE_OR_LIMIT'); continue
            verts = P0.world_vertices(model, solids, fixed, q)
            row['configs'][name] = dict(q_deg=np.rad2deg(q).round(3).tolist(), ik_position_error_m=pe,
                                        clearance_m=P0.clearances(verts, boxes, cutoff=0.15, skip_groups=('mast_camera',)), lowest_z_m=P0.lowest(verts))
            q_prev = q
        # next layer: confirmed stack supports under the target, seen from the observation camera
        rep = json.loads((d / 'replay-report.json').read_text()); obs = json.loads((Path(rep['record']) / 'observation.json').read_text())
        T_wc = np.asarray(obs['T_world_camera'], float); cam = T_wc[:3, 3]; intr = obs['intrinsics']
        world = seg['contact']['package']['evidence']['context']['world']
        supports = [o for o in world if o.get('category') in ('confirmed_stack_support', 'observed_support')
                    and o.get('supports_target_id', plan['target']['id']) == plan['target']['id'] and 'size' in o]
        occl = []
        for o in supports:
            S = P0.face_samples(o['pose'], o['size'], np.array([1., 0., 0.]))
            seen = P0.project(S, T_wc, intr); hit = np.zeros(len(S), bool)
            for b in boxes:
                hit |= P0.ray_box_hits(cam, S, b['pose'], b['size'])
            occl.append(dict(id=o['id'], category=o['category'], top_z_m=float(P0.corners(o['pose'], o['size'])[:, 2].max()),
                             front_x_m=float(P0.corners(o['pose'], o['size'])[:, 0].max()), samples=int(len(S)),
                             in_image=int(seen.sum()), occluded_by_lift_at_h_sync=int((hit & seen).sum())))
        row['next_layer_supports'] = occl
        out.append(row)
        c = row['configs']
        print(r['task'], {n_: {g: round(v['distance_m'], 4) for g, v in c[n_].get('clearance_m', {}).items()
                               if g in ('forearm_link3_link4', 'other_link_2', 'wrist_link5_link6', 'tool')} for n_ in c},
              [(o['in_image'], o['occluded_by_lift_at_h_sync']) for o in occl], flush=True)
    Path(a.output).write_text(json.dumps(dict(schema='eco65_transverse_sync_phase0_pull_end_v1', records=out), ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
