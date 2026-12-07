"""Phase 0 of task 2026-12-07 "放箱改到横带（升降同步 + 保持抓取姿态）": read-only geometry report.

Inputs: the site STEP manifest + roles (layout 20261127), the V3 replays of the 25 0a field records
(task 20261207 support_front_pull, docs/evidence/20261207_support_front_pull), their source observations.
Nothing is planned, nothing is sent to a worker, no device. Every number comes from the STEP or a saved record.

Lift premise (task section 2 U1): ground = CAD Y 0 (base z = T_base_cad z offset, -0.678 m); the scissor top plate's upper
surface 400-1000 mm above the ground; STEP top plate upper surface at h = 0 is CAD Y 376.8 mm, so h = height - 0.3768.

Usage: M710_MOVEIT_INSTALL_PREFIX=.../install/moveit-dev19 python phase0_geometry.py --output OUT.json
"""
import argparse
import json
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from urllib.parse import urlparse, unquote

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'src'))
from unloading_sim.eco65.site_mechanism import load_roles, classify, cad_robot_base, LiftMechanism, part_box  # noqa: E402
from unloading_sim.workbench import plan_record  # noqa: E402
from unloading_sim.workbench.single_carton import cycle_structure  # noqa: E402
from unloading_sim.workbench.single_carton.payload_clearance import convex_distance  # noqa: E402
from unloading_sim.workbench.single_carton.self_filter import origin  # noqa: E402

MANIFEST = ROOT / 'assets/layout/derived/0b5be70827083977/site-layout.json'
ROLES = ROOT / 'configs/workcells/eco65_site_layout_roles_20261127.yaml'
REPLAYS = Path('/home/jd/下载/code/eco65 pick and place/outputs/software-gap-20261203/q20261207sfp-1a9d172/V3/rep1')
TASKS = ('0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d '
         'a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032').split()
TOP_PLATE_GROUND_MM = (400., 1000.)            # user 2026-12-07 decisions 1/6/10
SYNC_DROP_M = 0.05                             # user decision 2
EDGE_RESERVE_M = 0.010                         # v0.5 edge reserve (task 4.1)
PULL_CLEARANCE_M = 0.06                        # current rule: thickness along the pull + 6 cm
H_FIELD = -0.046                               # current field configuration h_m (overall height 300 mm rule)
BELT_SPEED = 0.2                               # user decision 9


def corners(pose, size):
    T = np.asarray(pose, float); h = np.asarray(size, float) / 2
    s = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    return (T[:3, :3] @ (s * h).T).T + T[:3, 3]


def box_rows(mech, T, h, h_high=None):
    """Moving lift boxes (LIFT_TOP, BELT_INCLINED, BELT_SLIDER, interior envelope) at h in base_link."""
    out = []
    for b in mech.boxes(h, h_high):
        if b['role'] == 'FIXED':
            continue
        P = T @ np.asarray(b['pose'], float)
        out.append(dict(id=b['id'], role=b['role'], name=b['name'], pose=P, size=np.asarray(b['size'], float)))
    return out


def receiver_parts(manifest, T):
    """Belt surface parts of BAS01 L300 (transverse) and L250 (turning) at the CAD pose, base frame AABBs."""
    found = {}
    for p in manifest['parts']:
        n = p.get('body_name') or ''
        for key, pat in (('transverse_belt', r'BAS01-B200-L300.*_pdd'), ('transverse_frame', r'BAS01-B200-L300-FZ_kj'),
                         ('turning_belt', r'BAS01-B200-L250.*_pdd'), ('turning_frame', r'BAS01-B200-L250-FZ_kj'),
                         ('inclined_belt', r'BEZ01-B210-L1000--Q2-0_pdd')):
            if re.search(pat, n):
                if key in found:
                    raise ValueError('RECEIVER_PART_NOT_UNIQUE:' + key)
                c = corners(*part_box(p)[:2])
                w = (T[:3, :3] @ c.T).T + T[:3, 3]
                found[key] = dict(part_id=p['id'], body_name=n, lo=w.min(0), hi=w.max(0))
    return found


def robot_solids(urdf_text):
    """(link, origin, vertices) of every convex collision solid of the planner's robot description."""
    u = ET.fromstring(urdf_text); out = []; cache = {}
    fixed = {j.find('child').get('link'): (j.find('parent').get('link'), origin(j.find('origin')))
             for j in u.findall('joint') if j.get('type') == 'fixed'}
    for link in u.findall('link'):
        for c in link.findall('collision'):
            g = c.find('geometry'); box = g.find('box'); mesh = g.find('mesh')
            if box is not None:
                h = np.fromstring(box.get('size'), sep=' ') / 2
                v = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float) * h
            elif mesh is not None:
                key = (mesh.get('filename'), mesh.get('scale', '1 1 1'))
                if key not in cache:
                    m = trimesh.load(unquote(urlparse(key[0]).path), force='mesh', process=False)
                    cache[key] = np.asarray(m.convex_hull.vertices) * np.fromstring(key[1], sep=' ')
                v = cache[key]
            else:
                continue
            out.append((link.get('name'), origin(c.find('origin')), v))
    return out, fixed


def world_vertices(model, solids, fixed, q):
    frames = {n: model.world_from_base @ T for n, T in model.frames(q).items()}
    frames['world'] = model.world_from_base

    def frame(name):
        if name not in frames:
            parent, T = fixed[name]; frames[name] = frame(parent) @ T
        return frames[name]
    return [(name, (frame(name) @ T @ np.c_[v, np.ones(len(v))].T).T[:, :3]) for name, T, v in solids]


def group_of(link):
    if link in ('link_3', 'link_4'):
        return 'forearm_link3_link4'
    if link in ('link_5', 'link_6'):
        return 'wrist_link5_link6'
    if link.startswith('part_') or link in ('controlled_tool_mass', 'eco65_task_tcp'):
        return 'tool'
    if link.startswith('eco65_mast') or link.startswith('eco65_camera'):
        return 'mast_camera'
    return 'other_' + link


def clearances(verts, belt_boxes, cutoff=0.25, skip_groups=()):
    """Min GJK distance per robot group to the moving lift boxes (AABB prefilter at cutoff)."""
    boxes = [(b, corners(b['pose'], b['size'])) for b in belt_boxes]
    best = {}
    for link, V in verts:
        g = group_of(link)
        if g in skip_groups:
            continue
        lo, hi = V.min(0), V.max(0)
        for b, C in boxes:
            gap = np.maximum(0, np.maximum(C.min(0) - hi, lo - C.max(0)))
            if np.linalg.norm(gap) > cutoff:
                continue
            d = convex_distance(V, C)
            if g not in best or d < best[g]['distance_m']:
                best[g] = dict(distance_m=float(d), link=link, lift_part=b['id'], lift_part_name=b['name'][:60])
    return best


def lowest(verts):
    rows = {}
    for link, V in verts:
        g = group_of(link); z = float(V[:, 2].min())
        if g not in rows or z < rows[g]['z_m']:
            rows[g] = dict(z_m=z, link=link)
    return rows


def ray_box_hits(origin_pt, points, pose, size):
    """Per point: the segment camera -> point passes through the oriented box (slab test, 1 mm before the point)."""
    T = np.asarray(pose, float); R = T[:3, :3]; h = np.asarray(size, float) / 2
    o = R.T @ (origin_pt - T[:3, 3]); P = (R.T @ (points - T[:3, 3]).T).T
    d = P - o; lo = np.zeros(len(P)); hi = np.ones(len(P)) - 1e-3 / np.maximum(np.linalg.norm(d, axis=1), 1e-9)
    for i in range(3):
        with np.errstate(divide='ignore', invalid='ignore'):
            t0 = (-h[i] - o[i]) / d[:, i]; t1 = (h[i] - o[i]) / d[:, i]
        tmin = np.where(np.abs(d[:, i]) < 1e-12, np.where(np.abs(o[i]) <= h[i], -np.inf, np.inf), np.minimum(t0, t1))
        tmax = np.where(np.abs(d[:, i]) < 1e-12, np.where(np.abs(o[i]) <= h[i], np.inf, -np.inf), np.maximum(t0, t1))
        lo = np.maximum(lo, tmin); hi = np.minimum(hi, tmax)
    return lo <= hi


def face_samples(pose, size, normal_world, n=9):
    """Samples on the box face whose outward normal is closest to normal_world."""
    T = np.asarray(pose, float); h = np.asarray(size, float) / 2; R = T[:3, :3]
    k = int(np.argmax(np.abs(R.T @ normal_world))); s = np.sign((R.T @ normal_world)[k])
    a, b = [i for i in range(3) if i != k]; g = np.linspace(-.95, .95, n); pts = []
    for u in g:
        for v in g:
            p = np.zeros(3); p[k] = s * h[k]; p[a] = u * h[a]; p[b] = v * h[b]; pts.append(p)
    return (R @ np.array(pts).T).T + T[:3, 3]


def project(points, T_wc, intr):
    P = (np.linalg.inv(np.asarray(T_wc, float)) @ np.c_[points, np.ones(len(points))].T).T[:, :3]
    z = P[:, 2]; front = z > 0.05
    u = np.where(front, intr['fx'] * P[:, 0] / np.where(front, z, 1) + intr['ppx'], -1)
    v = np.where(front, intr['fy'] * P[:, 1] / np.where(front, z, 1) + intr['ppy'], -1)
    return front & (u >= 0) & (u < intr['width']) & (v >= 0) & (v < intr['height'])


def box_surface(pose, size, n=7):
    T = np.asarray(pose, float); h = np.asarray(size, float) / 2; g = np.linspace(-1, 1, n); pts = []
    for axis in range(3):
        for s in (-1, 1):
            a, b = [i for i in range(3) if i != axis]
            for u in g:
                for v in g:
                    p = np.zeros(3); p[axis] = s; p[a] = u; p[b] = v; pts.append(p * h)
    return (T[:3, :3] @ np.array(pts).T).T + T[:3, 3]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--output', required=True); a = ap.parse_args()
    manifest = json.loads(MANIFEST.read_text()); roles = load_roles(ROLES); cls = classify(manifest, roles)
    T = cad_robot_base(roles); mech = LiftMechanism(manifest, roles, cls)
    ground_z = float(T[2, 3])                      # CAD Y = 0 in base z (CAD +Y -> base +Z)
    top0 = float(mech.top_under_y + 0.010)         # top plate upper surface at h = 0 (plate 10 mm)
    plate = [p for p in manifest['parts'] if re.search(mech.roles['mechanism']['top_plate'], p.get('body_name') or '')]
    top0 = float(np.asarray(plate[0]['collision_bounds_m'])[1][1])
    h_range = [v / 1000. - top0 for v in TOP_PLATE_GROUND_MM]
    rec = receiver_parts(manifest, T)
    belt_top0 = float(rec['transverse_belt']['hi'][2])
    report = dict(schema='eco65_transverse_sync_phase0_v1', scope='READ_ONLY_GEOMETRY_NO_PLANNING_NO_DEVICE',
                  inputs=dict(manifest=str(MANIFEST.relative_to(ROOT)), manifest_source_sha256=manifest['source_sha256'],
                              roles=str(ROLES.relative_to(ROOT)), roles_sha256=roles['_sha256'], replays=str(REPLAYS), tasks=TASKS),
                  lift_premise=dict(ground='CAD_Y_0', ground_base_z_m=ground_z, top_plate_upper_cad_y_at_h0_m=top0,
                                    top_plate_above_ground_mm=list(TOP_PLATE_GROUND_MM), h_range_m=h_range,
                                    field_config_h_m=H_FIELD, field_config_top_plate_above_ground_mm=(top0 + H_FIELD) * 1000,
                                    basis='Task 2026-12-07 section 2 U1 (user decisions 1, 6, 10); ground = CAD Y 0 is the task file premise, not measured'))
    # 1. receiver geometry
    rx = rec['transverse_belt']; tx = rec['turning_belt']
    report['receiver'] = dict(
        transverse=dict(part_id=rx['part_id'], body_name=rx['body_name'], frame_part=rec['transverse_frame']['part_id'],
                        x_m=[float(rx['lo'][0]), float(rx['hi'][0])], y_m=[float(rx['lo'][1]), float(rx['hi'][1])],
                        belt_top_z_at_h0_m=belt_top0, belt_top_z_rule='z(h) = %.4f + h' % belt_top0,
                        belt_top_above_plate_mm=(belt_top0 - (ground_z + top0)) * 1000,
                        run_axis='base Y (length %.0f mm), width along base X %.0f mm' % ((rx['hi'][1] - rx['lo'][1]) * 1000, (rx['hi'][0] - rx['lo'][0]) * 1000),
                        frame_top_z_at_h0_m=float(rec['transverse_frame']['hi'][2]),
                        side_guard='NONE_IN_STEP: the frame (kj) top is 1 mm below the belt (pdd) top; no part of the assembly rises above the belt surface',
                        direction='-Y (user decision 4)', exit_y_m=float(rx['lo'][1])),
        turning=dict(part_id=tx['part_id'], body_name=tx['body_name'], x_m=[float(tx['lo'][0]), float(tx['hi'][0])],
                     y_m=[float(tx['lo'][1]), float(tx['hi'][1])], belt_top_z_at_h0_m=float(tx['hi'][2]),
                     gap_to_transverse_exit_m=float(rx['lo'][1] - tx['hi'][1])),
        inclined_lower_end=dict(part_id=rec['inclined_belt']['part_id'], x_min_m=float(rec['inclined_belt']['lo'][0]),
                                y_m=[float(rec['inclined_belt']['lo'][1]), float(rec['inclined_belt']['hi'][1])]),
        effective_rect_m=dict(x=[float(rx['lo'][0] + EDGE_RESERVE_M), float(rx['hi'][0] - EDGE_RESERVE_M)],
                              y=[float(rx['lo'][1] + EDGE_RESERVE_M), float(rx['hi'][1] - EDGE_RESERVE_M)],
                              edge_reserve_m=EDGE_RESERVE_M),
        belt_top_z_range_m=[belt_top0 + h_range[0], belt_top0 + h_range[1]])
    # 2. mechanism over the range
    rows = []
    for hm in sorted(set([H_FIELD] + list(np.round(np.arange(h_range[0], h_range[1] + 1e-9, 0.05), 4)) + h_range)):
        try:
            s = mech.state(hm); ok = True
        except ValueError as e:
            s = dict(error=str(e)); ok = False
        row = dict(h_m=float(hm), top_plate_above_ground_mm=(top0 + hm) * 1000, chain_valid=ok)
        if ok:
            row.update(belt_angle_deg=s['belt_angle_deg'], slider_overhang_past_rail_end_mm=s['slider_overhang_past_rail_end_m'] * 1000,
                       slider_short_of_rail_start_mm=s['slider_short_of_rail_start_m'] * 1000,
                       slider_derails=bool(s['slider_overhang_past_rail_end_m'] > 0 or s['slider_short_of_rail_start_m'] > 0))
        rows.append(row)
    report['mechanism'] = dict(summary=mech.summary(), states=rows,
                               upper_hinge_base_z_m=float((T @ np.r_[mech.upper, 1])[2]),
                               lower_hinge_base_z_at_h0_m=float((T @ np.r_[mech.lower, 1])[2]))
    # robot geometry
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    config = load(ROOT / 'outputs/workbench/single_carton.field_obsR_20261208_support_front_pull.json')
    inst = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    planner.build()
    solids, fixed = robot_solids(planner.init['parameters']['robot_description'])
    report['robot_solids'] = len(solids)
    eff = report['receiver']['effective_rect_m']
    records = []
    for task in TASKS:
        d = REPLAYS / task
        plan = plan_record.load(d / 'complete-plan-NOT-EXECUTABLE.json')
        rep = json.loads((d / 'replay-report.json').read_text()); src = Path(rep['record'])
        obs = json.loads((src / 'observation.json').read_text())
        box = plan['target']; cand = plan['candidate']; seg = {s['stage']: s for s in plan['segments']}
        qc = np.asarray(seg['contact']['package']['prepared']['points'][-1]['q'], float)
        n = np.asarray(cand['face']['normal'], float); n /= np.linalg.norm(n)
        R = np.asarray(box['pose'], float)[:3, :3]; size = np.asarray(box['size_m'], float)
        thickness = float(np.abs(R.T @ n) @ size)
        rise = np.asarray(seg['detach_transfer']['package']['evidence']['detach_outward_rise']['direction_world'], float)
        pull = n * (thickness + PULL_CLEARANCE_M) + rise * 0.01          # OUTWARD goal: thickness + clearance + 10 mm rise
        C0 = corners(box['pose'], size); z_b_contact = float(C0[:, 2].min())
        P1 = np.asarray(box['pose'], float).copy(); P1[:3, 3] += pull; C1 = corners(P1, size)
        z_b_release = float(C1[:, 2].min()); H = z_b_release - SYNC_DROP_M; h_sync = H - belt_top0
        in_range = h_range[0] - 1e-9 <= h_sync <= h_range[1] + 1e-9
        ext_x = float(C1[:, 0].max() - C1[:, 0].min()); ext_y = float(C1[:, 1].max() - C1[:, 1].min())
        short = dict(x_minus=max(0., eff['x'][0] - float(C1[:, 0].min())), x_plus=max(0., float(C1[:, 0].max()) - eff['x'][1]),
                     y_minus=max(0., eff['y'][0] - float(C1[:, 1].min())), y_plus=max(0., float(C1[:, 1].max()) - eff['y'][1]))
        # extra straight pull along n until the X extent is inside (n mostly +X)
        extra = None
        if abs(n[0]) > 1e-6:
            need = short['x_minus'] / n[0] if n[0] > 0 else short['x_plus'] / -n[0]
            extra = float(max(0., need))
            P2 = P1.copy(); P2[:3, 3] += n * extra; C2 = corners(P2, size)
            over_x_after = max(0., float(C2[:, 0].max()) - eff['x'][1]) + max(0., eff['x'][0] - float(C2[:, 0].min()))
        else:
            C2 = C1; over_x_after = None
        y_shift = 0. if short['y_minus'] == 0 and short['y_plus'] == 0 else (short['y_minus'] if short['y_minus'] > 0 else -short['y_plus'])
        fits_y = ext_y + 2 * EDGE_RESERVE_M <= rx['hi'][1] - rx['lo'][1] + 1e-12
        fits_x = ext_x + 2 * EDGE_RESERVE_M <= rx['hi'][0] - rx['lo'][0] + 1e-12
        out = dict(task=task, record=str(src), target_id=box['id'], envelope_size_m=size.tolist(),
                   measured_size_m=box.get('measured_size_m'), face_normal=n.tolist(), thickness_along_pull_m=thickness,
                   z_b_contact_m=z_b_contact, z_b_release_m=z_b_release, H_sync_belt_top_z_m=H, h_sync_m=h_sync,
                   top_plate_above_ground_mm=(top0 + h_sync) * 1000, h_in_range=bool(in_range),
                   footprint_m=dict(x=ext_x, y=ext_y, fits_belt_width_with_reserve=bool(fits_x), fits_belt_length_with_reserve=bool(fits_y)),
                   after_pull=dict(pull_m=float(np.linalg.norm(n * (thickness + PULL_CLEARANCE_M))), rise_m=0.01,
                                   x_m=[float(C1[:, 0].min()), float(C1[:, 0].max())], y_m=[float(C1[:, 1].min()), float(C1[:, 1].max())],
                                   inside=bool(all(v == 0 for v in short.values())), shortfall_m=short),
                   extra_pull_to_enter_x_m=extra, x_outside_after_extra_pull_m=over_x_after, lateral_shift_y_m=float(y_shift))
        # 3. clearance of tool / wrist / forearm to the lift boxes at h_sync (contact and pull-end configurations)
        boxes_sync = box_rows(mech, T, h_sync) if in_range or True else None
        verts_c = world_vertices(model, solids, fixed, qc)
        out['contact_clearance_m'] = clearances(verts_c, boxes_sync)
        out['contact_lowest_z_m'] = lowest(verts_c)
        # same lift boxes against the task world's RGB-D objects (lower cartons, supports) at the contact moment
        world = seg['contact']['package']['evidence']['context']['world']   # the contact stage's task world
        near = []
        for o in world:
            if 'size' not in o or str(o.get('category', '')).startswith('site_layout') or o.get('id') == box['id']:
                continue
            Co = corners(o['pose'], o['size'])
            for b in boxes_sync:
                if b['role'] != 'LIFT_TOP':
                    continue
                Cb = corners(b['pose'], b['size'])
                if np.any(Co.min(0) - Cb.max(0) > 0.05) or np.any(Cb.min(0) - Co.max(0) > 0.05):
                    continue
                dd = convex_distance(Co, Cb)
                near.append((dd, o['id'], o.get('category'), b['id'], b['name'][:40]))
        near.sort(key=lambda r: r[0])
        out['lift_vs_scene_objects'] = [dict(distance_m=float(r[0]), object=r[1], category=r[2], lift_part=r[3], lift_part_name=r[4]) for r in near[:5]]
        # 7. camera: transverse belt + carton on it at h_sync; next layer occlusion
        T_wc = np.asarray(obs['T_world_camera'], float); intr = obs['intrinsics']; cam = T_wc[:3, 3]
        belt_box = [b for b in boxes_sync if b['id'] == rx['part_id']][0]
        landed = P1.copy(); landed[2, 3] -= SYNC_DROP_M
        vis_belt = project(box_surface(belt_box['pose'], belt_box['size']), T_wc, intr)
        vis_carton = project(box_surface(landed, size), T_wc, intr)
        out['camera'] = dict(observation_id=obs.get('observation_id'), camera_position_m=cam.round(4).tolist(),
                             belt_at_h_sync_samples_in_image=int(vis_belt.sum()), belt_samples=int(len(vis_belt)),
                             carton_on_belt_samples_in_image=int(vis_carton.sum()), carton_samples=int(len(vis_carton)))
        # occlusion: other recorded boxes below the target layer (their front faces) by the belt boxes at h_sync and at home
        geo = json.loads((d / 'geometry.json').read_text()); boxes = geo['boxes']
        lower = [b for b in boxes if b['id'] != box['id'] and float(corners(b['pose'], b['size_m'])[:, 2].max()) <= z_b_contact + 0.03]
        same = [b for b in boxes if b['id'] != box['id'] and abs(float(corners(b['pose'], b['size_m'])[:, 2].min()) - z_b_contact) < 0.05]
        def occlusion(targets, boxes_h):
            res = []
            for b in targets:
                S = face_samples(b['pose'], b['size_m'], np.array([1., 0., 0.]))
                seen = project(S, T_wc, intr)
                hit = np.zeros(len(S), bool)
                for lb in boxes_h:
                    if lb['role'] in ('LIFT_TOP', 'LIFT_INTERIOR', 'BELT_INCLINED', 'BELT_SLIDER'):
                        hit |= ray_box_hits(cam, S, lb['pose'], lb['size'])
                res.append(dict(box=b['id'], front_samples=int(len(S)), in_image=int(seen.sum()), occluded_by_lift=int((hit & seen).sum())))
            return res
        boxes_home = box_rows(mech, T, H_FIELD)
        out['camera'].update(lower_layer_front_occlusion_at_h_sync=occlusion(lower, boxes_sync),
                             same_layer_front_occlusion_at_h_sync=occlusion(same, boxes_sync),
                             target_front_occlusion_at_home=occlusion([box], boxes_home),
                             lower_layer_front_occlusion_at_home=occlusion(lower, boxes_home))
        records.append(out)
        print(task, 'h_sync %.3f' % h_sync, 'inRange', in_range, 'inside', out['after_pull']['inside'], 'short', {k: round(v, 3) for k, v in short.items()},
              'extra %.3f' % (extra or 0), 'yshift %.3f' % y_shift,
              {k: round(v['distance_m'], 4) for k, v in out['contact_clearance_m'].items()},
              'cam belt', out['camera']['belt_at_h_sync_samples_in_image'], 'carton', out['camera']['carton_on_belt_samples_in_image'], flush=True)
    report['records'] = records
    # clearing time per record (task 4.5, landing +Y edge to the transverse exit at 0.2 m/s; margin not added here)
    for r in records:
        y_plus = r['after_pull']['y_m'][1] + r['lateral_shift_y_m']
        r['clearing_to_exit_s'] = max(0., (y_plus - report['receiver']['transverse']['exit_y_m']) / BELT_SPEED)
        r['clearing_through_turning_s_assumed_0p2'] = r['clearing_to_exit_s'] + (report['receiver']['turning']['y_m'][1] - report['receiver']['turning']['y_m'][0]
                                                                                 + report['receiver']['turning']['gap_to_transverse_exit_m']) / BELT_SPEED
    Path(a.output).write_text(json.dumps(report, ensure_ascii=False, indent=1, default=float))


if __name__ == '__main__':
    main()
