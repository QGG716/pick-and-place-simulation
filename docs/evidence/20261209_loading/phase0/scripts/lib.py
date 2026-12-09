"""Phase 0 of the loading task 2026-12-09 (装箱程序): shared read-only helpers.

Nothing here sends a motion, a valve, a conveyor or a lift command and nothing registers a plan.
The planner is built only for its native IK ("ik" / "sc_ik_batch") and state validation ("validate")
requests, exactly as the offline probes of 2026-12-02 (docs/evidence/20261202_direct_segments_root_cause).

Premises (all marked in the report as STEP inference, not field data):
* STEP layout 20261127 (assets/layout/derived/0b5be70827083977) with the roles file
  configs/workcells/eco65_site_layout_roles_20261127.yaml and its CAD design transform.
* The loading lift height is the STEP chain state where the BEZ01 L1000 belt is horizontal
  (dy = 0 of LiftMechanism, h = dy0). That h lies above the roles file's machine range (overall
  160-300 mm, user 2026-11-21), so this module widens the range IN MEMORY ONLY with an explicit
  basis; the roles file on disk is unchanged (task L1: "要么有新 STEP，要么现场实测").
* Planning settings: the field variant single_carton.field_obsR_20261208_field_merge.json of this
  code base (pair clearance 1.5 mm, tool/robot 5 mm, posture rules, absent tool parts 001/026),
  workspace bounds of its site scene real_site.field_xmin1p0_20261126.json.

Run with M710_MOVEIT_INSTALL_PREFIX=<main>/install/moveit-dev20 and PYTHONPATH=<worktree>/src.
"""
from __future__ import annotations

import copy
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(ROOT / 'src'))

import unloading_sim.eco65.site_mechanism as sm  # noqa: E402

MANIFEST = ROOT / 'assets/layout/derived/0b5be70827083977/site-layout.json'
ROLES = ROOT / 'configs/workcells/eco65_site_layout_roles_20261127.yaml'
FIELD_CONFIG = ROOT / 'outputs/workbench/single_carton.field_obsR_20261208_field_merge.json'
OUT = ROOT / 'outputs/loading-phase0-20261209'
GROUND_Z = -0.678                       # CAD Y 0 in base_link (roles cad_robot_base z offset)
CARTON = np.array([0.175, 0.133, 0.113])  # task L2 default (175 x 133 face down, 113 high)
PHASE0_RANGE_BASIS = ('PHASE0_20261209_STEP_INFERENCE_ONLY: overall height widened in memory to reach the STEP state '
                      'where BEZ01 is horizontal (task L1 pending: new STEP or field measurement); roles file unchanged')

_orig_load_roles = sm.load_roles


def _phase0_roles(path):
    roles = _orig_load_roles(path)
    roles = dict(roles)
    mech = dict(roles['mechanism'])
    mech['lift_range'] = dict(measure='OVERALL_HEIGHT_BASE_PLATE_BOTTOM_TO_TOP_PLATE_TOP',
                              overall_height_mm=[160, 700], basis=PHASE0_RANGE_BASIS)
    roles['mechanism'] = mech
    return roles


def patch_roles():
    """Widen the machine lift range in memory (phase 0 only)."""
    sm.load_roles = _phase0_roles


def step():
    """(manifest, roles, classification, T_base_cad, mechanism) with the phase-0 range."""
    manifest = json.loads(MANIFEST.read_text(encoding='utf-8'))
    roles = _phase0_roles(ROLES)
    cls = sm.classify(manifest, roles)
    T = sm.cad_robot_base(roles)
    mech = sm.LiftMechanism(manifest, roles, cls)
    return manifest, roles, cls, T, mech


def h_horizontal(mech):
    """Lift h where the inclined belt is horizontal (dy = dy0 - h = 0)."""
    return float(mech.dy0)


def corners(pose, size):
    P = np.asarray(pose, float)
    s = np.array([[i, j, k] for i in (-.5, .5) for j in (-.5, .5) for k in (-.5, .5)]) * np.asarray(size, float)
    return (P[:3, :3] @ s.T).T + P[:3, 3]


def aabb(pose, size):
    c = corners(pose, size)
    return c.min(0), c.max(0)


def tool_down_pose(p, x_dir):
    """TCP pose: position p, tool +Z = base -Z, tool +X along x_dir (horizontal)."""
    x = np.asarray(x_dir, float)
    x = x - x[2] * np.array([0, 0, 1.])
    x /= np.linalg.norm(x)
    z = np.array([0, 0, -1.])
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.column_stack((x, y, z))
    T[:3, 3] = p
    return T


def face(centre, n, u, v, size, step=0.002):
    a = np.arange(-size[0] / 2 + .001, size[0] / 2, step)
    b = np.arange(-size[1] / 2 + .001, size[1] / 2, step)
    uv = np.stack(np.meshgrid(a, b, indexing='ij'), -1).reshape(-1, 2)
    return dict(center_m=list(map(float, centre)), normal=list(map(float, n)), u=list(map(float, u)), v=list(map(float, v)),
                size_m=list(map(float, size)), observed=True, face='top', support_points_uv_m=uv.tolist(),
                support_radius_m=.002)


def top_box(name, centre, yaw_x, size=CARTON, index=0):
    """Synthetic measured carton with only its TOP face observed (task 5.1, after 12-02 scan.sim_box).

    size = (along yaw_x, across, height); the face frame is u = carton x, v = carton y, n = +Z, so the
    top face is the box's +n face; pose columns (u, v, n)."""
    c = np.asarray(centre, float)
    u = np.asarray(yaw_x, float)
    u = u / np.linalg.norm(u)
    n = np.array([0, 0, 1.])
    v = np.cross(n, u)
    R = np.column_stack((u, v, n))
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = c
    s = np.asarray(size, float)
    h = s / 2
    cs = [(c + R @ (np.array([sx, sy, sz]) * h)).tolist() for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    geom = dict(pose=T.tolist(), size_m=s.tolist(), corners_m=cs, faces=[face(c + n * s[2] / 2, n, u, v, s[:2])])
    return dict(id=name, detection_index=index, **copy.deepcopy(geom), measured_box=copy.deepcopy(geom),
                measured_size_m=s.tolist(), collision_envelope={k: geom[k] for k in ('pose', 'size_m', 'corners_m')},
                observed_faces=['top'], inferred_faces=[], dimension_source='LOADING_CONFIGURED_STOP_POSE',
                quality=dict(simulation=True, full_extent_bounded=True, depth_measured=True),
                size_policy='LOADING_CONFIGURED', prior_applied=False,
                premise='BELT_CARTON_AT_CONFIGURED_STOP_POSE')


def cuboid(name, pose, size, category):
    return dict(id=name, pose=np.asarray(pose, float).tolist(), size=list(map(float, size)), category=category)


def make_config(h_m, name='planner'):
    cfg = json.loads(FIELD_CONFIG.read_text(encoding='utf-8'))
    folder = OUT / name
    folder.mkdir(parents=True, exist_ok=True)
    cfg['record_root'] = str((folder / 'workers').relative_to(ROOT))
    cfg['site_layout'] = dict(cfg['site_layout'])
    cfg['site_layout']['lift'] = dict(h_m=float(h_m), h_basis=PHASE0_RANGE_BASIS + f'; h {h_m:.6f} m = BEZ01 horizontal')
    # Unloading-only switch: its support ids are found by height under the carried carton and here picked STEP slider
    # parts (native refused SINGLE_CARTON_PAYLOAD_SUPPORT_OBJECT_INVALID). Loading has no stack support: removed.
    cfg.pop('payload_support_contact', None)
    path = folder / 'config.json'
    path.write_text(json.dumps(cfg, ensure_ascii=False, indent=1), encoding='utf-8')
    return path


def build(h_m, name='planner'):
    patch_roles()
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    conf = load(make_config(h_m, name))
    inst = Installation.load(conf['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
    pl = SinglePlanner(conf, load_mapping(conf['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    pl.build()
    return pl, model, conf


def layout_world(conf):
    """STEP static layer exactly as the planner loads it (cache, pruning, mounts) + workspace walls."""
    from unloading_sim.workbench.single_carton.site_layout import load_layout
    layout = load_layout(conf, ROOT)
    world = copy.deepcopy(layout['world'])
    site = conf.get('site') or {}
    lo, hi = np.asarray(site['workspace_bounds_m'], float)
    for axis in range(3):
        for sign in (0, 1):
            a = lo.copy()
            b = hi.copy()
            a[axis] = (lo if sign == 0 else hi)[axis] - .04 * (sign == 0)
            b[axis] = a[axis] + .04
            T = np.eye(4)
            T[:3, 3] = (a + b) / 2
            world.append(dict(id=f'site_boundary_{axis}_{sign}', pose=T.tolist(), size=(b - a).tolist(), category='workspace_boundary'))
    return world, layout


class Native:
    """Planner session for IK and validate requests (no plan, nothing registered)."""

    def __init__(self, pl, model, folder):
        self.pl, self.model, self.folder = pl, model, Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.n = 0
        self.timing = dict(ik_s=0., ik_calls=0, validate_s=0., validate_calls=0)

    def start(self, world, boxes):
        pl = self.pl
        pl.deadline = None
        pl.start_task_services(world, self.folder)
        pl.start_main_worker(self.folder)
        pl.acquire_workers(self.folder, boxes)

    def stop(self):
        self.pl.release_workers(self.folder)

    def ik(self, goal, reference, extra_seeds=(), spread=True):
        pl = self.pl
        self.n += 1
        seeds = pl.ik_seeds(np.asarray(reference, float), []) + [list(map(float, s)) for s in extra_seeds]
        if spread:
            seeds += pl.spread_seeds()
        t = time.monotonic()
        sols, _ = pl.endpoint_ik(np.asarray(goal, float), seeds, self.folder, f'ik{self.n:06d}', None, list(map(float, reference)))
        self.timing['ik_s'] += time.monotonic() - t
        self.timing['ik_calls'] += 1
        out = []
        for s in sols:
            T = np.asarray(self.model.tcp(np.asarray(s, float)), float)
            pe = float(np.linalg.norm(T[:3, 3] - np.asarray(goal)[:3, 3]))
            ae = float(np.degrees(np.arccos(np.clip((np.trace(T[:3, :3].T @ np.asarray(goal)[:3, :3]) - 1) / 2, -1, 1))))
            if pe <= 1e-3 and ae <= .5:
                out.append(list(map(float, s)))
        return out

    def context(self, q, world, box, candidate, stage, attachment=None, supports=()):
        return self.pl.context(q, world, box, candidate, stage, attachment, supports)

    def validate(self, ctx, q):
        self.n += 1
        t = time.monotonic()
        r = self.pl.native_call(dict(dict(ctx, q_start=list(map(float, q))), op='validate'), self.folder, f'v{self.n:06d}', 60)
        self.timing['validate_s'] += time.monotonic() - t
        self.timing['validate_calls'] += 1
        ok = bool(r.get('native_valid') and r.get('legacy_intersection_valid'))
        fail = r.get('failure') or {}
        return ok, dict(pair=fail.get('pair'), distance_m=fail.get('distance_m'), reason=fail.get('reason') or fail.get('status'))

    def gates(self, sols, reference):
        """Approach-branch posture gates of the planner (upper arm, FRONT_ONLY, wrist cluster) -> (kept, removed counts)."""
        from unloading_sim.workbench.single_carton import posture
        pol = self.pl.posture_policy
        kept = list(sols)
        removed = {}
        for name, gate in (('upper_arm', posture.upper_arm_gate), ('arm_facing', posture.front_gate), ('wrist_cluster', posture.wrist_gate)):
            if pol is not None:
                kept, out = gate(pol, kept, reference)
                removed[name] = len(out)
        return kept, removed

    def attachment(self, q, box_pose):
        flange = np.asarray(self.model.tcp(np.asarray(q, float)), float) @ np.linalg.inv(self.model.tool.matrix)
        return np.linalg.inv(flange) @ np.asarray(box_pose, float)


def deg(q):
    return [round(float(x), 2) for x in np.degrees(np.asarray(q, float))]


def dump(path, obj):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(obj, ensure_ascii=False, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o)),
                          encoding='utf-8')


# ---- robot / tool convex solids (after docs/evidence/20261207_transverse_sync/scripts/phase0_geometry.py) ----
def robot_solids(urdf_text):
    """(link, origin, vertices) of every convex collision solid of the planner's robot description."""
    import xml.etree.ElementTree as ET
    from urllib.parse import urlparse, unquote
    import trimesh
    from unloading_sim.workbench.single_carton.self_filter import origin
    u = ET.fromstring(urdf_text)
    out = []
    cache = {}
    fixed = {j.find('child').get('link'): (j.find('parent').get('link'), origin(j.find('origin')))
             for j in u.findall('joint') if j.get('type') == 'fixed'}
    for link in u.findall('link'):
        for c in link.findall('collision'):
            g = c.find('geometry')
            box = g.find('box')
            mesh = g.find('mesh')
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
            parent, T = fixed[name]
            frames[name] = frame(parent) @ T
        return frames[name]
    return [(name, (frame(name) @ T @ np.c_[v, np.ones(len(v))].T).T[:, :3]) for name, T, v in solids]


def group_of(link):
    if link in ('link_3', 'link_4'):
        return 'forearm'
    if link in ('link_5', 'link_6'):
        return 'wrist'
    if link.startswith('part_') or link in ('controlled_tool_mass', 'eco65_task_tcp'):
        return 'tool'
    if link.startswith('eco65_mast') or link.startswith('eco65_camera'):
        return 'mast_camera'
    return link
