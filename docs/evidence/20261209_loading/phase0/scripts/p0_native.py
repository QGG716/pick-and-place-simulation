"""Phase 0 with the real planning model (task 2026-12-09 装箱程序, items 3.2-1 .. 3.2-6).

Native IK (planner.endpoint_ik: ik_seeds + 64 fixed spread seeds, posture order) and native state validation
(op=validate: all robot / tool / mast solids, the STEP static layer at the BEZ01-horizontal lift state, workspace
boundary walls, synthetic belt carton, upstream queue, already placed cartons, the carried carton when loaded) with the
planner's posture gates (upper arm, arm facing, wrist cluster). Endpoints and sampled straight-line states only: no
Pilz / OMPL path, no sent-path audit (phase 1 does those). Nothing is executed or registered.

Usage (from the worktree):
  M710_MOVEIT_INSTALL_PREFIX=<main>/install/moveit-dev20 PYTHONPATH=$PWD/src \
    python docs/evidence/20261209_loading/phase0/scripts/p0_native.py --output docs/evidence/20261209_loading/phase0/native.json [--parts ...]
"""
import argparse
import json
import time

import numpy as np

import lib
import p0_static

# Illustrative motion values for phase 0 (task 4 "motion"; all pending L7 / the user; recorded in the report)
PRECONTACT_M = 0.06          # field contact_search.precontact_m
LIFT_M = 0.05
W_ABOVE_TOP_M = 0.10         # W: TCP this far above the belt carton top (outside the pick zone, see ZONE_MARGIN_M)
ZONE_MARGIN_M = 0.03         # pick zone = belt carton swept volume + this margin (implementer's value)
RELEASE_GAP_M = 0.005        # L7 pending; >= pair clearance 1.5 mm of the field variant (task text says 2.4 mm)
ABOVE_SLOT_M = 0.02          # vertical place: carton bottom this far above the slot's same-layer neighbours' tops
PUSH_EXTRA_M = 0.02          # push place: P0 starts with the carton this far in front of the slot's near face
PUSH_LIFT_M = 0.01           # push place: carton bottom this far above its final release height while pushing
WITHDRAW_UP_M = 0.05
SAMPLE_M = 0.01
GAP_SIDE_M = 0.01            # L5 pending (> L3 stop tolerance + placed margin + pair clearance)
GAP_PANEL_M = 0.01
GAP_WALL_M = 0.01
FLOOR_Z_M = -0.14            # task 3.1 assumption (12-02 lower support bottom); workspace floor of the field variant -0.15
LAYERS = 5
STOP_MARGIN_M = 0.005        # stop block / belt end: leading face this far inside the belt -X end (illustrative)
QUEUE_GAP_M = 0.010          # next carton's leading face this far behind the stopped carton (L1/L3; back-to-back = 0)


def carton_pose(centre, long_axis):
    u = np.asarray(long_axis, float)
    u = u / np.linalg.norm(u)
    n = np.array([0, 0, 1.])
    T = np.eye(4)
    T[:3, :3] = np.column_stack((u, np.cross(n, u), n))
    T[:3, 3] = centre
    return T


class Session:
    def __init__(self, folder, name='planner'):
        facts, at = p0_static.static_facts()
        self.facts, self.at = facts, at
        self.h = facts['lift']['h_horizontal_m']
        self.pl, self.model, self.conf = lib.build(self.h, name)
        self.world0, self.layout = lib.layout_world(self.conf)
        self.N = lib.Native(self.pl, self.model, folder)
        from unloading_sim.workbench.single_carton.geometry import contact_candidates
        self.contact_candidates = contact_candidates
        self.solids, self.fixed = lib.robot_solids(self.pl.init['parameters']['robot_description'])
        b = facts['belt']
        self.belt_top = b['surface_z_m']
        self.belt_y = b['centre_y_m']
        self.belt_x = b['x_range_m']
        self.ref = np.radians(self.conf['observation_start']['q_deg'])

    # ---- objects -------------------------------------------------------------------------------------------
    def belt_box(self, x_lead, long_axis=(1, 0, 0), name='belt_carton'):
        c = np.array([x_lead + lib.CARTON[0] / 2, self.belt_y, self.belt_top + lib.CARTON[2] / 2])
        return lib.top_box(name, c, long_axis)

    def queue(self, x_lead, gap=None):
        """Upstream queue: belt strip behind the stop carton up to one carton height (task 5.1, OCCUPIED_TO_CARTON_HEIGHT)."""
        x0 = x_lead + lib.CARTON[0] + (QUEUE_GAP_M if gap is None else gap)
        x1 = self.belt_x[1]
        lo = np.array([x0, self.facts['belt']['y_range_m'][0], self.belt_top + 1e-4])
        hi = np.array([x1, self.facts['belt']['y_range_m'][1], self.belt_top + lib.CARTON[2]])
        T = np.eye(4)
        T[:3, 3] = (lo + hi) / 2
        return lib.cuboid('loading_upstream_queue', T, hi - lo, 'loading_upstream_queue')

    def candidate(self, box):
        cands = self.contact_candidates(box, self.pl.source['tool'], self.pl.site['topology'], None)
        return cands[0]

    def obj(self, box, category='carton'):
        return dict(id=box['id'], size=box['size_m'], pose=box['pose'], category=category)

    # ---- one tool-down pose ---------------------------------------------------------------------------------
    def solve(self, T_goal, ctx_fn, reference=None, max_validate=3, near=None, gates=True):
        """IK -> posture gates -> validate in order. near: prefer the gated solution nearest this q (continuity)."""
        reference = self.ref if reference is None else np.asarray(reference, float)
        sols = self.N.ik(T_goal, reference, extra_seeds=[] if near is None else [list(near)])
        out = dict(ik=len(sols))
        if not sols:
            out.update(status='NO_IK')
            return out, None
        kept, removed = self.N.gates(sols, reference) if gates else (list(sols), 'GATES_NOT_APPLIED')
        out.update(gated=len(kept), gate_removed=removed)
        if not kept:
            out.update(status='POSTURE_GATED_OUT', ungated_q_deg=lib.deg(sols[0]))
            return out, None
        if near is not None:
            kept = sorted(kept, key=lambda s: float(np.max(np.abs(np.asarray(s) - near))))
        fails = []
        for s in kept[:max_validate]:
            ok, f = self.N.validate(ctx_fn(s), s)
            if ok:
                out.update(status='OK', q_deg=lib.deg(s))
                return out, np.asarray(s, float)
            fails.append(dict(q_deg=lib.deg(s), **f))
        out.update(status='COLLISION', failures=fails)
        return out, None

    def vertices(self, q):
        return lib.world_vertices(self.model, self.solids, self.fixed, q)

    def top_of_robot(self, q):
        v = self.vertices(q)
        z = {}
        for link, V in v:
            g = lib.group_of(link)
            z[g] = max(z.get(g, -9), float(V[:, 2].max()))
        return z

    def in_box(self, q, lo, hi):
        hits = set()
        for link, V in self.vertices(q):
            if np.all(V.max(0) >= lo) and np.all(V.min(0) <= hi):
                hits.add(lib.group_of(link))
        return sorted(hits)


# ---- item 2: tool vs carton top --------------------------------------------------------------------------------
def tool_on_top(S):
    from unloading_sim.workbench.single_carton.geometry import valid_cups, opening_ring, seal_contour_policy, rigid, transform, ring_batch
    tool = S.pl.source['tool']
    search = S.pl.site['contact_search']
    opening = seal_contour_policy(search)
    tcp_cad = np.linalg.inv(rigid(tool['T_flange_tcp'])) @ rigid(tool['T_flange_tool_cad'])
    ids = S.pl.site['topology']['connected_cup_ids']
    rings = {s['id']: transform(tcp_cad, s['ring_cad_m']) for s in tool['seals'] if s['id'] in ids}
    openings = {k: opening_ring(p, opening['opening_radius_m']) for k, p in rings.items()}
    normal = np.mean([tcp_cad[:3, :3] @ s['normal_cad'] for s in tool['seals'] if s['id'] in ids], 0)
    normal /= np.linalg.norm(normal)
    centres = np.array([p.mean(0) for p in rings.values()])
    lip_r = float(np.max([np.linalg.norm(p - p.mean(0), axis=1).max() for p in rings.values()]))
    # tool body (all tool solids of the planner's robot description, absent parts already removed) in the TCP frame
    q = S.ref
    Ttcp = np.asarray(S.model.tcp(q), float)
    inv = np.linalg.inv(np.asarray(S.model.world_from_base, float) @ Ttcp)
    pts = []
    for link, V in S.vertices(q):
        if lib.group_of(link) == 'tool':
            pts.append((inv @ np.c_[V, np.ones(len(V))].T).T[:, :3])
    pts = np.concatenate(pts)
    body = dict(x_mm=[float(pts[:, 0].min() * 1000), float(pts[:, 0].max() * 1000)],
                y_mm=[float(pts[:, 1].min() * 1000), float(pts[:, 1].max() * 1000)],
                z_mm=[float(pts[:, 2].min() * 1000), float(pts[:, 2].max() * 1000)])
    half = lib.CARTON[:2] / 2 * 1000
    # carton frame (long edge = carton +x). Orientation A: tool +x = carton +x; B: tool +x = carton -x (180 deg).
    over = {}
    for name, sgn in (('A_tool_x_along_carton_x', 1), ('B_tool_x_against_carton_x', -1)):
        xs = sorted([sgn * body['x_mm'][0], sgn * body['x_mm'][1]])
        ys = sorted([sgn * body['y_mm'][0], sgn * body['y_mm'][1]])
        over[name] = {'+x_mm': round(xs[1] - half[0], 1), '-x_mm': round(-xs[0] - half[0], 1),
                      '+y_mm': round(ys[1] - half[1], 1), '-y_mm': round(-ys[0] - half[1], 1)}
    # vents (central openings) on the top face and the largest stop error keeping all 12 on it (code path valid_cups)
    box = S.belt_box(-0.1)
    face = box['faces'][0]
    c = np.asarray(face['center_m'])
    u = np.asarray(face['u'])
    v = np.asarray(face['v'])
    res = {}
    for name, turn in (('A_tool_x_along_carton_x', 0.), ('B_tool_x_against_carton_x', np.pi)):
        ux = u * np.cos(turn) + v * np.sin(turn)
        base = lib.tool_down_pose(c, ux)

        def count(dx, dy):
            T = base.copy()
            T[:3, 3] = c + u * dx + v * dy
            ok = valid_cups(T, face, openings, normal, .003, support_tree=None, batch=ring_batch(openings))
            return sum(bool(x) for x in ok.values())
        at0 = count(0, 0)
        lim = {}
        for key, (du, dv) in dict(plus_x=(1, 0), minus_x=(-1, 0), plus_y=(0, 1), minus_y=(0, -1)).items():
            s = 0.
            while s < 0.05 and count(du * (s + 0.0005), dv * (s + 0.0005)) == 12:
                s += 0.0005
            lim[key] = round(s * 1000, 1)
        diag = 0.
        while diag < 0.05 and all(count(a * (diag + 0.0005) / np.sqrt(2), b * (diag + 0.0005) / np.sqrt(2)) == 12
                                  for a in (-1, 1) for b in (-1, 1)):
            diag += 0.0005
        res[name] = dict(vents_on_face_centred=at0, max_shift_all_12_mm=lim, max_diagonal_shift_all_12_mm=round(diag * 1000, 1))
    lips_beyond = dict(x_mm=round(float(np.abs(centres[:, 0]).max() * 1000 + lip_r * 1000 - half[0]), 1),
                       y_mm=round(float(np.abs(centres[:, 1]).max() * 1000 + lip_r * 1000 - half[1]), 1))
    return dict(cup_centres_tcp_mm=np.round(centres * 1000, 1).tolist(), lip_outer_radius_mm=round(lip_r * 1000, 2),
                seal_rule=dict(mode=opening['mode'], opening_radius_mm=opening['opening_radius_m'] * 1000, edge_margin_mm=3.0),
                lip_beyond_carton_edge_centred=lips_beyond, tool_body_tcp_frame=body, body_overhang_beyond_carton=over,
                vents=res, tcp_z_down_is_suction_face=True,
                absent_tool_parts=S.conf.get('absent_tool_parts', {}).get('parts'))


# ---- item 1: pick station ----------------------------------------------------------------------------------------
def pick_station(S):
    rows = []
    x0 = S.belt_x[0] + STOP_MARGIN_M
    top = S.belt_top + lib.CARTON[2]
    zone_top = top + ZONE_MARGIN_M
    for k in range(0, 9):
        x_lead = round(x0 + 0.05 * k, 4)
        box = S.belt_box(x_lead)
        cand = S.candidate(box)
        world = S.world0 + [S.obj(box), S.queue(x_lead)]
        S.N.start(world, [box])
        try:
            c = np.asarray(box['faces'][0]['center_m'])
            entry = dict(x_lead_m=x_lead, carton_centre_m=np.round(np.asarray(box['pose'])[:3, 3], 4).tolist(),
                         r_from_j1_m=round(float(np.hypot(c[0], c[1])), 4), options=[])
            for name, ux in (('tool_x_plus_X', (1, 0, 0)), ('tool_x_minus_X', (-1, 0, 0))):
                opt = dict(orientation=name)
                approach = lambda q: S.N.context(q, world, box, cand, 'approach')
                contact = lambda q: S.N.context(q, world, box, cand, 'contact')
                Wp = lib.tool_down_pose(c + [0, 0, W_ABOVE_TOP_M], ux)
                rw, qW = S.solve(Wp, approach)
                opt['W'] = rw
                if qW is None:
                    entry['options'].append(opt)
                    continue
                rp, qP = S.solve(lib.tool_down_pose(c + [0, 0, PRECONTACT_M], ux), approach, reference=qW, near=qW)
                rc, qC = (S.solve(lib.tool_down_pose(c, ux), contact, reference=qW, near=qP) if qP is not None
                          else (dict(status='NOT_TRIED'), None))
                opt.update(precontact=rp, contact=rc)
                if qC is not None:
                    att = S.N.attachment(qC, box['pose'])
                    lbox = lib.top_box(box['id'], np.asarray(box['pose'], float)[:3, 3] + [0, 0, LIFT_M], (1, 0, 0))
                    lcand = dict(cand, face=lbox['faces'][0])
                    rl, qL = S.solve(lib.tool_down_pose(c + [0, 0, LIFT_M], ux),
                                     lambda q: S.N.context(q, S.world0 + [S.obj(lbox), S.queue(x_lead)], lbox, lcand, 'transfer', att),
                                     reference=qW, near=qC)
                    opt['lift'] = rl
                    seq = [q for q in (qW, qP, qC, qL) if q is not None]
                    opt['same_branch_max_joint_jump_deg'] = round(float(np.degrees(np.max(np.abs(np.diff(seq, axis=0))))), 2)
                    zlo = np.array([x_lead - ZONE_MARGIN_M, S.facts['belt']['y_range_m'][0] - ZONE_MARGIN_M, S.belt_top])
                    zhi = np.array([x_lead + lib.CARTON[0] + ZONE_MARGIN_M, S.facts['belt']['y_range_m'][1] + ZONE_MARGIN_M, zone_top])
                    opt['in_pick_zone'] = {n: S.in_box(q, zlo, zhi) for n, q in (('W', qW), ('precontact', qP), ('contact', qC), ('lift', qL))
                                           if q is not None}
                    opt['robot_top_z_at_W'] = S.top_of_robot(qW)
                entry['options'].append(opt)
            if k == 0:
                # back-to-back accumulation: queue 2 mm behind (the same contact pose, first orientation)
                tight = S.world0 + [S.obj(box), S.queue(x_lead, 0.002)]
                rt, _ = S.solve(lib.tool_down_pose(c, (1, 0, 0)), lambda q: S.N.context(q, tight, box, cand, 'contact'))
                entry['contact_with_queue_2mm_behind'] = rt
            rows.append(entry)
            print('pick', x_lead, [(o['orientation'], o['W']['status'], (o.get('contact') or {}).get('status'), (o.get('lift') or {}).get('status'))
                                   for o in entry['options']], flush=True)
        finally:
            S.N.stop()
    return dict(values=dict(precontact_m=PRECONTACT_M, lift_m=LIFT_M, W_above_top_m=W_ABOVE_TOP_M, zone_margin_m=ZONE_MARGIN_M,
                            stop_margin_m=STOP_MARGIN_M, queue_gap_m=QUEUE_GAP_M, carton_m=lib.CARTON.tolist(), carton_down_face='175x133 down, 175 along the belt (L2 default)'),
                zone_top_z_m=zone_top, rows=rows)


# ---- item 3: reach -------------------------------------------------------------------------------------------------
YAWS = dict(X0=(1, 0, 0), X180=(-1, 0, 0), Y90=(0, 1, 0), Y270=(0, -1, 0))


def reach(S, x_step=0.02, y_step=0.03, zs=None):
    """Tool-down reach with the empty tool: IK -> posture gates -> STEP + walls collision, 4 yaws (tool x along +-X, +-Y)."""
    zs = zs if zs is not None else [round(z, 3) for z in np.arange(-0.10, 0.451, 0.05)]
    box = S.belt_box(S.belt_x[0] + STOP_MARGIN_M)
    cand = S.candidate(box)
    world = S.world0 + [S.obj(box)]
    S.N.start(world, [box])
    ray = []
    grid = []
    try:
        ctx = lambda q: S.N.context(q, world, box, cand, 'approach')
        # (a) along the base -X ray (y = 0): farthest r with IK only / with gates / with gates + collision
        for z in [round(v, 3) for v in np.arange(-0.25, 0.451, 0.05)]:
            row = dict(z_m=z)
            for mode in ('ik', 'gated', 'clear'):
                best = None
                for x in np.arange(-0.30, -0.80, -0.01):
                    hit = False
                    for yaw in YAWS.values():
                        T = lib.tool_down_pose([x, 0., z], yaw)
                        if mode == 'ik':
                            hit = bool(S.N.ik(T, S.ref))
                        elif mode == 'gated':
                            sols = S.N.ik(T, S.ref)
                            hit = bool(sols and S.N.gates(sols, S.ref)[0])
                        else:
                            hit = S.solve(T, ctx)[1] is not None
                        if hit:
                            break
                    if hit:
                        best = round(-float(x), 3)
                row[mode + '_r_max_m'] = best
            ray.append(row)
            print('ray', row, flush=True)
        # (b) grid in front of the robot (-X side)
        for z in zs:
            for yawname, yaw in YAWS.items():
                for y in np.round(np.arange(-0.48, 0.20 + 1e-9, y_step), 3):
                    xs = []
                    for x in np.round(np.arange(-0.30, -0.95, -x_step), 3):
                        r = float(np.hypot(x, y))
                        lim = next((rw['ik_r_max_m'] for rw in ray if abs(rw['z_m'] - z) < 1e-6), None)
                        if lim is None or r > lim + 0.03:
                            xs.append(dict(x=float(x), s='BEYOND_KINEMATIC'))
                            continue
                        res, q = S.solve(lib.tool_down_pose([x, y, z], yaw), ctx, max_validate=2)
                        e = dict(x=float(x), s=res['status'])
                        if res['status'] == 'COLLISION':
                            e['pair'] = res['failures'][0].get('pair')
                        xs.append(e)
                    grid.append(dict(z_m=z, yaw=yawname, y_m=float(y), xs=xs))
                print('grid z', z, yawname, 'done', S.N.timing, flush=True)
    finally:
        S.N.stop()
    return dict(ray=ray, grid=grid, steps=dict(x_m=x_step, y_m=y_step, z_m=zs))


# ---- item 4: slots ---------------------------------------------------------------------------------------------------
def columns(long_along, inner_y, fill_from='PLUS_Y'):
    width = lib.CARTON[0] if long_along == 'Y' else lib.CARTON[1]
    lo, hi = inner_y[0] + GAP_PANEL_M, inner_y[1] - GAP_PANEL_M
    n = int(np.floor((hi - lo + GAP_SIDE_M) / (width + GAP_SIDE_M) + 1e-9))
    ys = [hi - width / 2 - k * (width + GAP_SIDE_M) for k in range(n)]
    return ys if fill_from == 'PLUS_Y' else [lo + width / 2 + k * (width + GAP_SIDE_M) for k in range(n)]


def slot_list(near_face_x, long_along, inner_y, walls, layers=LAYERS):
    depth = lib.CARTON[1] if long_along == 'Y' else lib.CARTON[0]
    ys = columns(long_along, inner_y)
    out = []
    # walls far -> near; wall index 0 = nearest (its near face at near_face_x)
    for w in reversed(range(walls)):
        xc = near_face_x - depth / 2 - w * (depth + GAP_WALL_M)
        for layer in range(layers):
            for c, y in enumerate(ys):
                bottom = FLOOR_Z_M + layer * lib.CARTON[2]
                out.append(dict(wall_from_near=w, layer=layer, column=c, centre=[xc, y, bottom + lib.CARTON[2] / 2],
                                long_axis=(0, 1, 0) if long_along == 'Y' else (1, 0, 0), depth_x_m=float(depth)))
    return out


def slot_checks(S, region, slots, max_slots=None):
    rows = []
    placed = []
    belt = S.belt_box(S.belt_x[0] + STOP_MARGIN_M)
    cand0 = S.candidate(belt)
    for k, sl in enumerate(slots[:max_slots]):
        centre = np.asarray(sl['centre'], float)
        P = carton_pose(centre, sl['long_axis'])
        name = f'carried_{region}_{k}'
        world_static = S.world0 + [S.queue(S.belt_x[0] + STOP_MARGIN_M), S.obj(belt)] + placed
        top_final = centre[2] + lib.CARTON[2] / 2
        release = centre + [0, 0, RELEASE_GAP_M]
        entry = dict(index=k, wall_from_near=sl['wall_from_near'], layer=sl['layer'], column=sl['column'],
                     centre_m=np.round(centre, 4).tolist(), top_z_m=round(float(top_final), 4),
                     r_top_centre_m=round(float(np.hypot(centre[0], centre[1])), 4), options=[])
        S.N.start(world_static + [dict(id=name, size=lib.CARTON.tolist(), pose=P.tolist(), category='carton')], [belt])
        try:
            for oname, sgn in (('A', 1.), ('B', -1.)):
                ux = sgn * np.asarray(sl['long_axis'], float)
                opt = dict(orientation=oname, tool_x_base=ux.tolist())

                def loaded_ctx(carton_centre):
                    Pc = carton_pose(carton_centre, sl['long_axis'])
                    box = lib.top_box(name, carton_centre, sl['long_axis'])
                    world = world_static + [dict(id=name, size=box['size_m'], pose=Pc.tolist(), category='carton')]

                    bcand = dict(cand0, face=box['faces'][0])

                    def f(q):
                        att = S.N.attachment(q, Pc)
                        return S.N.context(q, world, box, bcand, 'transfer', att)
                    return f

                def tcp_at(carton_centre):
                    return lib.tool_down_pose(np.asarray(carton_centre) + [0, 0, lib.CARTON[2] / 2], ux)

                rr, qR = S.solve(tcp_at(release), loaded_ctx(release), max_validate=4)
                opt['release'] = rr
                gates = True
                if qR is None and rr['status'] in ('POSTURE_GATED_OUT', 'COLLISION'):
                    # what the posture gates (approach-branch rules) cost here: same checks without them
                    ru, qR = S.solve(tcp_at(release), loaded_ctx(release), max_validate=6, gates=False)
                    opt['release_without_posture_gates'] = ru
                    gates = False
                if qR is None:
                    entry['options'].append(opt)
                    continue
                opt['posture_gates_applied'] = gates
                opt['robot_top_z_at_release'] = S.top_of_robot(qR)

                def line(points, q0):
                    q = q0
                    for i, p in enumerate(points):
                        r, qn = S.solve(tcp_at(p), loaded_ctx(p), reference=q, near=q, max_validate=2, gates=gates)
                        if qn is None:
                            return dict(ok=False, failed_at=i, of=len(points), point_m=np.round(p, 4).tolist(), result=r)
                        if np.degrees(np.max(np.abs(qn - q))) > 10:
                            wrapped = (qn - q + np.pi) % (2 * np.pi) - np.pi
                            return dict(ok=False, failed_at=i, of=len(points), point_m=np.round(p, 4).tolist(),
                                        result=dict(status='BRANCH_JUMP', jump_deg=round(float(np.degrees(np.max(np.abs(qn - q)))), 1),
                                                    jump_mod_360_deg=round(float(np.degrees(np.max(np.abs(wrapped)))), 1),
                                                    q_before_deg=lib.deg(q), q_after_deg=lib.deg(qn), status_after=r.get('status')))
                        q = qn
                    return dict(ok=True, of=len(points), end_q_deg=lib.deg(q))
                # vertical: P0 with the carton bottom ABOVE_SLOT_M above the same-layer neighbours' tops, straight down
                p0v = release + [0, 0, (top_final + ABOVE_SLOT_M) - (release[2] - lib.CARTON[2] / 2)]
                nv = int(np.ceil((p0v[2] - release[2]) / SAMPLE_M))
                vert = [release + (p0v - release) * (i / nv) for i in range(nv + 1)]
                opt['vertical'] = line(vert, qR)
                opt['vertical']['p0_tcp_z_m'] = round(float(p0v[2] + lib.CARTON[2] / 2), 4)
                # push: P0 in front (+X) with the carton clear of the slot's near face, PUSH_LIFT_M up; push -X, then down
                push = sl['depth_x_m'] + PUSH_EXTRA_M
                lifted = release + [0, 0, PUSH_LIFT_M]
                p0p = lifted + [push, 0, 0]
                npush = int(np.ceil(push / SAMPLE_M))
                pts = [lifted + (p0p - lifted) * (i / npush) for i in range(npush + 1)]
                # checked from the release backwards along the motion: release -> half the drop -> lifted -> ... -> P0
                opt['push'] = line([release + (lifted - release) * 0.5] + pts, qR)
                opt['push']['p0_tcp_m'] = np.round(p0p + [0, 0, lib.CARTON[2] / 2], 4).tolist()
                # empty withdraw straight up after the release (the carton now placed)
                wworld = world_static + [dict(id=name, size=lib.CARTON.tolist(), pose=carton_pose(centre, sl['long_axis']).tolist(),
                                              category='carton')]
                wbox = lib.top_box(name, centre, sl['long_axis'])
                # the released carton has dropped RELEASE_GAP_M onto the layer below (landing pose = the slot pose)
                rw, qw = S.solve(lib.tool_down_pose(centre + [0, 0, lib.CARTON[2] / 2 + WITHDRAW_UP_M], ux),
                                 lambda q: S.N.context(q, wworld, wbox, dict(cand0, face=wbox['faces'][0]), 'approach'), reference=qR, near=qR,
                                 max_validate=2, gates=gates)
                opt['withdraw_up'] = rw
                # carried-carton to layout clearance at the release (携箱离布局, 2 cm preferred / 1 cm minimum)
                try:
                    v = S.pl.payload_layout_verdict(dict(points=[dict(q=qR.tolist())]),
                                                    dict(loaded_ctx(release)(qR), world=world_static))
                    opt['payload_layout'] = dict(status=v.get('status'), min_lower_bound_m=v.get('min_lower_bound_m'),
                                                 nearest=v.get('nearest_object') or v.get('nearest'))
                except Exception as e:  # recorded, never a decision here
                    opt['payload_layout'] = dict(status='NOT_EVALUATED', error=str(e)[:200])
                entry['options'].append(opt)
        finally:
            S.N.stop()
        # verdict per slot
        ok_v = [o for o in entry['options'] if o.get('posture_gates_applied') and o.get('vertical', {}).get('ok')]
        ok_p = [o for o in entry['options'] if o.get('posture_gates_applied') and o.get('push', {}).get('ok')]
        rel = [o for o in entry['options'] if o.get('release', {}).get('status') == 'OK']
        entry['without_posture_gates'] = dict(
            release_ok=[o['orientation'] for o in entry['options'] if 'posture_gates_applied' in o],
            vertical_ok=[o['orientation'] for o in entry['options'] if 'posture_gates_applied' in o and o.get('vertical', {}).get('ok')],
            push_ok=[o['orientation'] for o in entry['options'] if 'posture_gates_applied' in o and o.get('push', {}).get('ok')])
        if not rel:
            st = [o.get('release', {}) for o in entry['options']]
            tool_hit = any(f.get('pair') and any(str(p).startswith('part_') for p in f['pair'])
                           for s in st for f in s.get('failures', []))
            reason = 'TOOL_OVERHANG_BLOCKED' if tool_hit and all(s.get('status') == 'COLLISION' for s in st) else 'SLOT_UNREACHABLE'
        elif not ok_v and not ok_p:
            reason = 'NO_HEADROOM_AND_PUSH_BLOCKED'
        elif not ok_v:
            reason = 'NO_HEADROOM'
        elif not ok_p:
            reason = 'PUSH_BLOCKED'
        else:
            reason = None
        entry.update(release_ok=[o['orientation'] for o in rel], vertical_ok=[o['orientation'] for o in ok_v],
                     push_ok=[o['orientation'] for o in ok_p], placeable=bool(ok_v or ok_p), reason=reason)
        rows.append(entry)
        print(region, k, sl['wall_from_near'], sl['layer'], sl['column'], np.round(centre, 3).tolist(), 'release', entry['release_ok'],
              'vert', entry['vertical_ok'], 'push', entry['push_ok'], reason, 'no-gates', entry['without_posture_gates'], flush=True)
        # the next slot sees this one placed at its planned pose (task 5.1 PLACED_AT_PLANNED_POSE) - also when it failed,
        # so the table shows each slot as if the earlier ones were there (the program itself stops at the first failure)
        # landing pose: dropped RELEASE_GAP_M from the release onto the layer below = the slot pose (task 5.1 landing_pose)
        placed.append(dict(id=f'placed_{region}_{k}', size=lib.CARTON.tolist(), pose=carton_pose(centre, sl['long_axis']).tolist(),
                           category='carton'))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', required=True)
    ap.add_argument('--parts', default='tool,pick,slots,reach')
    ap.add_argument('--regions', default='BEYOND_LIFT_TOP,ORIGINAL_STACK,BEYOND_LIFT_TOP_ONE_WALL')
    a = ap.parse_args()
    parts = a.parts.split(',')
    t0 = time.monotonic()
    S = Session(lib.OUT / ('native-' + a.parts.replace(',', '-')), 'planner-' + a.parts.replace(',', '-'))
    out = dict(values=dict(release_gap_m=RELEASE_GAP_M, above_slot_m=ABOVE_SLOT_M, push_extra_m=PUSH_EXTRA_M, push_lift_m=PUSH_LIFT_M,
                           withdraw_up_m=WITHDRAW_UP_M, sample_m=SAMPLE_M, gap_side_m=GAP_SIDE_M, gap_panel_m=GAP_PANEL_M,
                           gap_wall_m=GAP_WALL_M, floor_z_m=FLOOR_Z_M, layers=LAYERS,
                           basis='Implementer illustration for phase 0 only; every value pending L5 / L7 / the user'),
               lift_h_m=S.h, world_objects=len(S.world0), clearance=dict(pair_m=S.conf['pair_clearance']['clearance_m'],
                                                                         tool_robot_m=S.conf['tool_robot_clearance']['clearance_m']),
               posture_policy=S.pl.posture_policy, workspace_bounds_m=(S.conf.get('site') or {}).get('workspace_bounds_m'))
    try:
        if 'tool' in parts:
            out['tool'] = tool_on_top(S)
            lib.dump(a.output, out)
            print('tool', json.dumps(out['tool'], ensure_ascii=False)[:1500], flush=True)
        if 'pick' in parts:
            out['pick'] = pick_station(S)
            lib.dump(a.output, out)
        if 'slots' in parts:
            inner = S.facts['panels']['inner_y_m']
            lift_edge = S.facts['lift_top_at_h']['minus_x_edge_m']
            regions = dict(BEYOND_LIFT_TOP=dict(near_face_x=round(lift_edge - GAP_WALL_M, 4), walls=3,
                                                basis=f'lift top -X edge {lift_edge:.4f} (turning belt frame) minus gap_wall'),
                           ORIGINAL_STACK=dict(near_face_x=-0.665, walls=2, basis='12-02 scan.py stack face x -0.665'),
                           BEYOND_LIFT_TOP_ONE_WALL=dict(near_face_x=round(lift_edge - GAP_WALL_M, 4), walls=1,
                                                         basis=f'only the wall next to the lift top (edge {lift_edge:.4f}); no farther wall'))
            out['slots'] = {}
            for rname, r in regions.items():
                if rname not in a.regions.split(','):
                    continue
                for along in ('Y', 'X'):
                    key = f'{rname}_long_edge_along_{along}'
                    sl = slot_list(r['near_face_x'], along, inner, r['walls'])
                    out['slots'][key] = dict(region=rname, long_edge_along=along, near_face_x_m=r['near_face_x'], basis=r['basis'],
                                             columns_y_m=columns(along, inner), fill_from='PLUS_Y', rows=slot_checks(S, key, sl))
                    lib.dump(a.output, out)
        if 'reach' in parts:
            out['reach'] = reach(S)
            lib.dump(a.output, out)
    finally:
        out['timing'] = dict(S.N.timing, total_s=time.monotonic() - t0)
        lib.dump(a.output, out)
        S.pl.close()


if __name__ == '__main__':
    main()
