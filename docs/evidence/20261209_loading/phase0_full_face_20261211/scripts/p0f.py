"""Loading phase 0 supplement 2026-12-11: one full face (wall), carton long edge along X, no transverse belt.

User 2026-12-11 on the phase 0 report: "一是箱长边沿X，二是装箱时去掉横带，箱垛离机械臂底座多远由你来定，三是小臂撞右壁，
可以适当把最右侧的箱子沿着-y挪动一点，四是先考虑码一整面".

Read-only like phase 0 (../../phase0/scripts, reused unchanged): native IK + native state validation of the planner,
endpoints and 1 cm straight-line samples only; nothing executed, no plan registered, no device, no motion / valve /
conveyor / lift command. The transverse belt is removed in this script's own configuration copy only
(site_layout.excluded_part_ids); the field configuration and the field trees are unchanged.

Parts:
  static  STEP facts without the transverse belt, the chosen wall distance (no planner)       -> static.json
  scan    per layer, the carton centre swept along base Y on the wall line (lower layers of the
          same column placed below), gated and ungated                                     -> scan.json
  wall    the largest full face from the scan (gated and ungated), slot by slot in program
          order with every earlier slot placed                                                -> wall.json

Usage (from the worktree; heavy parts only while no field UI runs):
  ROS_DOMAIN_ID=57 M710_MOVEIT_INSTALL_PREFIX=<main>/install/moveit-dev20 PYTHONPATH=$PWD/src \
    <main>/.venv-workbench/bin/python docs/evidence/20261209_loading/phase0_full_face_20261211/scripts/p0f.py --part static|scan|wall
"""
import argparse
import copy
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
EVID = HERE.parent
sys.path.insert(0, str(EVID.parent / 'phase0' / 'scripts'))

import lib  # noqa: E402
import p0_native as P  # noqa: E402
import p0_static  # noqa: E402

USER_20261211 = ('USER_DECISION_2026_12_11 "一是箱长边沿X，二是装箱时去掉横带，箱垛离机械臂底座多远由你来定，三是小臂撞右壁，'
                 '可以适当把最右侧的箱子沿着-y挪动一点，四是先考虑码一整面"')
TRANSVERSE_PRODUCT = 'BAS01-B200-L300-30-DC24-KMC-35-Q2-B-FZ-FX'   # STEP product of the transverse belt (横带)
EXCLUSION_BASIS = (USER_20261211 + ': the transverse belt BAS01-B200-L300 (belt layout_part_356, frame layout_part_155 and '
                   'its 16 T-nuts) is not on the lift top while loading; loading phase 0 supplement configuration copy only, '
                   'field configuration unchanged')
LONG_AXIS = (1., 0., 0.)                 # user 2026-12-11 "箱长边沿X"
WALL_GAP_M = 0.015                       # wall near face to the nearest lift part (implementer's value, see static)
GAP_SIDE_M = 0.010                       # between columns (phase 0 value; L5 pending)
GAP_PANEL_M = 0.015                      # to the side panels (carried carton >= 1 cm from layout, phase 0 section 0.7)
LAYERS = 4
SCAN_Y = np.round(np.arange(-0.40, 0.1601, 0.02), 3)
C = lib.CARTON


def transverse_ids():
    manifest = json.loads(lib.MANIFEST.read_text(encoding='utf-8'))
    return sorted(p['id'] for p in manifest['parts'] if TRANSVERSE_PRODUCT in (p.get('body_name') or ''))


_make_config = lib.make_config


def make_config(h_m, name='planner'):
    """Phase 0 configuration copy + the transverse belt excluded (this supplement only)."""
    path = _make_config(h_m, name)
    cfg = json.loads(path.read_text(encoding='utf-8'))
    cfg['site_layout']['excluded_part_ids'] = transverse_ids()
    cfg['site_layout']['exclusion_basis'] = EXCLUSION_BASIS
    path.write_text(json.dumps(cfg, ensure_ascii=False, indent=1), encoding='utf-8')
    return path


lib.make_config = make_config


# ---- static -------------------------------------------------------------------------------------------------------
def static():
    facts, at = p0_static.static_facts()
    removed = transverse_ids()
    rem = [at[i] for i in removed if i in at]
    lo = np.min([b['lo'] for b in rem], 0)
    hi = np.max([b['hi'] for b in rem], 0)
    # nearest lift geometry to the stack: every remaining LIFT_TOP part and the scissor interior envelope
    manifest, roles, cls, T, mech = lib.step()
    h = lib.h_horizontal(mech)
    lift = []
    for b in mech.boxes(h):
        if b['role'] not in ('LIFT_TOP', 'LIFT_INTERIOR') or (b.get('part_ids') or [None])[0] in removed:
            continue
        Pz = T @ np.asarray(b['pose'], float)
        blo, bhi = lib.aabb(Pz, b['size'])
        lift.append(dict(id=b['id'], role=b['role'], name=b['name'][:60], lo=blo, hi=bhi))
    lift.sort(key=lambda b: b['lo'][0])
    edge = float(lift[0]['lo'][0])
    near_face = round(edge - WALL_GAP_M, 4)
    centre_x = round(near_face - C[0] / 2, 4)
    inner = facts['panels']['inner_y_m']
    floor = P.FLOOR_Z_M
    out = dict(
        basis=USER_20261211,
        removed=dict(product=TRANSVERSE_PRODUCT, part_ids=removed, count=len(removed),
                     aabb_base_m=[np.round(lo, 4).tolist(), np.round(hi, 4).tolist()],
                     parts=[p0_static.row(b) for b in rem if b['id'] in ('layout_part_356', 'layout_part_155')]),
        nearest_lift_parts=[dict(id=b['id'], role=b['role'], name=b['name'], x_min_m=round(float(b['lo'][0]), 4),
                                 y_m=[round(float(b['lo'][1]), 4), round(float(b['hi'][1]), 4)],
                                 z_m=[round(float(b['lo'][2]), 4), round(float(b['hi'][2]), 4)]) for b in lift[:6]],
        wall=dict(lift_edge_x_m=round(edge, 4), gap_m=WALL_GAP_M, near_face_x_m=near_face, carton_centre_x_m=centre_x,
                  depth_x_m=float(C[0]), long_edge_along='X', floor_z_m=floor,
                  layer_tops_z_m=[round(floor + C[2] * (k + 1), 4) for k in range(LAYERS)],
                  basis=('Nearest wall: the stack can stand no nearer than the lift (its scissor interior and turning belt reach '
                         'down past the floor), and every cm farther costs reach (phase 0 section 3); gap %.3f m so the carried '
                         'carton keeps the 1 cm layout minimum (phase 0: 1 cm gave 8.1-9.5 mm with the 1 mm payload pad); '
                         'floor z %.2f is still the task 3.1 assumption (L5)' % (WALL_GAP_M, floor))),
        panels=dict(inner_y_m=inner, gap_m=GAP_PANEL_M,
                    column_centre_limits_y_m=[round(inner[0] + GAP_PANEL_M + C[1] / 2, 4), round(inner[1] - GAP_PANEL_M - C[1] / 2, 4)]),
        free_above_top_plate=dict(
            note=('With the transverse belt gone the lift top plate (z top %.3f) is open for y > %.3f; the turning belt (top z '
                  '%.3f) stays for y < %.3f' % (facts['lift_top_at_h']['top_plate']['aabb_base_m'][1][2],
                                               facts['lift_top_at_h']['turning_frame']['aabb_base_m'][1][1],
                                               facts['lift_top_at_h']['turning_frame']['aabb_base_m'][1][2],
                                               facts['lift_top_at_h']['turning_frame']['aabb_base_m'][1][1]))),
        values=dict(gap_side_m=GAP_SIDE_M, release_gap_m=P.RELEASE_GAP_M, above_slot_m=P.ABOVE_SLOT_M, push_extra_m=P.PUSH_EXTRA_M,
                    push_lift_m=P.PUSH_LIFT_M, withdraw_up_m=P.WITHDRAW_UP_M, sample_m=P.SAMPLE_M,
                    basis='Phase 0 illustration values unchanged; pending L5 / L7'),
    )
    return out


# ---- one slot ---------------------------------------------------------------------------------------------------
def check(S, key, centre, placed, layer, modes=('gated', 'ungated'), full=False, withdraw='UP'):
    """Release (A / B) -> vertical line -> push line -> straight-up withdraw, per gate mode, as phase 0 slot_checks.

    placed: carton objects already in the scene. full=False stops a mode at its first placeable orientation and skips
    the ungated mode when the gated one placed it (gates only remove solutions).
    withdraw 'UP_OR_BACK' (diagnostic, implementer's option pending the user): when the straight-up withdraw fails,
    the empty tool goes back the push way instead - up push_lift (1 cm) and out along +X by the push length, 1 cm
    samples, the placed carton in the scene, empty-tool (approach) rules."""
    centre = np.asarray(centre, float)
    Pc = P.carton_pose(centre, LONG_AXIS)
    name = f'carried_{key}'
    belt = S.belt_box(S.belt_x[0] + P.STOP_MARGIN_M)
    cand0 = S.candidate(belt)
    world_static = S.world0 + [S.queue(S.belt_x[0] + P.STOP_MARGIN_M), S.obj(belt)] + list(placed)
    top_final = centre[2] + C[2] / 2
    release = centre + [0, 0, P.RELEASE_GAP_M]
    entry = dict(key=key, layer=layer, centre_m=np.round(centre, 4).tolist(), top_z_m=round(float(top_final), 4),
                 r_top_centre_m=round(float(np.hypot(centre[0], centre[1])), 4), modes={})
    S.N.start(world_static + [dict(id=name, size=C.tolist(), pose=Pc.tolist(), category='carton')], [belt])
    try:
        for mode in modes:
            gates = mode == 'gated'
            opts = []
            for oname, sgn in (('A', 1.), ('B', -1.)):
                ux = sgn * np.asarray(LONG_AXIS)

                def loaded_ctx(carton_centre):
                    Pk = P.carton_pose(carton_centre, LONG_AXIS)
                    box = lib.top_box(name, carton_centre, LONG_AXIS)
                    world = world_static + [dict(id=name, size=box['size_m'], pose=Pk.tolist(), category='carton')]
                    bcand = dict(cand0, face=box['faces'][0])
                    return lambda q: S.N.context(q, world, box, bcand, 'transfer', S.N.attachment(q, Pk))

                def tcp_at(carton_centre):
                    return lib.tool_down_pose(np.asarray(carton_centre) + [0, 0, C[2] / 2], ux)

                def line(points, q0):
                    q = q0
                    for i, p in enumerate(points):
                        r, qn = S.solve(tcp_at(p), loaded_ctx(p), reference=q, near=q, max_validate=2, gates=gates)
                        if qn is None:
                            return dict(ok=False, failed_at=i, of=len(points), point_m=np.round(p, 4).tolist(), result=r)
                        if np.degrees(np.max(np.abs(qn - q))) > 10:
                            return dict(ok=False, failed_at=i, of=len(points), point_m=np.round(p, 4).tolist(),
                                        result=dict(status='BRANCH_JUMP', jump_deg=round(float(np.degrees(np.max(np.abs(qn - q)))), 1),
                                                    q_before_deg=lib.deg(q), q_after_deg=lib.deg(qn)))
                        q = qn
                    return dict(ok=True, of=len(points), end_q_deg=lib.deg(q))

                opt = dict(orientation=oname, tool_x_base=ux.tolist())
                rr, qR = S.solve(tcp_at(release), loaded_ctx(release), max_validate=4 if gates else 6, gates=gates)
                opt['release'] = rr
                if qR is None:
                    opt['placeable'] = False
                    opts.append(opt)
                    continue
                opt['robot_top_z_at_release'] = S.top_of_robot(qR)
                p0v = release + [0, 0, (top_final + P.ABOVE_SLOT_M) - (release[2] - C[2] / 2)]
                nv = int(np.ceil((p0v[2] - release[2]) / P.SAMPLE_M))
                opt['vertical'] = line([release + (p0v - release) * (i / nv) for i in range(nv + 1)], qR)
                opt['vertical']['p0_tcp_z_m'] = round(float(p0v[2] + C[2] / 2), 4)
                if layer > 0 or not opt['vertical']['ok']:
                    push = C[0] + P.PUSH_EXTRA_M
                    lifted = release + [0, 0, P.PUSH_LIFT_M]
                    p0p = lifted + [push, 0, 0]
                    npush = int(np.ceil(push / P.SAMPLE_M))
                    pts = [lifted + (p0p - lifted) * (i / npush) for i in range(npush + 1)]
                    opt['push'] = line([release + (lifted - release) * 0.5] + pts, qR)
                    opt['push']['p0_tcp_m'] = np.round(p0p + [0, 0, C[2] / 2], 4).tolist()
                else:
                    opt['push'] = dict(ok=None, status='NOT_TRIED_LAYER_1_VERTICAL_OK')
                wworld = world_static + [dict(id=name, size=C.tolist(), pose=Pc.tolist(), category='carton')]
                wbox = lib.top_box(name, centre, LONG_AXIS)
                rw, _ = S.solve(lib.tool_down_pose(centre + [0, 0, C[2] / 2 + P.WITHDRAW_UP_M], ux),
                                lambda q: S.N.context(q, wworld, wbox, dict(cand0, face=wbox['faces'][0]), 'approach'),
                                reference=qR, near=qR, max_validate=2, gates=gates)
                opt['withdraw_up'] = rw
                back_ok = False
                if withdraw == 'UP_OR_BACK' and rw.get('status') != 'OK':
                    def wctx(q):
                        return S.N.context(q, wworld, wbox, dict(cand0, face=wbox['faces'][0]), 'approach')
                    lifted = release + [0, 0, P.PUSH_LIFT_M]
                    back = C[0] + P.PUSH_EXTRA_M
                    nb = int(np.ceil(back / P.SAMPLE_M))
                    pts = [release + (lifted - release) * 0.5, lifted] + [lifted + [back * i / nb, 0, 0] for i in range(1, nb + 1)]
                    q, wb = qR, dict(ok=True, of=len(pts))
                    for i, p in enumerate(pts):
                        r, qn = S.solve(lib.tool_down_pose(p + [0, 0, C[2] / 2], ux), wctx, reference=q, near=q,
                                        max_validate=2, gates=gates)
                        jump = None if qn is None else float(np.degrees(np.max(np.abs(qn - q))))
                        if qn is None or jump > 10:
                            wb = dict(ok=False, failed_at=i, of=len(pts), point_m=np.round(p, 4).tolist(),
                                      result=r if qn is None else dict(status='BRANCH_JUMP', jump_deg=round(jump, 1)))
                            break
                        q = qn
                    if wb['ok']:
                        wb['end_q_deg'] = lib.deg(q)
                    opt['withdraw_back'] = wb
                    back_ok = wb['ok']
                try:
                    v = S.pl.payload_layout_verdict(dict(points=[dict(q=qR.tolist())]), dict(loaded_ctx(release)(qR), world=world_static))
                    opt['payload_layout'] = dict(status=v.get('status'), min_lower_bound_m=v.get('min_lower_bound_m'),
                                                 nearest=v.get('nearest_object') or v.get('nearest'))
                except Exception as e:  # recorded only
                    opt['payload_layout'] = dict(status='NOT_EVALUATED', error=str(e)[:200])
                opt['placeable'] = bool((opt['vertical']['ok'] or opt['push'].get('ok')) and (rw.get('status') == 'OK' or back_ok))
                opt['method'] = 'VERTICAL' if opt['vertical']['ok'] else ('PUSH' if opt['push'].get('ok') else None)
                opt['withdraw'] = 'UP' if rw.get('status') == 'OK' else ('BACK_ALONG_PLUS_X' if back_ok else None)
                opts.append(opt)
                if opt['placeable'] and not full:
                    break
            entry['modes'][mode] = dict(placeable=any(o['placeable'] for o in opts), options=opts)
            if gates and entry['modes'][mode]['placeable'] and not full:
                entry['modes']['ungated'] = dict(placeable=True, same_as='gated')
                break
    finally:
        S.N.stop()
    return entry


def reason(entry, mode):
    m = entry['modes'].get(mode) or {}
    if m.get('placeable'):
        return None
    opts = m.get('options') or []
    rel = [o for o in opts if o.get('release', {}).get('status') == 'OK']
    if not rel:
        st = [o.get('release', {}).get('status') for o in opts]
        return 'SLOT_UNREACHABLE(' + '/'.join(sorted(set(str(s) for s in st))) + ')'
    if not any(o['vertical']['ok'] or o['push'].get('ok') for o in rel):
        return 'NO_HEADROOM_AND_PUSH_BLOCKED'
    return 'WITHDRAW_BLOCKED'


def placed_obj(tag, centre):
    return dict(id=f'placed_{tag}', size=C.tolist(), pose=P.carton_pose(np.asarray(centre, float), LONG_AXIS).tolist(), category='carton')


def layer_z(k):
    return P.FLOOR_Z_M + C[2] * k + C[2] / 2


# ---- scan --------------------------------------------------------------------------------------------------------
def scan(S, st, out_path):
    out = json.loads(Path(out_path).read_text(encoding='utf-8')) if Path(out_path).exists() else dict(rows=[])
    done = {r['key'] for r in out['rows']}
    out.update(wall=st['wall'], scan_y_m=SCAN_Y.tolist(), layers=LAYERS,
               note='lower layers of the same column placed below; no same-layer neighbour; A first, B only when A fails')
    xc = st['wall']['carton_centre_x_m']
    for k in range(LAYERS):
        for y in SCAN_Y:
            key = f'SCAN_L{k + 1}_y{y:+.3f}'
            if key in done:
                continue
            below = [placed_obj(f'{key}_below{j}', [xc, y, layer_z(j)]) for j in range(k)]
            t = time.monotonic()
            e = check(S, key, [xc, y, layer_z(k)], below, k)
            e.update(y_m=float(y), seconds=round(time.monotonic() - t, 1),
                     reason_gated=reason(e, 'gated'), reason_ungated=reason(e, 'ungated'))
            out['rows'].append(e)
            lib.dump(out_path, out)
            print('scan', key, 'gated', e['modes']['gated']['placeable'], e['reason_gated'],
                  'ungated', e['modes']['ungated']['placeable'], e['reason_ungated'], e['seconds'], 's', flush=True)
    return out


def layer_runs(scan_out, mode, layer):
    """Contiguous runs of placeable scan points of one layer (0-based), each [first_y, last_y]."""
    ok = {round(r['y_m'], 3): r['modes'][mode]['placeable'] for r in scan_out['rows'] if r['layer'] == layer}
    runs, cur = [], []
    for y in [round(float(v), 3) for v in scan_out['scan_y_m']]:
        if ok.get(y):
            cur.append(y)
        else:
            if cur:
                runs.append([cur[0], cur[-1]])
            cur = []
    if cur:
        runs.append([cur[0], cur[-1]])
    return runs


def refine(S, st, scan_out, out_path, step_m=0.0025, withdraw='UP', layers=None, prefix='REF'):
    """Both ends of each layer's widest scan run bisected to step_m between the last placeable and the first not
    placeable scan point (the same check as the scan, lower layers of the same column placed below). Assumes one
    boundary between the two scan points; recorded per bisection step. withdraw / layers / prefix: the back-withdraw
    diagnostic on the merged scan (refine_back.json)."""
    out = json.loads(Path(out_path).read_text(encoding='utf-8')) if Path(out_path).exists() else dict(rows=[], edges={})
    done = {r['key']: r for r in out['rows']}
    out.update(step_m=step_m, note='bisection between the 2 cm scan points at both ends of each layer widest run')
    xc = st['wall']['carton_centre_x_m']
    for mode in ('ungated', 'gated'):
        for k in range(scan_out['layers']):
            if layers is not None and k not in layers:
                continue
            runs = layer_runs(scan_out, mode, k)
            if not runs:
                continue
            a, b = max(runs, key=lambda r: r[1] - r[0])
            edge = dict(scan_run_m=[a, b])
            for side, good, bad in (('minus_y', a, round(a - 0.02, 4)), ('plus_y', b, round(b + 0.02, 4))):
                steps = []
                while abs(bad - good) > step_m + 1e-9:
                    y = round((good + bad) / 2, 5)
                    key = f'{prefix}_{mode}_L{k + 1}_y{y:+.5f}'
                    if key in done:
                        e = done[key]
                    else:
                        below = [placed_obj(f'{key}_below{j}', [xc, y, layer_z(j)]) for j in range(k)]
                        t = time.monotonic()
                        e = check(S, key, [xc, y, layer_z(k)], below, k, modes=(mode,), withdraw=withdraw)
                        e.update(y_m=y, mode=mode, seconds=round(time.monotonic() - t, 1), reason=reason(e, mode))
                        out['rows'].append(e)
                        done[key] = e
                    okk = e['modes'][mode]['placeable']
                    steps.append(dict(y_m=y, placeable=okk, reason=e.get('reason')))
                    print('refine', key, okk, e.get('reason'), e.get('seconds'), 's', flush=True)
                    if okk:
                        good = y
                    else:
                        bad = y
                edge[side] = dict(last_placeable_y_m=good, first_not_placeable_y_m=bad, steps=steps)
            out['edges'][f'{mode}_L{k + 1}'] = edge
            lib.dump(out_path, out)
    return out


def back_scan(S, st, scan_out, out_path):
    """Diagnostic: every scan point that failed only on the straight-up withdraw (WITHDRAW_BLOCKED), checked again with
    the withdraw back along +X (check(..., withdraw='UP_OR_BACK')), same placed cartons below."""
    out = json.loads(Path(out_path).read_text(encoding='utf-8')) if Path(out_path).exists() else dict(rows=[])
    done = {r['key'] for r in out['rows']}
    out.update(note='scan points WITHDRAW_BLOCKED re-checked with the withdraw back along +X (up 1 cm, out by the push '
                    'length); implementer\'s option pending the user')
    xc = st['wall']['carton_centre_x_m']
    for r in scan_out['rows']:
        for mode in ('ungated', 'gated'):
            if r.get('reason_' + mode) != 'WITHDRAW_BLOCKED':
                continue
            k, y = r['layer'], round(r['y_m'], 3)
            key = f'BACK_{mode}_L{k + 1}_y{y:+.3f}'
            if key in done:
                continue
            below = [placed_obj(f'{key}_below{j}', [xc, y, layer_z(j)]) for j in range(k)]
            t = time.monotonic()
            e = check(S, key, [xc, y, layer_z(k)], below, k, modes=(mode,), withdraw='UP_OR_BACK')
            e.update(y_m=y, mode=mode, scan_key=r['key'], seconds=round(time.monotonic() - t, 1), reason=reason(e, mode))
            out['rows'].append(e)
            lib.dump(out_path, out)
            print('back', key, e['modes'][mode]['placeable'], e['reason'], e['seconds'], 's', flush=True)
    return out


def merged_scan(scan_out, back_out):
    """The scan with the back-withdraw re-checks replacing their WITHDRAW_BLOCKED points (ungated >= gated)."""
    rows = copy.deepcopy(scan_out['rows'])
    idx = {(r['layer'], round(r['y_m'], 3)): r for r in rows}
    for b in back_out['rows']:
        r = idx[(b['layer'], round(b['y_m'], 3))]
        r['modes'][b['mode']] = dict(placeable=b['modes'][b['mode']]['placeable'], via='BACK_SCAN')
    for r in rows:
        if r['modes']['gated']['placeable']:
            r['modes']['ungated']['placeable'] = True
    return dict(scan_out, rows=rows)


def options(scan_out, mode, pitch, refined=None):
    """Full-face rectangles: k layers x n columns inside the widest y run placeable on every layer <= k.

    refined (refine.json): each layer's widest run widened to its bisected ends; the k-layer run is then the
    intersection of the refined runs of layers 1..k (no 2 cm point inside it may fail on any of those layers)."""
    rows = scan_out['rows']
    ok = {(r['layer'], round(r['y_m'], 3)): r['modes'][mode]['placeable'] for r in rows}
    ys = [round(float(y), 3) for y in scan_out['scan_y_m']]
    res = []
    for k in range(1, scan_out['layers'] + 1):
        good = [y for y in ys if all(ok.get((j, y)) for j in range(k))]
        runs, cur = [], []
        for y in ys:
            if y in good:
                cur.append(y)
            else:
                if cur:
                    runs.append(cur)
                cur = []
        if cur:
            runs.append(cur)
        if not runs:
            continue
        run = max(runs, key=lambda r: r[-1] - r[0])
        a, b = run[0], run[-1]
        source = 'SCAN_2CM'
        if refined:
            edges = [refined['edges'].get(f'{mode}_L{j + 1}') for j in range(k)]
            if all(edges):
                lo = max(e['minus_y']['last_placeable_y_m'] for e in edges)
                hi = min(e['plus_y']['last_placeable_y_m'] for e in edges)
                inside = [y for y in ys if lo - 1e-9 <= y <= hi + 1e-9]
                if lo <= a + 1e-9 and hi >= b - 1e-9 and all(all(ok.get((j, y)) for j in range(k)) for y in inside):
                    a, b, source = round(lo, 5), round(hi, 5), 'REFINED_%.1fMM' % (refined['step_m'] * 1000)
        n = int(np.floor((b - a) / pitch + 1e-9)) + 1
        slack = (b - a) - (n - 1) * pitch
        right = b - slack / 2
        cols = [round(right - i * pitch, 4) for i in range(n)]
        res.append(dict(layers=k, columns=n, cartons=k * n, y_run_m=[a, b], run_source=source, column_centres_y_m=cols))
    return res


def wall(S, st, scan_out, out_path, modes, withdraw='UP', tag='', gap_side=GAP_SIDE_M, refined_extra=None):
    """Every full-face option per mode, the largest first; gap_side other than GAP_SIDE_M is a diagnostic run (tag)."""
    pitch = C[1] + gap_side
    xc = st['wall']['carton_centre_x_m']
    ref_path = EVID / 'refine.json'
    refined = json.loads(ref_path.read_text(encoding='utf-8')) if ref_path.exists() else None
    if refined and refined_extra:                  # back-withdraw edges replace the straight-up ones of their layers
        refined = dict(refined, edges=dict(refined['edges'], **refined_extra['edges']))
    out = json.loads(Path(out_path).read_text(encoding='utf-8')) if Path(out_path).exists() else dict(runs={})
    out.update(wall=st['wall'], fill_from='PLUS_Y', order='LAYER_UP_FROM_PLUS_Y', refined_edges=bool(refined))
    out.setdefault('pitch_m', C[1] + GAP_SIDE_M)
    for mode in modes:
        rk = mode + tag
        opts = options(scan_out, mode, pitch, refined)
        out.setdefault('options', {})[rk] = opts
        if not opts:
            continue
        best = max(opts, key=lambda o: (o['cartons'], o['layers']))
        for o in [best] + [o for o in opts if o is not best]:          # the largest face first, then every other height
            name = rk if o is best else f"{rk}_{o['layers']}x{o['columns']}"
            run = out['runs'].get(name)
            if run and run.get('complete') and run.get('choice') == o:
                continue
            if run and run.get('rows'):
                out.setdefault('earlier_runs', []).append(dict(run, name=name))   # kept, e.g. the 2 cm choice before refine
            run = dict(choice=o, largest=o is best, mode=mode, withdraw=withdraw, gap_side_m=gap_side, pitch_m=pitch,
                       rows=[], complete=False)
            out['runs'][name] = run
            placed = []
            for k in range(o['layers']):
                for c, y in enumerate(o['column_centres_y_m']):
                    key = f'WALL_{name}_L{k + 1}_C{c + 1}'
                    t = time.monotonic()
                    e = check(S, key, [xc, y, layer_z(k)], placed, k, modes=(mode,), full=True, withdraw=withdraw)
                    e.update(column=c + 1, y_m=y, seconds=round(time.monotonic() - t, 1), reason=reason(e, mode))
                    run['rows'].append(e)
                    lib.dump(out_path, out)
                    print('wall', name, key, e['modes'][mode]['placeable'], e['reason'], e['seconds'], 's', flush=True)
                    placed.append(placed_obj(key, [xc, y, layer_z(k)]))
            run['complete'] = True
            run['all_placeable'] = all(r['modes'][mode]['placeable'] for r in run['rows'])
            lib.dump(out_path, out)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--part', required=True, choices=('static', 'scan', 'refine', 'back', 'refine_back', 'wall', 'wall_back'))
    ap.add_argument('--modes', default='gated,ungated')
    ap.add_argument('--gap-side-mm', type=float, default=None, help='diagnostic wall run with another column gap (tag _gap<mm>mm)')
    a = ap.parse_args()
    st = static()
    lib.dump(EVID / 'static.json', st)
    if a.part == 'static':
        print(json.dumps(st, ensure_ascii=False, indent=1, default=str)[:3000])
        return
    t0 = time.monotonic()
    S = P.Session(lib.OUT / ('p0f-native-' + a.part), 'p0f-' + a.part)
    ids = {o['id'] for o in S.world0}
    assert not any(('site_layout_' + i) in ids for i in transverse_ids()), 'transverse belt still in the world'
    try:
        if a.part == 'scan':
            scan(S, st, EVID / 'scan.json')
        elif a.part == 'refine':
            sc = json.loads((EVID / 'scan.json').read_text(encoding='utf-8'))
            refine(S, st, sc, EVID / 'refine.json')
        elif a.part == 'back':
            sc = json.loads((EVID / 'scan.json').read_text(encoding='utf-8'))
            back_scan(S, st, sc, EVID / 'back.json')
        elif a.part == 'refine_back':
            sc = json.loads((EVID / 'scan.json').read_text(encoding='utf-8'))
            bk = json.loads((EVID / 'back.json').read_text(encoding='utf-8'))
            refine(S, st, merged_scan(sc, bk), EVID / 'refine_back.json', withdraw='UP_OR_BACK',
                   layers=sorted({r['layer'] for r in bk['rows']}), prefix='REFB')
        elif a.part == 'wall_back':
            sc = json.loads((EVID / 'scan.json').read_text(encoding='utf-8'))
            bk = json.loads((EVID / 'back.json').read_text(encoding='utf-8'))
            rb = EVID / 'refine_back.json'
            extra = json.loads(rb.read_text(encoding='utf-8')) if rb.exists() else None
            gap = GAP_SIDE_M if a.gap_side_mm is None else a.gap_side_mm / 1000
            tag = '_back' + ('' if a.gap_side_mm is None else '_gap%gmm' % a.gap_side_mm)
            wall(S, st, merged_scan(sc, bk), EVID / 'wall.json', a.modes.split(','), withdraw='UP_OR_BACK', tag=tag,
                 gap_side=gap, refined_extra=extra)
        elif a.gap_side_mm is not None:
            sc = json.loads((EVID / 'scan.json').read_text(encoding='utf-8'))
            wall(S, st, sc, EVID / 'wall.json', a.modes.split(','), tag='_gap%gmm' % a.gap_side_mm, gap_side=a.gap_side_mm / 1000)
        else:
            sc = json.loads((EVID / 'scan.json').read_text(encoding='utf-8'))
            wall(S, st, sc, EVID / 'wall.json', a.modes.split(','))
    finally:
        print('timing', dict(S.N.timing, total_s=round(time.monotonic() - t0, 1)), flush=True)
        S.pl.close()


if __name__ == '__main__':
    main()
