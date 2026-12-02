"""Offline probe of the L10_C1 front loaded return (l10-centre run): is there a
collision-free way from the detach end to the release pose?

Same sim config, scene (world with the target), loaded-return context (the
recorded OMPL request: stage return, attachment, policy, allowed pairs) and
the same native checks. Experiments:
  cart  : Cartesian pitch-while-moving paths (position lerp + orientation
          slerp, IK knot by knot nearest the previous), checked as joint lines
          between dense knots with the unchanged loaded-return validate.
  ompl  : RRTConnect to each release IK option with a long budget, the
          returned path re-validated as a dense probe path.
Display/diagnostic only: no device, no motion.
"""
import json, sys, time
from pathlib import Path
import numpy as np

ROOT = Path('/home/jd/下载/code/eco65 pick and place')
sys.path.insert(0, str(ROOT/'src'))
RUN = ROOT/'outputs/sim-face-20261128/l10-centre'
ATT = RUN/'03-sim_L10_C1-front'
SUB = ATT/'sim_L10_C1-0'
def main():
    global OUT, EXPS, pl, context, qd, model, options, results
    OUT = Path(sys.argv[1]); OUT.mkdir(parents=True, exist_ok=True)
    EXPS = sys.argv[2].split(',')

    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from scipy.spatial.transform import Rotation, Slerp

    conf = load(RUN/'sim-config.json')
    attempt = json.loads((ATT/'sim-attempt.json').read_text(encoding='utf-8'))
    world, box = attempt['world'], attempt['target']
    inst = Installation.load(conf['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
    pl = SinglePlanner(conf, load_mapping(conf['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    pl.build()
    base = json.loads((SUB/'return-retry-ompl-after-pilz-audit-native.json').read_text(encoding='utf-8'))['request']
    PLANNER_KEYS = ('op', 'pipeline_id', 'planner_id', 'velocity_scale', 'acceleration_scale', 'allowed_planning_time_s',
                    'defer_output_check_to_sent_path', 'solution_path_check', 'q_goal')
    context = {k: v for k, v in base.items() if k not in PLANNER_KEYS}
    qd = np.asarray(base['q_start'], float)
    release = json.loads((ATT/'release-pose.json').read_text(encoding='utf-8'))
    Tr = np.asarray(release['goal_tcp'], float)
    options = [np.asarray(b['q'], float) for b in release['branch_options']]
    lower, upper, _, _ = pl.limits.arrays()
    deg = lambda q: '[' + ', '.join(f'{x:7.1f}' for x in np.degrees(q)) + ']'
    results = {}


    def validate(path, name):
        check = dict(context, q_start=list(map(float, path[0])), op='validate', probe_path=[list(map(float, q)) for q in path])
        audit = pl.audit_method(context)
        if audit in ('ADAPTIVE', 'ADAPTIVE_CONTACT'):
            check['sent_path_audit'] = audit
            if pl.site.get('adaptive_constraints', 'PER_GROUP') == 'PER_BODY': check['adaptive_constraints'] = 'PER_BODY'
            if pl.site.get('adaptive_rule_transforms', 'FULL_UPDATE') == 'LINK_TRANSFORMS_ONLY': check['adaptive_rule_transforms'] = 'LINK_TRANSFORMS_ONLY'
        r = pl.native_call(check, OUT, name, 600)
        clear = bool(r.get('native_valid') and r.get('legacy_intersection_valid') and r.get('path_failure') is None)
        f = r.get('path_failure') or (None if clear else r.get('failure'))
        if isinstance(f, dict): f = {k: f[k] for k in ('pair', 'edge', 'fraction', 'surface_distance_m', 'reason') if k in f}
        return clear, f


    def cart_path(waypoints, steps_per_m=100, steps_per_rad=40, name='cart'):
        """IK knots along consecutive Cartesian legs (lerp + slerp), nearest the previous knot."""
        knots = [qd.copy()]; poses = []
        for A, B in zip(waypoints[:-1], waypoints[1:]):
            ang = Rotation.from_matrix(A[:3, :3]).inv() * Rotation.from_matrix(B[:3, :3])
            n = max(2, int(np.ceil(max(np.linalg.norm(B[:3, 3]-A[:3, 3])*steps_per_m, ang.magnitude()*steps_per_rad))))
            sl = Slerp([0, 1], Rotation.from_matrix([A[:3, :3], B[:3, :3]]))
            for s in np.linspace(0, 1, n+1)[1:]:
                T = np.eye(4); T[:3, :3] = sl([s]).as_matrix()[0]; T[:3, 3] = (1-s)*A[:3, 3]+s*B[:3, 3]; poses.append(T)
        for k, T in enumerate(poses):
            sols, _ = pl.endpoint_ik(T, [list(knots[-1])], OUT, f'{name}-ik-{k}', None, list(knots[-1]))
            if not sols: return knots, f'NO_IK_AT_{k}/{len(poses)}', poses
            nxt = np.asarray(min(sols, key=lambda x: float(np.abs(np.asarray(x)-knots[-1]).sum())), float)
            step = float(np.degrees(np.max(np.abs(nxt-knots[-1]))))
            if step > 12.: return knots, f'IK_JUMP_AT_{k}/{len(poses)}_{step:.1f}deg', poses
            knots.append(nxt)
        return knots, None, poses


    try:
        pl.deadline = None
        pl.start_task_services(world, OUT); pl.start_main_worker(OUT); pl.acquire_workers(OUT, [box])
        Te = np.asarray(model.tcp(qd), float)
        print('detach end q', deg(qd)); print(' TCP', np.round(Te[:3, 3], 3), 'tool z', np.round(Te[:3, 2], 3))
        print('release TCP', np.round(Tr[:3, 3], 3), 'tool z', np.round(Tr[:3, 2], 3))
        print('limits', deg(lower), deg(upper))
        for o in options: print(' release option', deg(o), 'travel from detach end', f'{np.degrees(np.abs(o-qd)).sum():.0f} deg')
        if 'cart' in EXPS:
            # Variants: (a) straight lerp+slerp; (b) 10 / 20 cm further out along +X first (orientation kept), then the rest;
            # (c) pitch first in place after 10 cm out, then translate.
            def out_x(T, d): U = T.copy(); U[0, 3] += d; return U
            def with_rot(T, R): U = T.copy(); U[:3, :3] = R[:3, :3]; return U
            variants = dict(
                straight=[Te, Tr],
                out10_then_lerp=[Te, out_x(Te, .10), Tr],
                out20_then_lerp=[Te, out_x(Te, .20), Tr],
                out10_pitch_then_move=[Te, out_x(Te, .10), with_rot(out_x(Te, .10), Tr), Tr],
                out20_pitch_then_move=[Te, out_x(Te, .20), with_rot(out_x(Te, .20), Tr), Tr],
            )
            for name, wps in variants.items():
                t0 = time.monotonic(); knots, fail, poses = cart_path(wps, name=name)
                row = dict(waypoints=[w.tolist() for w in wps], knots=[k.tolist() for k in knots], ik_failure=fail)
                if fail is None:
                    end_err = float(np.degrees(np.max(np.abs(knots[-1]-options[0]))))
                    row['end_q'] = knots[-1].tolist()
                    clear, f = validate(knots, f'{name}-validate')
                    row.update(clear=clear, failure=f)
                print(f'[{name}] {time.monotonic()-t0:.1f}s knots {len(knots)} ik_fail {fail}', 'end', deg(knots[-1]),
                      '' if fail else f'clear {row["clear"]} {row["failure"]}', flush=True)
                if fail is None:
                    q = np.asarray(knots)
                    print('   joint travel', deg(np.abs(np.diff(q, axis=0)).sum(axis=0)), 'J5 range', f'{np.degrees(q[:, 4].min()):.1f}..{np.degrees(q[:, 4].max()):.1f}')
                results[name] = row
                (OUT/'results.json').write_text(json.dumps(results, indent=1, default=str))
        if 'prerelease' in EXPS:
            # Family A (release option 0, J5 > 0): detach end -> a point straight above the release (same
            # orientation, h higher) -> release; each leg a joint line under the unchanged loaded-return validate.
            for i in (0, 1):
                for h in (0.0, 0.02, 0.04, 0.06, 0.08, 0.10, 0.15, 0.20):
                    U = Tr.copy(); U[2, 3] += h
                    sols, _ = pl.endpoint_ik(U, [list(options[i])], OUT, f'pre-{i}-{int(h*1000)}-ik', None, list(options[i]))
                    if not sols: print(f'[pre option{i} h {h:.2f}] no IK', flush=True); continue
                    qh = np.asarray(min(sols, key=lambda x: float(np.abs(np.asarray(x)-options[i]).sum())), float)
                    c1, f1 = validate([qd, qh], f'pre-{i}-{int(h*1000)}-leg1')
                    c2, f2 = (True, None) if h == 0 else validate([qh, options[i]], f'pre-{i}-{int(h*1000)}-leg2')
                    print(f'[pre option{i} h {h:.2f}] q {deg(qh)} leg1 {c1} {f1} | leg2 {c2} {f2}', flush=True)
                    results[f'pre-{i}-{h}'] = dict(q_high=qh.tolist(), leg1=dict(clear=c1, failure=f1), leg2=dict(clear=c2, failure=f2))
                    (OUT/'results.json').write_text(json.dumps(results, indent=1, default=str))
        if 'pilz' in EXPS:
            # The two legs planned by Pilz (PTP to the point above the release, LIN straight down), as the
            # planner's return request (same pipeline settings), then the joined points validated as one probe path.
            pz = dict(base, pipeline_id='pilz_industrial_motion_planner', velocity_scale=1.0, acceleration_scale=1.0,
                      allowed_planning_time_s=25.0, defer_output_check_to_sent_path=True, solution_path_check='DEFERRED_TO_SENT_PATH_AUDIT')
            for h in (0.02, 0.05, 0.10):
                U = Tr.copy(); U[2, 3] += h
                sols, _ = pl.endpoint_ik(U, [list(options[0])], OUT, f'pz-{int(h*1000)}-ik', None, list(options[0]))
                qh = np.asarray(min(sols, key=lambda x: float(np.abs(np.asarray(x)-options[0]).sum())), float)
                r1 = pl.native_call(pl.plan_request(dict(context, q_start=list(map(float, qd))), list(map(float, qh)), False), OUT, f'pz-{int(h*1000)}-ptp', 120)
                r2 = pl.native_call(pl.plan_request(dict(context, q_start=list(map(float, qh))), Tr, True), OUT, f'pz-{int(h*1000)}-lin', 120)
                row = dict(h=h, q_high=qh.tolist(), ptp=r1.get('status'), lin=r2.get('status'))
                if r1.get('status') == 'SUCCESS' and r2.get('status') == 'SUCCESS':
                    p1 = [p['q'] for p in r1['points']]; p2 = [p['q'] for p in r2['points']]
                    clear, f = validate(p1+p2[1:], f'pz-{int(h*1000)}-validate')
                    tcp = np.asarray([model.tcp(np.asarray(q))[:3, 3] for q in p1+p2[1:]])
                    row.update(clear=clear, failure=f, points=len(p1)+len(p2)-1, motion_s=float(r1['points'][-1]['t'])+float(r2['points'][-1]['t']),
                               tcp_z_min=float(tcp[:, 2].min()), tcp_z_max=float(tcp[:, 2].max()), path=p1+p2[1:])
                print(f'[pilz h {h:.2f}] PTP {row["ptp"]} LIN {row["lin"]} clear {row.get("clear")} {row.get("failure")} '
                      f'points {row.get("points")} motion {row.get("motion_s", 0):.1f}s TCP z {row.get("tcp_z_min", 0):.3f}..{row.get("tcp_z_max", 0):.3f}', flush=True)
                results[f'pilz-{h}'] = row
                (OUT/'results.json').write_text(json.dumps(results, indent=1, default=str))
        if 'full' in EXPS:
            # The planner's own checked_segment (Pilz plan, LIN ladder, send-grid preparation, chunked final
            # sent-path audit) for both legs: PTP detach end -> above the release, LIN straight down.
            scale = pl.site['time_scale']; prog = lambda t: None
            for h in (0.02, 0.05, 0.10):
                U = Tr.copy(); U[2, 3] += h
                sols, _ = pl.endpoint_ik(U, [list(options[0])], OUT, f'full-{int(h*1000)}-ik', None, list(options[0]))
                qh = np.asarray(min(sols, key=lambda x: float(np.abs(np.asarray(x)-options[0]).sum())), float)
                row = dict(h=h, q_high=qh.tolist())
                try:
                    s1 = pl.checked_segment(dict(context, q_start=list(map(float, qd))), list(map(float, qh)), 'return', scale, OUT, prog, False, None, f'full-{int(h*1000)}-ptp')
                    q1 = np.asarray(s1['prepared']['points'][-1]['q'], float)
                    s2 = pl.checked_segment(dict(context, q_start=list(map(float, q1))), Tr, 'return', scale, OUT, prog, True, None, f'full-{int(h*1000)}-lin')
                    pts = s1['prepared']['points']+s2['prepared']['points'][1:]
                    tcp = np.asarray([model.tcp(np.asarray(p['q'], float))[:3, 3] for p in pts])
                    q2 = np.asarray(s2['prepared']['points'][-1]['q'], float)
                    row.update(result='BOTH_LEGS_PLANNED_AND_SENT_PATH_AUDIT_PASS', ptp_points=len(s1['prepared']['points']),
                               lin_points=len(s2['prepared']['points']), motion_s=len(pts)*0.005,
                               end_q=q2.tolist(), end_vs_option0_deg=float(np.degrees(np.max(np.abs(q2-options[0])))),
                               path=[p['q'] for p in pts[::4]]+[pts[-1]['q']], tcp_z=[float(tcp[:, 2].min()), float(tcp[:, 2].max())],
                               evidence=[s1.get('evidence'), s2.get('evidence')])
                except Exception as e:
                    row.update(result=f'{type(e).__name__}: {e}'[:600])
                print(f'[full h {h:.2f}] {row["result"]} motion {row.get("motion_s", 0):.1f}s end {deg(row.get("end_q", qh))}', flush=True)
                results[f'full-{h}'] = row
                (OUT/'results.json').write_text(json.dumps(results, indent=1, default=str))
        if 'lines' in EXPS:
            for i, goal in enumerate(options):
                clear, f = validate([qd, goal], f'line-option{i}')
                print(f'[line option{i}] {deg(goal)} clear {clear} {f}', flush=True)
                results[f'line-option{i}'] = dict(goal=goal.tolist(), clear=clear, failure=f)
        if 'flip' in EXPS:
            # Leg 1: straight move of the carried carton (orientation kept) along v until J5 crosses zero
            # (bisection, IK nearest the previous knot); the wrist flip there (J4 +/-180, J5 -> -J5, J6 -/+180,
            # same tool pose); leg 2: Cartesian (lerp + slerp) to the release pose, optionally through a pitch-in-place waypoint.
            def move(T, v): U = T.copy(); U[:3, 3] += v; return U
            def ik_near(T, seed, name):
                sols, _ = pl.endpoint_ik(T, [list(seed)], OUT, name, None, list(seed))
                return None if not sols else np.asarray(min(sols, key=lambda x: float(np.abs(np.asarray(x)-seed).sum())), float)
            for vname, v in (('x', np.array([1., 0, 0])), ('xy_centre', np.array([1., .35, 0])/np.linalg.norm([1., .35, 0])),
                             ('xz_down', np.array([1., 0, -.3])/np.linalg.norm([1., 0, -.3]))):
                name = f'flip-{vname}'; knots = [qd.copy()]; d = 0.; step = .01; fail = None
                while d < .40:
                    q = ik_near(move(Te, v*(d+step)), knots[-1], f'{name}-l1-{len(knots)}')
                    if q is None: fail = f'NO_IK_LEG1_{d+step:.2f}'; break
                    if np.sign(q[4]) != np.sign(knots[-1][4]) or np.degrees(np.max(np.abs(q-knots[-1]))) > 12: break
                    d += step; knots.append(q)
                if fail or d >= .40:
                    print(f'[{name}] leg1 {fail or "no J5 zero within 40 cm"} J5 {np.degrees(knots[-1][4]):.1f}', flush=True); continue
                lo_, hi_ = d, d+step; qa = knots[-1]
                for _ in range(12):
                    mid = (lo_+hi_)/2; q = ik_near(move(Te, v*mid), qa, f'{name}-bis')
                    if q is not None and np.sign(q[4]) == np.sign(qa[4]) and np.degrees(np.max(np.abs(q-qa))) < 12: lo_, qa = mid, q
                    else: hi_ = mid
                knots.append(qa); turn = np.pi if qa[3] < 0 else -np.pi
                qf = qa.copy(); qf[3] += turn; qf[4] = -qa[4]; qf[5] -= turn
                if np.any(qf < lower) or np.any(qf > upper): qf[5] += 2*turn
                Tf = np.asarray(model.tcp(qf), float); Ta = np.asarray(model.tcp(qa), float)
                pose_err = (float(np.linalg.norm(Tf[:3, 3]-Ta[:3, 3])), float(np.degrees(Rotation.from_matrix(Ta[:3, :3].T@Tf[:3, :3]).magnitude())))
                # joint-linear flip, densified so the validate checks every intermediate state
                flip = [qa+(qf-qa)*s for s in np.linspace(0, 1, 37)[1:]]
                print(f'[{name}] J5 zero at {lo_*100:.1f} cm: {deg(qa)} -> flip {deg(qf)}; pose change {pose_err[0]*1000:.2f} mm {pose_err[1]:.2f} deg', flush=True)
                for wname, mids in (('direct', []), ('pitch_first', ['pitch'])):
                    Tstart = np.asarray(model.tcp(qf), float); wps = [Tstart]
                    if mids: U = Tstart.copy(); U[:3, :3] = Tr[:3, :3]; wps.append(U)
                    wps.append(Tr)
                    seq = list(knots)+flip; fail2 = None
                    for A, B in zip(wps[:-1], wps[1:]):
                        ang = Rotation.from_matrix(A[:3, :3]).inv()*Rotation.from_matrix(B[:3, :3])
                        n = max(2, int(np.ceil(max(np.linalg.norm(B[:3, 3]-A[:3, 3])*100, ang.magnitude()*40))))
                        sl = Slerp([0, 1], Rotation.from_matrix([A[:3, :3], B[:3, :3]]))
                        for s_ in np.linspace(0, 1, n+1)[1:]:
                            T = np.eye(4); T[:3, :3] = sl([s_]).as_matrix()[0]; T[:3, 3] = (1-s_)*A[:3, 3]+s_*B[:3, 3]
                            q = ik_near(T, seq[-1], f'{name}-{wname}-l2')
                            if q is None: fail2 = f'NO_IK_LEG2'; break
                            if np.degrees(np.max(np.abs(q-seq[-1]))) > 12: fail2 = f'IK_JUMP_LEG2_{np.degrees(np.max(np.abs(q-seq[-1]))):.0f}deg'; break
                            seq.append(q)
                        if fail2: break
                    row = dict(direction=v.tolist(), flip_at_m=lo_, q_flip_from=qa.tolist(), q_flip_to=qf.tolist(), pose_change=pose_err,
                               knots=[k.tolist() for k in seq], ik_failure=fail2)
                    if fail2 is None:
                        clear, f = validate(seq, f'{name}-{wname}-validate'); row.update(clear=clear, failure=f)
                        qq = np.asarray(seq)
                        print(f'   [{wname}] knots {len(seq)} end {deg(seq[-1])} clear {clear} {f}; J4 {np.degrees(qq[:,3].min()):.0f}..{np.degrees(qq[:,3].max()):.0f}', flush=True)
                    else: print(f'   [{wname}] {fail2} at {deg(seq[-1])}', flush=True)
                    results[f'{name}-{wname}'] = row
                    (OUT/'results.json').write_text(json.dumps(results, indent=1, default=str))
        if 'ompl' in EXPS:
            budget = float(next((e.split('=')[1] for e in EXPS if e.startswith('budget=')), 120))
            for i, goal in enumerate(options):
                name = f'ompl-option{i}'
                req = dict(base, q_goal=list(map(float, goal)), allowed_planning_time_s=budget)
                req.pop('world', None) if pl.enabled('scene_handles') and False else None
                t0 = time.monotonic(); r = pl.native_call(req, OUT, name, budget+120)
                row = dict(goal=goal.tolist(), status=r.get('status'), seconds=time.monotonic()-t0)
                pts = r.get('points') or []
                if r.get('status') == 'SUCCESS' and pts:
                    path = [p['q'] for p in pts]
                    clear, f = validate(path, name+'-validate'); row.update(points=len(pts), clear=clear, failure=f, path=path,
                                                                             motion_s=float(pts[-1]['t']))
                print(f'[{name}] goal {deg(goal)} -> {row["status"]} {row["seconds"]:.1f}s', row.get('clear'), row.get('failure'), flush=True)
                results[name] = row
                (OUT/'results.json').write_text(json.dumps(results, indent=1, default=str))
    finally:
        try: pl.release_workers(OUT)
        except Exception as e: print('release_workers', e)
        pl.close()


if __name__ == '__main__':
    main()
