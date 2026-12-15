#!/usr/bin/env python3
"""Offline analysis variants of 2026-12-13 "顶3、中2、下3这8箱的连续卸货" (user: "问题主要集中在'隔远了底层顶吸够不着'和'隔近了
上层箱子无法脱垛'这两大问题上，我要你去解决这两个问题，目前所有的条件、门控和layout都允许你修改"). Never field configurations.

pull_short = _box233 + detach_outward_clearance_m [0.06, 0.02, 0.005]: the 6 cm straight pull of the user decision 2026-12-07
stays the first profile; when its chain fails, 2 cm, then 0.5 cm (schema minimum) beyond the carton's extent along the pull.

eight_r{rise_cm}_p{pre_cm} = _box233_top_touch (front grip rules of _box233 for a front-bound carton, top grip for a top-bound one)
  + detach_outward_clearance_m [0.06, 0.04, 0.02, 0.005] (straight pull shortened step by step when the longer one fails)
  + detach_outward_rise.amount_m (the OUTWARD profiles rise at least this much instead of 10 mm)
  + contact_search.top_contact.precontact_m (the approach of a top grip ends this far above the top face instead of 6 cm)
  + contact_search.top_contact.placement.min_sealing_cups 4 (placements with fewer sealing openings are not searched).
"""
import copy
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
W = ROOT / 'outputs/workbench'
BASE = W / 'single_carton.field_obsR_20261211_box233.json'
TOP = W / 'single_carton.field_obsR_20261212_box233_top_touch.json'
USER = ('用户 2026-12-13 "我要你去解决这两个问题，目前所有的条件、门控和layout都允许你修改" (顶3、中2、下3 8 箱连续卸货)')


def pull_short(base):
    c = copy.deepcopy(base)
    c['detach_outward_clearance_m'] = [0.06, 0.02, 0.005]
    c['detach_outward_clearance_basis'] = (
        f'{USER}: the 6 cm of the user decision 2026-12-07 "矮箱的余量定 6 cm" stays the first straight profile; when its '
        'chain fails, 2 cm, then 0.5 cm (schema minimum) beyond the carton\'s extent along the pull (implementer\'s values).')
    return c


def eight(top, rise, pre, least=4):
    c = copy.deepcopy(top)
    c['detach_outward_clearance_m'] = [0.06, 0.04, 0.02, 0.005]
    c['detach_outward_clearance_basis'] = (
        f'{USER}: the 6 cm of the user decision 2026-12-07 "矮箱的余量定 6 cm" stays the first straight profile; when its '
        'chain fails (the top-layer right carton: J5 at its limit near the J1 axis), 4 cm, 2 cm, 0.5 cm beyond the carton\'s '
        'extent along the pull (implementer\'s values).')
    rise_setting = dict(c.get('detach_outward_rise') or {'mode': 'WORLD_Z', 'basis': USER})
    rise_setting.update(amount_m=rise, amount_basis=(
        f'{USER}: the OUTWARD profiles rise at least {rise*100:.0f} cm (was 1 cm) so that a carton pulled out by little more than '
        'its extent clears the top of the lower carton beside its own support (5 mm above its bottom, top-layer right carton, '
        'frame dcbb19bc) before the transfer turns (implementer\'s value).'))
    c['detach_outward_rise'] = rise_setting
    t = c['contact_search']['top_contact']
    t['precontact_m'] = pre
    t['precontact_basis'] = (
        f'{USER}: the approach of a top grip ends {pre*100:.0f} cm above the top face (was contact_search.precontact_m 6 cm); '
        'with the tool straight down the TCP reaches about 5 cm farther from the J1 axis 2 cm above a 0.29 m top than 6 cm '
        'above it (kinematics, 2026-12-12) (implementer\'s value).')
    t['placement']['min_sealing_cups'] = least
    t['placement']['basis'] += (f'; {USER}: at least {least} sealing openings (one row of 3 has no lever against peeling; '
                                'implementer\'s value)')
    return c


def final(top, z=0.36):
    """The one configuration for all three layers: _box233_top_touch (6 cm straight pull and every rule of _box233 for a
    front-gripped carton) + top precontact 2 cm + at least 4 sealing openings + grip_face_policy (top grip at or below
    max_top_z_m, front grip above it). The outward rise and the straight clearance stay as in _box233."""
    c = copy.deepcopy(top)
    t = c['contact_search']['top_contact']
    t['precontact_m'] = 0.02
    t['precontact_basis'] = (
        f'{USER}: the approach of a top grip ends 2 cm above the top face (was contact_search.precontact_m 6 cm); with the tool '
        'straight down the TCP reaches about 5 cm farther from the J1 axis there (kinematics 2026-12-13: two rows on a '
        'second-layer top from a base shift of 0.12-0.14 m instead of 0.17-0.19 m) (implementer\'s value).')
    t['placement']['min_sealing_cups'] = 4
    t['placement']['basis'] += (f'; {USER}: at least 4 sealing openings (one row of 3 has no lever against peeling; '
                                'implementer\'s value)')
    c['grip_face_policy'] = dict(mode='TOP_FACE_AT_OR_BELOW_HEIGHT_ELSE_FRONT', max_top_z_m=z, basis=(
        f'{USER}: a measured carton whose measured top is at or below {z} m (base z) is gripped on its top, one above it on '
        'its front: the top layer of job 51dcb764 (tops 0.44 m, out of a tool-down reach) on its front, the second layer '
        '(0.29 m) and the bottom layer (0.12 m) on their tops; the limit is the implementer\'s value between them.'))
    return c


def single(top, step=0.14, lift=0.03):
    """One base position for all three layers (user 2026-12-13 "机械臂底座的位置只能有一个"): final + detach_side_step with a
    lift: a wall-side carton whose straight pulls all failed is first raised straight up by ``lift``, then stepped away
    from its wall by up to ``step`` (within the free gap), then pulled out as the OUTWARD profile pulls (6 cm beyond its
    extent, 1 cm rise) - the top-layer right carton at a base shift of 0.12-0.15 m, where the second layer's top can be
    reached, stepped into the emptied middle slot."""
    c = final(top)
    ds = dict(c['detach_side_step'])
    ds['step_m'] = step
    ds['lift_m'] = lift
    ds['lift_basis'] = (
        f'{USER}; 用户 2026-12-13 "机械臂底座的位置只能有一个": with the base at 0.12-0.15 m along -X (the second layer\'s top '
        'reachable) the top-layer right carton\'s straight pull drives J5 to its limit near the J1 axis (J5 = 88.5 deg - J1 '
        'with the tool along -X, only for a carton on the +Y side), and a shortened pull leaves its transfer sweeping over '
        f'the second layer\'s top; raised {lift*100:.0f} cm (over the lower layer\'s top, 5 mm above its envelope bottom) and '
        f'stepped up to {step*100:.0f} cm towards the emptied middle slot it is pulled out as the middle carton is '
        '(kinematic screen 2026-12-13: steps 6-12 cm still break at the end of the pull, 14 cm does not) (implementer\'s values).')
    c['detach_side_step'] = ds
    return c


NOSTOP_NAME = 'single_carton.field_obsR_20261214_eight_nostop.json'


def nostop(c):
    """``single`` + continuous_job.grip_failed_streak (user 2026-12-14 "目前都在没有开真空泵的条件下来测试运动规划，所以把
    '三轮吸附未确认而停止'的条件去掉"): consecutive grip-failed rounds no longer end the job; every completed round counts
    toward the box count. Planning unchanged."""
    c = json.loads(json.dumps(c))
    c['continuous_job']['grip_failed_streak'] = dict(
        mode='NO_JOB_STOP_EVERY_COMPLETED_ROUND_COUNTS_TOWARD_THE_BOX_COUNT',   # continuous.job.GRIP_FAILED_STREAK_MODE (test)
        basis='User decision 2026-12-14 "目前都在没有开真空泵的条件下来测试运动规划，所以把\'三轮吸附未确认而停止\'的条件去掉" '
              '(field job f496bca5: pump off, three rounds GRIP_PRESSURE_TIMEOUT ended the job GRIP_FAILED_REPEATEDLY before '
              'the bottom layer); every completed round counts toward the box count so that the job still ends at the '
              'operator\'s count (implementer\'s reading).')
    return c


NORECHECK_NAME = 'single_carton.field_obsR_20261214_eight_norecheck.json'
USER_1214 = ('用户 2026-12-14 "一是取消箱间复核，我记得之前说过取消，但一直没取消掉，…三是一次正常的\u201c规划不出\u201d之后保留常驻进程池，'
             '四是D按你的意见改"; "\u201c关节在 0.55 s 内的变化不超过 0.02°\u201d，这个阈值太严格了，要放宽"')


def norecheck(c):
    """``nostop`` + the four items of 2026-12-14 (field jobs 89ae9ad9 / d47746a3 / 38a94eaa):
    continuous_job.batch.between_carton_recheck (no 6d frame between cartons; the start from the live joints),
    resident_pool_after_no_plan (a normal no-plan keeps the resident workers), geometry.no_depth_detection_policy
    (a detection without valid depth whose 8 px ring lies outside the workspace is outside it) and stationary_rule
    (stationary position range 0.1 deg instead of 0.02 deg)."""
    c = json.loads(json.dumps(c))
    c['continuous_job']['batch']['between_carton_recheck'] = dict(
        mode='OFF_START_FROM_LIVE_JOINTS',   # continuous.job.RECHECK_OFF_MODE (test)
        basis=f'{USER_1214}: no 6d recheck frame between the cartons of a batch, also after a grip failure (job 89ae9ad9: the '
              'recheck frame after the empty return waited 4 s for 0.02 deg and the job ended OBSERVATION_TIMEOUT); the cycle '
              'item stays, the start item is judged on the live joints (tolerance 0.02 deg, else the approach is replanned '
              'from the joints at rest within the hard cap 0.5 deg) (implementer\'s reading).')
    c['resident_pool_after_no_plan'] = dict(
        mode='KEPT_FOR_THE_NEXT_TASK',   # single_carton.lifecycle.POOL_AFTER_NO_PLAN_MODE (test)
        basis=f'{USER_1214}: a planning result without a plan (no complete plan, budget exhausted) keeps the resident worker '
              'pool for the next task (reset as after every task); a cancellation or a worker failure still closes it.')
    c['geometry']['no_depth_detection_policy'] = dict(
        mode='RING_DEPTH_OUTSIDE_WORKSPACE_IS_OUTSIDE',   # single_carton.perception.NO_DEPTH_RING_MODE (test)
        ring_px=8, min_ring_points=20,
        basis=f'{USER_1214} (item D): a detection whose mask has no valid depth is outside the workspace when at least 20 valid '
              'returns of the 8 px ring around its mask lie all outside the workspace (frame 930c593e det 4: 48 returns, the '
              'nearest 1.77 m away, none inside; 12 px reached the stack) (implementer\'s values).')
    c['stationary_rule'] = dict(
        mode='RELAXED_POSITION_RANGE',   # single_carton.perception.STATIONARY_RULE_MODE (test)
        range_deg=0.1,
        basis=f'{USER_1214}: the stationary position range becomes 0.1 deg over the 0.4 s window (speed 0.5 deg/s, gap 0.1 s, '
              'frame age and pairing unchanged; job 89ae9ad9: 0.17 deg residual still converging after the return, '
              'encoder jitter at rest <= 0.006 deg); the start tolerance 0.02 deg and hard cap 0.5 deg are unchanged, a start '
              'between them is replanned from the live joints before execution (implementer\'s value).')
    return c


TOPENV_NAME = 'single_carton.field_obsR_20261215_eight_topenv.json'
USER_1215 = ('用户 2026-12-15 "一是\u201c第三层右箱的箱顶后边缘有十几个点高出顶面约 4 mm，整个顶面的包络跟着抬高到平面上方 5.45 mm\u201d，'
             '这个处理明显是因小失大，不合理，要改"')


def topenv(c):
    """``norecheck`` + grip_face_policy.rebound_face_envelope (2026-12-15): the rebound face's envelope is raised above plane
    + allowance only by a coherent group of samples outside the mask's edge band."""
    c = json.loads(json.dumps(c))
    c['grip_face_policy']['rebound_face_envelope'] = dict(
        mode='EDGE_BAND_AND_ISOLATED_SAMPLES_DO_NOT_RAISE',   # single_carton.top_grip.ENVELOPE_MODE (test)
        edge_band_px=7, coherent_pixels=30,
        basis=f'{USER_1215}: the rebound face (a carton rebound from its front to its top) stays plane + 3 mm depth-noise '
              'allowance; an accepted sample above it raises it only when it lies more than 7 px from the target mask\'s '
              'border and belongs to an 8-connected group of at least 30 such pixels. Frame bf8a51ea: every sample above it '
              '(368) lay 1-7 px from the mask border along the back edge, where the camera sees the top at a grazing angle and '
              'the depth mixes the top with what lies behind it; 5.45 -> 3.00 mm, the rigid cup insert 1.25 -> 3.7 mm of the '
              'required 1.5 mm. Values are the 2026-12-11 recheck tolerance\'s band and group size (implementer\'s values).')
    return c


def main():
    base = json.loads(BASE.read_text()); top = json.loads(TOP.read_text())
    out = {'pull_short': pull_short(base)}
    for rise in (0.01, 0.04):
        for pre in (0.02,):
            out[f'r{round(rise*100):02d}_p{round(pre*100):02d}'] = eight(top, rise, pre)
    out['final'] = final(top)
    out['single'] = single(top)
    for name, c in out.items():
        path = W / f'single_carton.field_obsR_20261213_eight_{name}.json'
        if path.is_symlink():
            path.unlink()
        path.write_text(json.dumps(c, ensure_ascii=False, indent=2) + '\n')
        print(path.relative_to(ROOT))
    path = W / NOSTOP_NAME
    path.write_text(json.dumps(nostop(out['single']), ensure_ascii=False, indent=2) + '\n')
    print(path.relative_to(ROOT))
    path = W / NORECHECK_NAME
    path.write_text(json.dumps(norecheck(nostop(out['single'])), ensure_ascii=False, indent=2) + '\n')
    print(path.relative_to(ROOT))
    path = W / TOPENV_NAME
    path.write_text(json.dumps(topenv(norecheck(nostop(out['single']))), ensure_ascii=False, indent=2) + '\n')
    print(path.relative_to(ROOT))


if __name__ == '__main__':
    main()
