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


# User decisions of 2026-12-10 on the full-face simulation ("我的意见。一是L1–L5够不着就算了，从够得着的地方开始搞，二是L10、L11升降
# 超程，放置位不必固定在纵带的固定位，放到横带和纵带（x坐标小于机械臂基座的位置）上都行，三是L11和L10的C1，这俩都撞左壁，可以尝试吸附后先
# 沿+Y运动再沿+X脱垛，或者吸箱子的右侧面，高层靠厢体两侧的箱子，在直线脱垛失败后，都可以用此规则，四是L11、L10和L9的C3，这三在转运段都撞
# 下箱。若是放纵带，则可以尝试脱垛后多沿+X方向运动一段。五是L9的C3，可以直线脱垛后，若是放横带（优先），可以直线脱垛后放横带；若是放纵带，
# 则可以尝试脱垛后多沿+X方向运动一段，六是L8的C3，可以尝试吸附后先沿-Y运动再沿+X脱垛，或者吸箱子的左侧面，七是L7的C2和C3，他们俩都可以
# 顶吸后放到横带上，为什么没有放呢，八是L6和C1，有没有试一下顶吸和吸右侧面，九是L4和L5，这些低层箱，首选顶吸放横带，再把对大臂和小臂的
# 构型限制去掉。十是，沿着y轴方向的两段传送带都是横带"), applied with --decisions-20261210:
REQUEST_20261210 = ('2026-12-10 十条意见：从够得着的层开始（L4 起）；L10/L11 横带、纵带不固定放置位；靠侧板的箱先侧移再 +X 脱垛或吸内侧面；'
                    '放纵带时脱垛后多拉 +X；L9 C3 横带优先；L7 顶吸放横带；L6 C1 顶吸和右侧面；L4/L5 顶吸优先、去掉大臂构型限制；沿 Y 的两段带都是横带')
MIN_LAYER_20261210 = 4               # item 1 (L1-L3 not attempted; L4/L5 by item 9)
FREE_ARM_LAYERS_20261210 = (4, 5)    # item 9: the 45 deg upper-arm gate removed for these layers
FREE_RELEASE = dict(mode='ANY_POINT_ON_THE_TRANSVERSE_BELTS_LIFT_CLAMPED',
                    receiver_part_patterns=['BAS01-B200-L300.*_pdd', 'BAS01-B200-L250.*_pdd'],
                    lift_offsets_m=[0.0, -0.15, -0.30, -0.45],
                    basis='User 2026-12-10 items 2 / 5 / 10 ("放置位不必固定 ... 放到横带 ... 上都行", "若是放横带（优先），可以直线脱垛后放横带", '
                          '"沿着y轴方向的两段传送带都是横带"): both belts along Y (STEP layout_part_356 on the lift, layout_part_387 behind it), '
                          'the lift at the synchronised height clamped into its range, then 15 / 30 / 45 cm lower (offsets: implementer values)')
SIDE_CONTACT = dict(mode='SIDE_FACE_CENTER_LONG_SIDE_ALONG_FACE_LENGTH', long_side_toward=['+Z', '-Z'], max_normal_from_horizontal_deg=20.,
                    basis='User 2026-12-10 items 3 / 6 / 8 ("吸箱子的右侧面", "吸箱子的左侧面"): the inner side face of a carton beside a side '
                          'panel, array centred, long side along the longer (vertical) side of the face, both directions')
TWO_LEG = dict(mode='LATERAL_OR_LIFT_THEN_OUT_OF_STACK', out_of_stack_base_xy=[1.0, 0.0], side_walls_y_m=list(face.PANEL_Y), near_wall_m=0.06,
               lateral_shift_m=[0.06, 0.12], lateral_rise_m=0.01, top_lift_m=[0.02], pull_clearance_m=0.06,
               basis='User 2026-12-10 items 3 / 6 ("吸附后先沿+Y运动再沿+X脱垛", "先沿-Y运动再沿+X脱垛"; side-panel cartons after their straight '
                     'detach fails) and item 7 (L7 top grips: the 19 cm straight lift ran out of reach): first leg 6 / 12 cm away from the '
                     'nearer panel with 1 cm rise (front grips within 6 cm of a panel; side grips along their face normal), or a 2 cm lift '
                     '(top grips); second leg out of the stack along base +X by the extent + 6 cm (the configured clearance); shifts, '
                     'rise, lift and wall reach are implementer values')
OUTWARD_CLEARANCES = [0.06, 0.16, 0.26]   # item 4 ("多沿+X方向运动一段"): +10 / +20 cm straight profiles (implementer's values)
REGION_20261210 = dict(x_m=[-0.18, -0.02], y_m=[-0.34, -0.26], step_m=0.02,
                       basis='User 2026-12-10 item 2 ("放置位不必固定在纵带的固定位 ... 纵带（x坐标小于机械臂基座的位置）"): the tool-down release '
                             'anywhere over the longitudinal belt STEP layout_part_404 (lower end x >= -0.197, y -0.398..-0.188) with the TCP at '
                             'x < 0 (in front of the base), carton inside the belt width; 2 cm grid (45 points; bounds: implementer values)')


# Second round, user 2026-12-10 ("一是要尽可能保证吸盘都吸附到箱面，吸具可以水平或竖直 ... 二是落箱的时候要保证箱子的边平行于横带和纵带的
# 边，三是横带要升降动起来，纵带随横带升降，四是L8的C3，在规划时又出现了J1逆时针转大半圈的情况，这个要杜绝。再就是既然正吸不行，为什么不尝试
# 顶吸？顶吸如果够不着，可以不要求吸盘完全附着箱面 ... 五是L6的C1，适当放宽大臂门限制，也可以尝试非吸盘全密封的顶吸，六是L5由去掉大臂门
# 改为适当放宽大臂门 ... 七是L4由去掉大臂门改为适当放宽大臂门"; asked: item 3 "按现状来", the relaxed gate "你先逐渐放开、依次测试，最后我再
# 来定"), applied with --decisions-20261210b (implies --decisions-20261210, except that L4 / L5 keep a relaxed gate):
REQUEST_20261210B = ('2026-12-10 第二轮：吸盘尽量全吸（吸具水平或竖直）；落箱边平行于带边；升降按现状；杜绝 J1 大转；顶吸够不着时允许部分吸附；'
                     'L4、L5、L6 C1 适当放宽大臂门（逐步放开、依次测试，用户再定）')
GATE_LAYERS_20261210B = (4, 5, 6)
ORIENTATION = dict(orientation='MOST_SEALS_LONG_SIDE_Y_OR_Z',
                   orientation_basis='User 2026-12-10 "要尽可能保证吸盘都吸附到箱面，吸具可以水平或竖直": the array lying (long side along Y) '
                                     'and standing (along Z), most seals first (on the 175 x 133 face: lying 12, standing 9)')
TOP_PARTIAL = dict(mode='TOWARD_ROBOT_AFTER_CENTRED', steps_m=[0.0225, 0.045, 0.0675, 0.09], min_sealing=4,
                   basis='User 2026-12-10 "顶吸如果够不着，可以不要求吸盘完全附着箱面": after the centred top grips, the array moved toward '
                         'the robot by half / one / one and a half / two cup pitches (45 mm), at least 4 seals (implementer values)')
EDGE_ALIGNMENT = dict(mode='CARTON_EDGES_PARALLEL_TO_BASE_XY',
                      basis='User 2026-12-10 "落箱的时候要保证箱子的边平行于横带和纵带的边" (as 2026-12-09 "释放时要求箱子的边要平行于x轴或y轴"): '
                            'the tool-down release on the longitudinal belt turned about the vertical so the carton edges lie along base X/Y; '
                            'plan A keeps the grasp attitude (edges along X/Y at rest stay so, recorded)')
J1_WINDOW_DEG = [-60.0, 120.0]
J1_BASIS = ('User 2026-12-10 "L8的C3，在规划时又出现了J1逆时针转大半圈的情况，这个要杜绝": J1 -60..120 deg in every IK branch and state '
            '(observation start 92 deg, stack contacts -25..47 deg, releases on both belts 1..68 deg in the 12-10 runs; the L8 C3 release '
            'branch at J1 -98..-114 deg, whose return turned J1 about 190 deg, is outside; implementer values)')


# User 2026-12-12 ("你的路径规划要做几点改进，一是从上箱的释放点直接去下一箱的抓取点，相邻两箱的抓放要衔接起来，二是所有箱子尽量放横带，
# 落箱高度是箱底-5cm，三是把横带升降加入抓放环节，参考https://github.com/QGG716/pick-and-place-simulation/tree/feat/v0.5-moveit2-native-
# single-carton，四是横带达不到落箱高度要求的，才放纵带"), applied with --decisions-20261212 (implies --decisions-20261210b):
REQUEST_20261212 = ('2026-12-12：上箱释放后直接去下一箱（相邻两箱衔接）；尽量放横带，落箱高度 = 箱底 − 5 cm；横带升降加入抓放环节（参考 v0.5 '
                    '的升降外部轴）；横带达不到落箱高度的才放纵带')
FREE_RELEASE_SYNC = dict(mode='ANY_POINT_ON_THE_TRANSVERSE_BELTS_LIFT_SYNCHRONISED',
                         receiver_part_patterns=list(FREE_RELEASE['receiver_part_patterns']),
                         basis='User 2026-12-12 "所有箱子尽量放横带，落箱高度是箱底-5cm ... 横带达不到落箱高度要求的，才放纵带": both belts along Y '
                               '(layout_part_356 and layout_part_387 both ride the lift top plate), the lift only at the synchronised height '
                               '(belt = rest bottom - 5 cm); outside the lift range LIFT_OUT_OF_RANGE and plan B (no clamp, no lower offsets)')
LIFT_SPEED_M_S = 0.05      # implementer's value pending calibration (task 2026-12-07: "标定时顺便测出升降速度")
DWELL_S = 1.0              # grip / release dwell of the timeline (the viewer's display pause; the field dwell follows the pressure gate)
CHAIN_BASIS = ('User 2026-12-12 "从上箱的释放点直接去下一箱的抓取点，相邻两箱的抓放要衔接起来": carton k+1 is planned from carton k\'s end '
               '(plan A: the withdraw end; plan B: the release pose), its empty return still planned to the observation start (used only '
               'by the last carton or when the chained start has no plan / the lift cannot move there). Lift (task 2026-12-07 4.4, '
               'v0.5 COUPLED_LIFT "机器人静止、升降移动"): the lift moves only with the robot at rest and the belts empty (after the '
               'previous carton\'s clearing time), checked once against the envelope the moving parts sweep; the next segment starts '
               'after the lift has arrived. Within a layer (no lift move) the next approach also waits for the transverse belt to '
               'clear (user decision 2026-12-07 5 "等清空后再规划"); after a longitudinal release the previous drop envelope is an '
               'obstacle of approach / contact / detach and the transfer waits for the clearing time (rule L 2026-12-03)')


# User 2026-12-13 "适当放开上臂门，再试试L5和L4未卸下的箱子" (with 2026-12-10 "你先逐渐放开、依次测试，最后我再来定"), applied with
# --resume-chain RUN --gate-steps-deg ...: a second pass over the cartons a finished 2026-12-12 chain left, continuing that chain
# (its end pose, lift height, clock and previous carton), the upper-arm gate of L4-L6 opened step by step per carton.
REQUEST_20261213 = '2026-12-13：适当放开上臂门，再试试 L5 和 L4 未卸下的箱子（接着 12-12 连续卸完的状态，第二遍）'
GATE_STEPS_BASIS = ('User 2026-12-13 "适当放开上臂门，再试试L5和L4未卸下的箱子" with 2026-12-10 "你先逐渐放开、依次测试，最后我再来定": per '
                    'carton the upper-arm gate of L4-L6 is opened step by step and the first step with a complete plan is kept; the '
                    'transverse belt over every step first, then the longitudinal belt (2026-12-12 "所有箱子尽量放横带 ... 横带达不到落箱'
                    '高度要求的，才放纵带"); within a step the chained start first, then the observation start (2026-12-12 chain rule). '
                    'Steps and the 90 deg cap (upper arm horizontal, the 12-10 sweep 50-90) are implementer values; the soft posture '
                    'preference, the arm-facing rule, the J1 window and every other check unchanged')
RESUME_BASIS = ('User 2026-12-13 "再试试L5和L4未卸下的箱子": the cartons the earlier chain unloaded stay gone, the ones it left (not '
                'unloaded, or not attempted under one) are tried again in the continuous-job order, continuing its chain from the end '
                'of its last unloaded carton (end pose, lift height, clock, that carton\'s release, clearing and empty return); its '
                'attempt folders are linked, so the merged report and timeline cover the whole face')


def parse_gate_steps(text):
    """--gate-steps-deg: ascending distinct upper-arm gates (deg), each within 45..180."""
    steps = [float(x) for x in str(text).split(',') if x.strip()]
    if not steps or any(not 45. <= g <= 180. for g in steps) or steps != sorted(set(steps)):
        raise SystemExit('GATE_STEPS_DEG: ascending distinct values within 45..180')
    return steps


def resume_state(run_dir):
    """The finished chain of an earlier --decisions-20261212 run (2026-12-13 second pass): its report, the ids it unloaded
    and left, and the chain state after its last unloaded carton (end pose, lift height, clock, the previous-carton
    record the next carton's waits, drop obstacle and fallback return need)."""
    run_dir = Path(run_dir)
    rep = json.loads((run_dir / 'simulation-report.json').read_text(encoding='utf-8'))
    rec = rep.get('chain') or {}
    if not rec.get('complete') or not rec.get('events'):
        raise SystemExit('RESUME_CHAIN_NEEDS_A_FINISHED_DECISIONS_20261212_RUN')
    rows = rep['results']
    done = [r for r in rows if r['result'] == 'UNLOADED']
    left = [r['id'] for r in rows if r['result'] in ('NOT_UNLOADED', 'NOT_ATTEMPTED_CARTON_ON_TOP')]
    if not done:
        raise SystemExit('RESUME_CHAIN_RUN_UNLOADED_NOTHING')
    last = max(done, key=lambda r: r['chain']['t_end_s'])
    ch = last['chain']
    plan = json.loads((run_dir / ch['folder'] / 'plan.json').read_text(encoding='utf-8'))
    segs = plan['segments']
    end_q = [s for s in segs if s['stage'] != 'return_empty'][-1]['prepared']['points'][-1]['q']
    ret_k = next(k for k, s in enumerate(segs) if s['stage'] == 'return_empty')
    prev = dict(id=last['id'], release_to=last['release_to'], t_release=float(ch['t_release_s']),
                clear_at=float(ch['t_release_s']) + float(ch['clearing']['clearing_time_s']),
                return_s=len(segs[ret_k]['prepared']['points']) * 0.005, drop=released_drop(plan, dict(id=last['id']), last['plan']),
                folder=ch['folder'], return_index=ret_k)
    return dict(report=rep, done=[r['id'] for r in done], left=left, q=np.asarray(end_q, float), h=float(rec['lift_h_end_m']),
                t=float(ch['t_end_s']), prev=prev, events=[e for e in rec['events'] if e['kind'] != 'return_last'],
                h_home=rec.get('lift_h_start_m'), last=last['id'])


def link_attempts(src, out):
    """Relative links in ``out`` to every attempt folder of the earlier run (``NN-<carton>-...``); returns how many."""
    import os
    import re
    n = 0
    for p in sorted(Path(src).iterdir()):
        if p.is_dir() and re.match(r'\d\d-sim_', p.name):
            (out / p.name).symlink_to(os.path.relpath(p, out)); n += 1
    return n


def sim_box(spec, grip, index):
    """face.sim_box with the grip named as the planner names it; SIDE binds the carton's inner side face (the one away
    from the nearer side panel; user 2026-12-10)."""
    if grip != 'SIDE':
        return face.sim_box(spec, 'FRONT' if grip == 'FRONT' else 'TOP', index)
    box = face.sim_box(spec, 'FRONT', index)
    c = np.asarray(spec['centre'], float); ext = face.extent_of(spec)
    n = np.array([0., 1., 0.]) if inner_side(spec) > 0 else np.array([0., -1., 0.])
    u, v = (np.eye(3)[2], np.eye(3)[0]) if n[1] > 0 else (np.eye(3)[0], np.eye(3)[2])
    R = np.column_stack((u, v, n)); size = np.abs(R.T @ ext)
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = c
    f = face.face(c + n * size[2] / 2, n, u, v, size[:2])
    geom = dict(pose=T.tolist(), size_m=size.tolist(), corners_m=box['corners_m'], faces=[f])
    box.update(deepcopy(geom), measured_box=deepcopy(geom), measured_size_m=size.tolist(),
               collision_envelope={k: geom[k] for k in ('pose', 'size_m', 'corners_m')}, observed_faces=['sim_known_side'])
    return box


def inner_side(spec):
    """+1 when the carton's inner side is +Y (it stands nearer the -Y panel), -1 for the +Y panel; 0 = middle."""
    lo, hi = face.PANEL_Y; c = float(spec['centre'][1]); half = float(face.extent_of(spec)[1]) / 2
    gaps = (c - half - lo, hi - c - half)
    if min(gaps) > TWO_LEG['near_wall_m']:
        return 0
    return 1 if gaps[0] < gaps[1] else -1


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
    p.add_argument('--decisions-20261210', action='store_true',
                   help='apply the user decisions of 2026-12-10 (layers from L4, free release on both transverse belts, two-leg '
                        'detach, side grips, longer straight pulls, larger longitudinal region, no upper-arm gate on L4/L5)')
    p.add_argument('--decisions-20261210b', action='store_true',
                   help='second round of 2026-12-10 (implies --decisions-20261210): most-seal array orientation, partial top grips '
                        'toward the robot, release edges along the belts, J1 window, relaxed upper-arm gate on L4-L6')
    p.add_argument('--relaxed-gate-deg', type=float, help='upper-arm gate (deg) on L4-L6 with --decisions-20261210b (user: "逐渐放开、依次测试")')
    p.add_argument('--decisions-20261212', action='store_true',
                   help='2026-12-12 (implies --decisions-20261210b): chained cartons (next approach from the previous end), lift moves '
                        'between cartons in the timeline, transverse release only at the synchronised height, else longitudinal')
    p.add_argument('--lift-speed-m-s', type=float, default=LIFT_SPEED_M_S, help='lift speed of the timeline (implementer value, pending calibration)')
    p.add_argument('--resume-chain', help='finished --decisions-20261212 run folder: try the cartons it left, continuing its chain (2026-12-13)')
    p.add_argument('--gate-steps-deg', help='upper-arm gates of L4-L6 tried in turn per carton, e.g. 65,70,75,80,90 (needs --decisions-20261212; '
                                            'user 2026-12-13 "适当放开上臂门")')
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
    if getattr(a, 'decisions_20261210', False):
        rs['transverse']['free_release'] = deepcopy(FREE_RELEASE)
        cfg['contact_search']['side_contact'] = deepcopy(SIDE_CONTACT)
        cfg['detach_two_leg_profiles'] = deepcopy(TWO_LEG)
        cfg['detach_outward_clearance_m'] = list(OUTWARD_CLEARANCES)
        cfg['detach_outward_clearance_basis'] = 'User 2026-12-10 item 4 "若是放纵带，则可以尝试脱垛后多沿+X方向运动一段": 6 cm, then 16 / 26 cm'
        cfg['release_pose'] = dict(cfg['release_pose'], position_region=deepcopy(REGION_20261210))
    if getattr(a, 'decisions_20261210b', False):
        from unloading_sim.workbench.single_carton.optimization_defaults import SINGLE_CONTACT
        cfg['contact_search']['top_contact'] = dict(cfg['contact_search']['top_contact'], partial_seal_shift=deepcopy(TOP_PARTIAL))
        # The code-default single contact written out with the orientation choice (an explicit value replaces the default).
        cfg['contact_search']['single_contact'] = dict(deepcopy(cfg['contact_search'].get('single_contact') or SINGLE_CONTACT), **ORIENTATION)
        cfg['release_pose'] = dict(cfg['release_pose'], edge_alignment=deepcopy(EDGE_ALIGNMENT))
        # posture_preference keys are filled one by one by the code defaults; the J1 window is added explicitly.
        cfg['posture_preference'] = dict(cfg['posture_preference'], j1_window_deg=list(J1_WINDOW_DEG),
                                         basis=cfg['posture_preference']['basis'] + '; ' + J1_BASIS)
    if getattr(a, 'decisions_20261212', False):
        rs['transverse']['free_release'] = deepcopy(FREE_RELEASE_SYNC)
    cfg['native_ompl_budget_s'] = a.ompl_budget_s
    cfg['native_ompl_budget_basis'] = f'SIMULATION 2026-12-09: OMPL fallback budget {a.ompl_budget_s} s (a search setting only)'
    path = out / 'sim-config.json'; path.write_text(json.dumps(cfg, ensure_ascii=False, indent=1), encoding='utf-8')
    return path, bounds, cfg


LOADED_STAGES = ('detach', 'return', 'transfer', 'detach_transfer')


def lift_height(pl, plan, got):
    """The lift height a found plan needs: plan A its synchronised group, plan B the home height (task 2026-12-07 4.4)."""
    return float(got['plan_a']['h_m']) if plan == 'A' else float(pl.release_strategy['home_lift']['h_m'])


def lift_sweep_check(pl, q_rest, world_t, box, got, h_from, h_to, folder):
    """None without a lift move; else the robot held at rest at q_rest (unloaded, no contact permission) against the
    envelope the lift parts sweep from h_from to h_to (transverse_sync.world_at_lift h_high; 2026-12-12)."""
    from unloading_sim.workbench.single_carton import transverse_sync as ts, transverse_plan as tp
    if abs(float(h_to) - float(h_from)) < 1e-9:
        return None
    mech, T, _, layout = tp.mechanism(pl)
    lo, hi = sorted((float(h_from), float(h_to)))
    swept = ts.world_at_lift(world_t, mech, T, lo, layout['excluded_part_ids'], layout['source_sha256'],
                             (pl.site.get('site') or {}).get('workspace_bounds_m'), h_high=hi)
    context = pl.context(np.asarray(q_rest, float), swept, box, got['candidate'], 'return_empty')
    result = pl.native_call(dict(context, op='validate'), folder, 'lift-sweep', 120)
    failure = result.get('failure') if isinstance(result.get('failure'), dict) else {}
    rec = dict(valid=bool(result.get('native_valid') and result.get('legacy_intersection_valid')), h_from_m=float(h_from), h_to_m=float(h_to),
               q_rest_deg=np.rad2deg(np.asarray(q_rest, float)).round(3).tolist(), pair=failure.get('pair'),
               surface_distance_m=failure.get('surface_distance_m'), objects=len(swept),
               rule='ROBOT_AT_REST_AGAINST_THE_LIFT_SWEEP_ENVELOPE: mechanism.boxes(h_lo, h_hi), translations exact, turning belt sampled '
                    'and padded (the 2026-10-19 v0.5 COUPLED_LIFT checked 10 mm steps); unchanged return_empty rules')
    (folder / 'lift-sweep-check.json').write_text(json.dumps(rec, ensure_ascii=False, indent=1, default=str), encoding='utf-8')
    return rec


def released_drop(got, box, plan):
    """Plan B: the released carton its empty return was planned with, as the next carton's drop obstacle (rule L)."""
    if plan != 'B':
        return None
    for s in got['segments']:
        carton = (((s.get('evidence') or {}).get('released_carton') or {}).get('released_carton'))
        if isinstance(carton, dict) and carton.get('size') is not None and carton.get('pose') is not None:
            return dict(object=dict(id='previous-release-' + box['id'], size=list(carton['size']), pose=carton['pose'], category='released_carton'),
                        source_object_id=box['id'],
                        basis='USER_DECISION_L_2026_12_03_PREVIOUS_DROP_ENVELOPE_UNTIL_THE_TRANSFER_GATE_SAME_AS_ITS_RETURN_WORLD')
    return None


def clearing_for(pl, cfg, plan, got, box, h):
    """Seconds until the released carton has left: plan A the per-carton transverse formula (task 2026-12-07 4.5, the
    turning belt at the same lift height), plan B the continuous job's receiver clearing time."""
    from unloading_sim.workbench.single_carton import transverse_sync as ts, transverse_plan as tp
    if plan == 'A':
        rel = (got.get('plan_a') or {}).get('release') or {}
        mech, T, _, _ = tp.mechanism(pl); pol = pl.release_strategy
        turning = ts.mechanism_part_frame(mech, T, pol['transverse']['turning_part_pattern'], h)
        return dict(ts.clearing_time(np.asarray(rel['landing_pose'], float), box['size_m'], pol, turning),
                    receiver_id=rel.get('receiver_id') or rel.get('support_id'))
    rc = (cfg.get('continuous_job') or {}).get('receiver_clearing') or {}
    return dict(clearing_time_s=float(rc.get('clearing_time_s', 3.)), rule='CONTINUOUS_JOB_RECEIVER_CLEARING_TIME (longitudinal belt)',
                basis=rc.get('basis'))


def chain_step(chain, pl, cfg, spec, start_kind, plan, got, box, sweep, plan_folder):
    """Timeline of one chained carton (2026-12-12): optional return of the previous carton (fallback start), the wait for
    the belts to clear, the lift move (robot at rest), the segments with the grip / release dwells; updates ``chain``."""
    prev = chain['prev']; t = chain['t']; t_start = t; events = []; cid = spec['id']

    def ev(kind, t0, t1, **kw):
        events.append(dict(kind=kind, carton=cid, t0=round(float(t0), 4), t1=round(float(t1), 4), **kw))
    if start_kind == 'OBSERVATION_START_FALLBACK' and prev is not None:
        ev('return_previous', t, t + prev['return_s'], previous=prev['id'], folder=prev['folder']); t += prev['return_s']
    h_new = lift_height(pl, plan, got); move = abs(h_new - chain['h']) > 1e-9
    must_clear = prev is not None and (move or prev['release_to'] == 'TRANSVERSE')
    waited = gate_wait = 0.
    if must_clear and t < prev['clear_at']:
        ev('wait_clear', t, prev['clear_at'], previous=prev['id'],
           why='LIFT_MOVES_ONLY_WITH_EMPTY_BELTS' if move else 'TRANSVERSE_BELT_CLEARS_BEFORE_THE_NEXT_APPROACH')
        waited = prev['clear_at'] - t; t = prev['clear_at']
    lift = None
    if move:
        d = abs(h_new - chain['h']) / chain['lift_speed_m_s']
        lift = dict(h_from_m=chain['h'], h_to_m=h_new, seconds=round(d, 3), sweep_valid=None if sweep is None else sweep['valid'])
        ev('lift', t, t + d, h_from_m=chain['h'], h_to_m=h_new); t += d
    segs = got['segments']; stages = [s['stage'] for s in segs]
    last_loaded = max(k for k, s in enumerate(stages) if s in LOADED_STAGES)
    t_release = None
    for k, s in enumerate(segs):
        if s['stage'] == 'return_empty':
            continue
        if s['stage'] in ('transfer', 'detach_transfer') and prev is not None and not must_clear and t < prev['clear_at']:
            ev('wait_transfer_gate', t, prev['clear_at'], previous=prev['id']); gate_wait = prev['clear_at'] - t; t = prev['clear_at']
        d = len(s['prepared']['points']) * 0.005
        ev('segment', t, t + d, stage=s['stage'], index=k, folder=plan_folder); t += d
        if s['stage'] == 'contact':
            ev('grip', t, t + DWELL_S); t += DWELL_S
        if k == last_loaded:
            ev('release', t, t + DWELL_S); t += DWELL_S; t_release = t
    ret = next(s for s in segs if s['stage'] == 'return_empty')
    clearing = clearing_for(pl, cfg, plan, got, box, h_new)
    end_q = [s for s in segs if s['stage'] != 'return_empty'][-1]['prepared']['points'][-1]['q']
    chain.update(t=t, h=h_new, q=np.asarray(end_q, float),
                 prev=dict(id=cid, release_to='TRANSVERSE' if plan == 'A' else 'LONGITUDINAL', t_release=t_release,
                           clear_at=t_release + clearing['clearing_time_s'], return_s=len(ret['prepared']['points']) * 0.005,
                           drop=released_drop(got, box, plan), folder=plan_folder,
                           return_index=next(k for k, s in enumerate(segs) if s['stage'] == 'return_empty')))
    chain['events'] += events
    return dict(start=start_kind, folder=plan_folder, t_start_s=round(t_start, 3), t_release_s=round(t_release, 3), t_end_s=round(t, 3),
                cycle_s=round(t - t_start, 3), h_m=h_new, lift=lift, waited_clear_s=round(waited, 3), transfer_gate_wait_s=round(gate_wait, 3),
                clearing=clearing)


def chain_record(chain, a, final=False):
    """chain-timeline.json: every event in order, the lift speed and dwell values with their bases."""
    events = list(chain['events'])
    total = chain['t']
    if final and chain['prev'] is not None:
        prev = chain['prev']
        events.append(dict(kind='return_last', carton=prev['id'], t0=round(total, 4), t1=round(total + prev['return_s'], 4),
                           folder=prev['folder'], index=prev['return_index']))
        total += prev['return_s']
    return dict(scope='OFFLINE_SIMULATION_NOT_EXECUTABLE', hardware_execution='NOT_RUN', basis=CHAIN_BASIS, request=REQUEST_20261212,
                lift_speed_m_s=chain['lift_speed_m_s'], lift_speed_basis='Implementer value pending calibration (task 2026-12-07: '
                '"标定时顺便测出升降速度")', dwell_s=DWELL_S, dwell_basis='Display pause of the 3D viewer; the field dwell follows the '
                'pressure gate (two fresh heartbeats spanning >= 1 s)', complete=bool(final), total_s=round(total, 3),
                lift_h_end_m=chain['h'], lift_h_start_m=chain.get('h_home'),
                q_observation=None if chain.get('q0') is None else np.asarray(chain['q0'], float).tolist(), events=events)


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
    gate_steps = None
    if a.gate_steps_deg:
        if not a.decisions_20261212: raise SystemExit('GATE_STEPS_NEED_DECISIONS_20261212')
        gate_steps = parse_gate_steps(a.gate_steps_deg)
        if a.relaxed_gate_deg is None: a.relaxed_gate_deg = gate_steps[0]
    if a.resume_chain and not a.decisions_20261212: raise SystemExit('RESUME_CHAIN_NEEDS_DECISIONS_20261212')
    if a.decisions_20261212:
        a.decisions_20261210b = True
        if not 0.005 <= a.lift_speed_m_s <= 1.: raise SystemExit('LIFT_SPEED_M_S_0.005..1')
    if a.decisions_20261210b:
        a.decisions_20261210 = True
        if a.relaxed_gate_deg is None or not 45. <= a.relaxed_gate_deg <= 180.:
            raise SystemExit('DECISIONS_20261210B_NEEDS_--relaxed-gate-deg_45..180')
    if a.decisions_20261210 and 'SIDE' not in grips: grips.append('SIDE')
    if not set(grips) <= {'FRONT', 'TOP', 'SIDE'} or not grips: raise SystemExit('GRIPS: FRONT, TOP, SIDE')
    if 'SIDE' in grips and not a.decisions_20261210: raise SystemExit('SIDE_GRIP_NEEDS_DECISIONS_20261210')
    if not set(plans) <= {'A', 'B'} or not plans: raise SystemExit('PLANS: A, B')
    resume = resume_state(Path(a.resume_chain).resolve()) if a.resume_chain else None
    out = Path(a.output).resolve(); out.mkdir(parents=True, exist_ok=False)
    if resume is not None:
        resume['linked'] = link_attempts(Path(a.resume_chain).resolve(), out)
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
    remaining = {s['id']: s for s in specs if s['id'] not in blocked and (a.start_layer is None or s['layer'] <= a.start_layer)
                 and (resume is None or s['id'] not in resume['done'])}
    todo = face.order([s for s in specs if s['id'] in remaining])
    skipped_low = []
    if a.decisions_20261210:
        # Item 1 "L1–L5够不着就算了，从够得着的地方开始搞" with item 9 (L4 / L5 still tried, top grip first, no arm gate): the
        # cartons below L4 are not attempted; they stay as obstacles.
        skipped_low = [s['id'] for s in todo if s['layer'] < MIN_LAYER_20261210]
        todo = [s for s in todo if s['layer'] >= MIN_LAYER_20261210]
    gate_policy = deepcopy(pl.posture_policy)
    if resume is not None: todo = [s for s in todo if s['id'] in resume['left']]
    if a.only: todo = [s for s in todo if s['id'] in a.only.split(',')]
    if a.layer: todo = [s for s in todo if s['layer'] == a.layer]
    if a.max_cartons: todo = todo[:a.max_cartons]
    print(json.dumps(dict(scissor_end_x_m=end_x, stack_front_x_m=front_x, grid={k: grid[k] for k in ('columns', 'layers', 'column_gap_m')},
                          cartons=len(specs), blocked=sorted(blocked), todo=len(todo)), ensure_ascii=False), flush=True)
    summary = []; started = time.monotonic(); search_contact = deepcopy(pl.site['contact_search'])
    chain = None; index_offset = 0
    if a.decisions_20261212:
        # 2026-12-12: every empty return ends at the observation start (J1 of q0), whatever the chained start.
        pl.return_j1_reference = q0.copy()
        chain = dict(h=float(pl.release_strategy['home_lift']['h_m']), t=0., q=q0.copy(), prev=None, events=[],
                     lift_speed_m_s=float(a.lift_speed_m_s), q0=q0.copy(), h_home=float(pl.release_strategy['home_lift']['h_m']))
    if resume is not None:
        # 2026-12-13 second pass: the earlier chain continues from its last unloaded carton; its rows stay in the report
        # (the cartons it left are replaced by this pass's rows), its folders are linked, new folders number after its own.
        chain.update(h=resume['h'], t=resume['t'], q=resume['q'].copy(), prev=deepcopy(resume['prev']), events=list(resume['events']))
        left = set(resume['left'])
        summary = [r for r in resume['report']['results'] if r['id'] not in left and r['result'] != 'NOT_ATTEMPTED_USER_SKIPPED_LOW_LAYER']
        index_offset = len(resume['report']['order'])
    try:
        for n, spec in enumerate(todo):
            row = dict(id=spec['id'], layer=spec['layer'], column=spec['column'], centre=spec['centre'], extent_m=face.extent_of(spec).tolist(),
                       bottom_z_m=bottom_z(spec), bottom_above_ground_mm=round((bottom_z(spec) - face.FLOOR_Z) * 1000, 1),
                       q_start=(q if chain is None else chain['q']).tolist(), attempts=[])
            above = face.on_top(spec, remaining)
            if above:
                row.update(result='NOT_ATTEMPTED_CARTON_ON_TOP', on_top=above); summary.append(row)
                print(f'[{n + 1}/{len(todo)}] {spec["id"]} skipped: {above} on top', flush=True)
                (out / 'progress.json').write_text(json.dumps(summary, ensure_ascii=False, indent=1), encoding='utf-8'); continue
            order = [g for g in preference(spec, grid['layers']) if g in grips]
            gate_layers = GATE_LAYERS_20261210B if a.decisions_20261210b else FREE_ARM_LAYERS_20261210
            if a.decisions_20261210 and spec['layer'] in gate_layers:
                order = [g for g in ('TOP', 'FRONT') if g in grips]          # item 9: top grip first
            side = 'SIDE' in grips and inner_side(spec) != 0
            row['grip_preference'] = order + (['SIDE'] if side else [])
            # item 9: L4 / L5 without the 45 deg upper-arm gate (the soft preference, the arm-facing rule and every other
            # check unchanged); every other layer keeps the configured policy.
            free_arm = a.decisions_20261210 and spec['layer'] in gate_layers and gate_policy is not None
            if free_arm and a.decisions_20261210b:
                # Second round items 5-7 ("适当放宽大臂门", "逐渐放开、依次测试"): the gate at --relaxed-gate-deg on L4-L6.
                pl.posture_policy = dict(deepcopy(gate_policy), upper_arm_max_from_vertical_deg=float(a.relaxed_gate_deg))
                row['posture_override'] = f'UPPER_ARM_GATE_RELAXED_TO_{a.relaxed_gate_deg:g}_DEG_USER_2026_12_10_SECOND_ROUND'
            else:
                pl.posture_policy = ({k: v for k, v in gate_policy.items() if k != 'upper_arm_max_from_vertical_deg'} if free_arm
                                     else deepcopy(gate_policy))
                if free_arm: row['posture_override'] = 'UPPER_ARM_GATE_REMOVED_USER_2026_12_10_ITEM_9'
            attempts_order = [(plan, grip) for plan in plans for grip in order] + ([(plan, 'SIDE') for plan in plans] if side else [])
            others = [face.obstacle(o) for o in remaining.values() if o['id'] != spec['id']]
            world = deepcopy(world0) + face.walls(bounds) + others

            def run_attempts(q_start, start_kind, pairs, gate=None):
                """This carton's attempts ``pairs`` (plan x grip) from q_start (upper-arm gate step ``gate``, None = the
                carton's policy above): (found, attempt records)."""
                found = None; records = []
                for plan, grip in pairs:
                    box = sim_box(spec, grip, n)
                    world_t = world + [dict(id=box['id'], size=box['size_m'], pose=box['pose'], category='carton')]
                    suffix = ('-obs' if start_kind == 'OBSERVATION_START_FALLBACK' else '') + ('' if gate is None else f'-g{gate:g}')
                    folder = out / f'{n + index_offset:02d}-{spec["id"]}-{plan.lower()}-{grip.lower()}{suffix}'; folder.mkdir()
                    pl.site['contact_search'] = deepcopy(search_contact)
                    pl.strategy_plans = (plan,); pl.q_release = None; pl.release_for = None
                    failures = []; t0 = time.monotonic(); error = None; got = None; sweep = None
                    print(f'[{n + 1}/{len(todo)}] {spec["id"]} plan {plan} {grip} (bottom {row["bottom_above_ground_mm"]:.0f} mm above ground)'
                          + ('' if chain is None else f' from {start_kind}') + ('' if gate is None else f' gate {gate:g} deg'), flush=True)
                    progress = lambda text, t0=t0: print(f'  [{time.monotonic() - t0:6.1f}s] {text}', flush=True)
                    # Rule L after a longitudinal release (2026-12-12 chain): the previous drop envelope is an obstacle of
                    # approach / contact / detach of a carton that also goes to the longitudinal belt (no lift move between).
                    prev = None if chain is None else chain['prev']
                    pl.drop_obstacle = (prev['drop'] if prev is not None and plan == 'B' and prev['release_to'] == 'LONGITUDINAL'
                                        and prev.get('drop') is not None else None)
                    try:
                        pl.deadline = time.monotonic() + a.budget_s; pl.deadline_reference = time.monotonic()
                        pl.start_task_services(world_t, folder); pl.start_main_worker(folder); pl.acquire_workers(folder, [box])
                        got = pl.bounded_search(q_start, world_t, box, folder, progress, lambda: False, failures, None)
                        if got is not None and chain is not None:
                            sweep = lift_sweep_check(pl, q_start, world_t, box, got, chain['h'], lift_height(pl, plan, got), folder)
                            if sweep is not None and not sweep['valid']:
                                progress(f"升降从 h {sweep['h_from_m']:.3f} 到 {sweep['h_to_m']:.3f} m 时机器人停在起点会碰：{sweep.get('pair')}")
                                got = None
                        if pl.evidence is not None: pl.evidence.flush(timeout=60.)
                    except Exception as e:   # recorded; the next attempt / carton continues
                        import traceback
                        error = f'{type(e).__name__}: {e}'[:800]; (folder / 'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
                    finally:
                        pl.drop_obstacle = None
                        try: pl.release_workers(folder)
                        except Exception as e: error = (error or '') + f' | release_workers {type(e).__name__}: {e}'[:300]
                    (folder / 'planning-failures.json').write_text(json.dumps(failures, ensure_ascii=False, indent=1, default=str), encoding='utf-8')
                    attempt = dict(plan=plan, grip=grip, seconds=round(time.monotonic() - t0, 2), success=got is not None, error=error,
                                   strategy=strategy_summary(folder, box['id']), folder=folder.name,
                                   failures=[dict(candidate=f.get('candidate'), reason=str(f.get('reason'))[:400]) for f in failures][:8])
                    if gate is not None: attempt['gate_deg'] = float(gate)
                    if chain is not None:
                        attempt.update(start=start_kind, q_start=np.asarray(q_start, float).tolist(),
                                       previous_drop_obstacle=None if prev is None or plan != 'B' or prev['release_to'] != 'LONGITUDINAL' else prev['id'])
                        if sweep is not None: attempt['lift_sweep'] = sweep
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
                        found = (plan, grip, got, box, sweep, folder.name)
                    records.append(attempt)
                    print(f'  -> plan {plan} {grip}: {"OK" if got is not None else "no plan"} ({attempt["seconds"]} s)', flush=True)
                    if found: break
                return found, records

            if chain is None:
                found, row['attempts'] = run_attempts(q, 'OBSERVATION_START', attempts_order)
                start_kind = 'OBSERVATION_START'
            else:
                # 2026-12-12: the transverse belt before the chaining ("横带达不到落箱高度要求的，才放纵带"): per plan (A, then B)
                # every grip from the chained start, then (the previous carton's return executed) from the observation start.
                starts = [('CHAINED', chain['q'])]
                if np.max(np.abs(chain['q'] - q0)) > 1e-9: starts.append(('OBSERVATION_START_FALLBACK', q0.copy()))
                row['chain_tries'] = []; found = None; found_gate = None
                # 2026-12-13 "适当放开上臂门": the gate steps on L4-L6 (transverse over every step first); one step (None) else.
                steps = gate_steps if gate_steps is not None and free_arm else [None]
                if steps[0] is not None: row['gate_steps_deg'] = list(steps)
                for plan_k in plans:
                    pairs = [x for x in attempts_order if x[0] == plan_k]
                    for gate in steps:
                        if gate is not None:
                            pl.posture_policy = dict(deepcopy(gate_policy), upper_arm_max_from_vertical_deg=float(gate))
                        for start_kind, qs in starts:
                            found, records = run_attempts(qs, start_kind, pairs, gate)
                            row['attempts'] += records
                            row['chain_tries'].append(dict(plan=plan_k, start=start_kind, found=found is not None,
                                                           **({} if gate is None else dict(gate_deg=float(gate)))))
                            if found: found_gate = gate; break
                        if found: break
                    if found: break
                if steps[0] is not None:
                    row['posture_override'] = (f'UPPER_ARM_GATE_RELAXED_TO_{found_gate:g}_DEG_USER_2026_12_13_STEPWISE' if found
                                               else f'UPPER_ARM_GATE_STEPS_{steps[0]:g}_TO_{steps[-1]:g}_DEG_USER_2026_12_13_NONE_PLANNED')
                    if found: row['gate_deg'] = float(found_gate)
            if found:
                plan, grip, got, box, sweep, plan_folder = found
                remaining.pop(spec['id'])
                row.update(result='UNLOADED', plan=plan, grip=grip, release_to='TRANSVERSE' if plan == 'A' else 'LONGITUDINAL')
                if chain is None:
                    q = np.asarray(got['segments'][-1]['prepared']['points'][-1]['q'], float)
                else:
                    row['q_start'] = np.asarray(starts[[k for k, _ in starts].index(start_kind)][1], float).tolist()
                    row['chain'] = chain_step(chain, pl, cfg, spec, start_kind, plan, got, box, sweep, plan_folder)
                    print(f"  chain: {start_kind}, lift {row['chain']['lift']}, t {row['chain']['t_start_s']:.1f} -> {row['chain']['t_end_s']:.1f} s", flush=True)
            else:
                row.update(result='NOT_UNLOADED')
            summary.append(row)
            (out / 'progress.json').write_text(json.dumps(summary, ensure_ascii=False, indent=1, default=str), encoding='utf-8')
            if chain is not None:
                (out / 'chain-timeline.json').write_text(json.dumps(chain_record(chain, a), ensure_ascii=False, indent=1, default=str), encoding='utf-8')
    finally:
        try: pl.close()
        except Exception: pass
    for cid in skipped_low:
        spec = next(s for s in specs if s['id'] == cid)
        summary.append(dict(id=cid, layer=spec['layer'], column=spec['column'], centre=spec['centre'], extent_m=face.extent_of(spec).tolist(),
                            bottom_z_m=bottom_z(spec), result='NOT_ATTEMPTED_USER_SKIPPED_LOW_LAYER',
                            basis='User 2026-12-10 item 1 "L1–L5够不着就算了，从够得着的地方开始搞" (L4 / L5 tried by item 9)'))
    counts = {}
    for r in summary:
        key = r['result'] if r['result'] != 'UNLOADED' else f"UNLOADED_{r['release_to']}_{r['grip']}"
        counts[key] = counts.get(key, 0) + 1
    decisions = dict(ground=GROUND_BASIS, top_suction=TOP_SUCTION, top_contact=TOP_CONTACT)
    if a.decisions_20261212:
        decisions.update(request_20261212=REQUEST_20261212, free_release_sync=FREE_RELEASE_SYNC, chain_basis=CHAIN_BASIS,
                         lift_speed_m_s=a.lift_speed_m_s, dwell_s=DWELL_S)
    if a.decisions_20261210:
        decisions.update(request_20261210=REQUEST_20261210, min_layer=MIN_LAYER_20261210, free_arm_layers=list(FREE_ARM_LAYERS_20261210),
                         free_release=FREE_RELEASE, side_contact=SIDE_CONTACT, two_leg=TWO_LEG, outward_clearances=OUTWARD_CLEARANCES,
                         longitudinal_region=REGION_20261210)
    if a.decisions_20261210b:
        decisions.update(request_20261210b=REQUEST_20261210B, gate_layers=list(GATE_LAYERS_20261210B), relaxed_gate_deg=a.relaxed_gate_deg,
                         orientation=ORIENTATION, top_partial=TOP_PARTIAL, edge_alignment=EDGE_ALIGNMENT, j1_window_deg=J1_WINDOW_DEG,
                         j1_basis=J1_BASIS)
    if gate_steps is not None or resume is not None:
        decisions.update(request_20261213=REQUEST_20261213)
        if gate_steps is not None: decisions.update(gate_steps_deg=gate_steps, gate_steps_basis=GATE_STEPS_BASIS)
    order = [s['id'] for s in todo]
    if resume is not None:
        decisions.update(resume_basis=RESUME_BASIS)
        order = list(resume['report']['order']) + order
    report = dict(scope='OFFLINE_SIMULATION_NOT_EXECUTABLE', hardware_execution='NOT_RUN', user_request=REQUEST, config=a.config,
                  decisions=decisions,
                  gap_m=a.gap_m, scissor_end_x_m=end_x, stack_front_x_m=front_x, floor_z_m=face.FLOOR_Z, grid=grid,
                  carton_size_lwh_m=list(face.CARTON_SIZE_LWH), budget_s=a.budget_s, ompl_budget_s=a.ompl_budget_s,
                  grips=grips, plans=plans, blocked_by_fixed_structure=blocked, order=order, results=summary,
                  counts=counts, unloaded=sum(r['result'] == 'UNLOADED' for r in summary), attempted=len(summary), total=len(specs),
                  seconds=round(time.monotonic() - started, 1), stack=specs)
    if resume is not None:
        report['resumed_from'] = dict(run=str(Path(a.resume_chain).resolve().relative_to(ROOT)), last_unloaded=resume['last'],
                                      unloaded_before=len(resume['done']), left=resume['left'], second_pass=[s['id'] for s in todo],
                                      linked_folders=resume['linked'], chain_t_s=resume['t'], lift_h_m=resume['h'],
                                      seconds_before=resume['report'].get('seconds'))
    if chain is not None:
        report['chain'] = chain_record(chain, a, final=True)
        (out / 'chain-timeline.json').write_text(json.dumps(report['chain'], ensure_ascii=False, indent=1, default=str), encoding='utf-8')
    (out / 'simulation-report.json').write_text(json.dumps(report, ensure_ascii=False, indent=1, default=str), encoding='utf-8')
    print(json.dumps({k: report[k] for k in ('unloaded', 'attempted', 'total', 'counts', 'seconds')}, ensure_ascii=False))


if __name__ == '__main__':
    main()
