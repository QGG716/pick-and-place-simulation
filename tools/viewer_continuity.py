"""Why the arm did not go straight from one carton to the next, for ``tools/view_field_failures_in_sim.py`` (user
2026-12-23 "第 1、2 轮之间为什么没有连续抓取，这条做到三维查看器里").

Reads a field job's records only. For each round after which the arm went back to observe (or the job stopped with a next
carton queued) ``gaps`` gives the reason in words with its evidence, and the detection of THIS round's frame that is the
carton the next round took, matched by position (detection numbers differ between frames):

- the next carton had no measured box in the batch frame (it lay under the carton taken, was partly hidden ...), so it was
  never in the queue and no plan could be prepared while the arm moved;
- it was queued, its plan was not found, or was ready only after the release;
- otherwise the job's own recorded reason, unchanged.

Display only: no device import or connection, no permit, no motion or valve command.
"""
import numpy as np

import viewer_job_stop as JS

DIRECT = 'BATCH_PREPLAN_DIRECT_FROM_RELEASE'
SAME_PLACE_M = .05      # sideways and in height: under half the smallest carton edge (108 mm)
WHY_UNMEASURED = {'RESTING_UNDER_RESOLVED_UPPER': '被刚抓走的这箱压着，当时只看得到正面，看不到顶面，尺寸没定下来',
                  'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD': '当时看不全，尺寸没定下来',
                  'OUTSIDE_WORKSPACE_IGNORED': '被判在工作区外'}
DECISION = {'NO_BOUNDED_READY_COST': '放箱时下一箱的规划还没算完', 'NEXT_NOT_PLANNED': '下一箱没规划出来', 'PLAN_EXPIRED': '下一箱的规划过期了',
            'FRAME_EXPIRED': '拍的那一帧过期了', 'NO_NET_GAIN': '算下来直接去不比先返回快', 'PRESSURE_UNCONFIRMED_REOBSERVE': '气压没确认，按规则返回重拍',
            'GRIP_FAILED_BACK_TO_OBSERVATION_START': '这一箱没吸住，按规则返回重拍'}


def _error(text):
    """A failed advance plan's recorded error in words; an unknown one is quoted."""
    t = str(text)
    if 'BUDGET_EXHAUSTED' in t: return '规划时间用完了'
    if 'ALL_PROFILES_REJECTED' in t: return '试过的脱垛方式都没通过检查'
    return t[:160]


def _face_centre(box):
    """The carton's side towards the robot (+X), at the middle of its measured box."""
    m = box.get('measured_box') or box
    corners = np.asarray(m['corners_m'], float)
    return np.array([corners[:, 0].max(), *(corners.min(0) + corners.max(0))[1:]/2])


def same_carton(geometry, box):
    """The detection index of ``geometry`` (one frame) that stands where ``box`` of another frame stands, or None."""
    wanted = _face_centre(box); found = []
    for b in geometry.get('boxes') or []:
        found.append((b['detection_index'], _face_centre(b)))
    for r in geometry.get('rejected') or []:
        face = (r.get('evidence') or {}).get('observed_face') or {}
        if 'center_m' in face:
            found.append((r['detection_index'], np.asarray(face['center_m'], float)))
    near = [(float(np.max(np.abs(c - wanted)[1:])), i) for i, c in found]
    near = [x for x in near if x[0] <= SAME_PLACE_M]
    return min(near)[1] if near else None


def gaps(records, entry):
    """{round number: dict(next=detection index or None, under=..., short=words, lines=[words])}."""
    rounds = entry['job'].get('rounds') or []; ev = entry['events']; out = {}
    for n, rnd in enumerate(rounds):
        after = rounds[n + 1] if n + 1 < len(rounds) else None
        if rnd.get('cycle_state') != 'COMPLETE' or not rnd.get('task_id') or (after and after.get('plan_source') == DIRECT):
            continue
        no, batch = rnd['round'], rnd.get('batch')
        cycle = next((e.get('cycle') or {} for e in ev if e.get('kind') == 'round_cycle_terminal' and e.get('round') == no), {})
        released = cycle.get('release_confirmed_monotonic_s')
        since = [e for e in ev if released is not None and e.get('host_monotonic_s', 0) >= released]
        started = next((e for e in ev if e.get('kind') == 'batch_preplan_started' and e.get('batch') == batch
                        and rnd.get('target') in (e.get('taken') or [])[-1:]), None)
        finished = next((e for e in since if e.get('kind') == 'batch_preplan_finished' and e.get('batch') == batch), None) if started else None
        ended = next((e for e in since if e.get('kind') == 'batch_ended' and e.get('batch') == batch), {})
        decision = cycle.get('next_carton') or {}
        if started is None and (after is None or after.get('target_detection_index') is None):
            continue            # nothing was queued and nothing followed: the stop lines say why
        frame = next((r.get('task_id') for r in rounds if r.get('batch') == batch and r.get('batch_position') == 1), rnd['task_id'])
        here = JS.read_json(records/frame/'geometry.json', {}) or {}
        nxt = None; lines = []; why = None; under = None
        if started is None:
            there = JS.read_json(records/str(after.get('task_id'))/'geometry.json', {}) or {}
            box = next((b for b in there.get('boxes') or [] if b['detection_index'] == after.get('target_detection_index')), None)
            nxt = same_carton(here, box) if box else None
            name = f"第 {after['round']} 轮抓的 {after.get('target_detection_index')} 号" + (f"，在这一帧里是 {nxt} 号" if nxt is not None else '')
            refused = next((r for r in here.get('rejected') or [] if r['detection_index'] == nxt), None)
            if refused is not None:
                under = (refused.get('evidence') or {}).get('resting_under')
                why = f"下一箱（{nxt} 号）" + WHY_UNMEASURED.get(refused['reason'], f"没有测出箱体（{refused['reason']}）")
                lines += [f"{name}。它{WHY_UNMEASURED.get(refused['reason'], refused['reason'])}",
                          f"没有尺寸就不能排队，本批只排了 {JS._numbers(rnd.get('batch_queue') or [rnd.get('target_detection_index')])}，"
                          '搬这一箱时没有下一箱可以提前规划']
            else:
                skipped = next((s for s in (rnd.get('target_order') or {}).get('skipped') or [] if s['detection_index'] == nxt), None)
                if skipped is not None and skipped.get('above'):
                    why = f"下一箱（{nxt} 号）上面还压着 {JS._numbers(skipped['above'])}，没排进本批"
                elif nxt is None:
                    why = '下一箱在这一帧里没有对应的检测'
                elif nxt in ((rnd.get('target_order') or {}).get('order') or []):
                    why = f"下一箱（{nxt} 号）已经测出尺寸，但在下一层，一批只排最上面一层"
                else:
                    why = f"下一箱（{nxt} 号）没排进本批"
                lines += [f"{name}。{why}"]
        else:
            nxt = next(iter(started.get('queue') or []), None)
            took = (finished or {}).get('preplan_s')
            if finished is not None and not finished.get('planned'):
                why = f"下一箱（{nxt} 号）的提前规划没成功"
                lines += [f"{why}：算了 {took:.1f} 秒，{_error(finished.get('error'))}"]
            else:
                late = None if released is None or took is None else started['host_monotonic_s'] + took - released
                why = f"下一箱（{nxt} 号）：" + DECISION.get(decision.get('reason'), str(decision.get('reason') or ended.get('label') or '记录里没有原因'))
                lines += [why + (f"。规划用了 {took:.1f} 秒，比放箱晚 {late:.1f} 秒，机械臂已先返回" if late is not None and late > 0 else '')]
            replan = next((e for e in since if e.get('kind') == 'start_offset_replan_failed' and e.get('batch') == batch), None)
            if replan is not None:
                lines += [f"返回后要从当时的关节位置补一段接近路线，没做成（{replan.get('reason')}）" + ('，作业就停在这里' if after is None else '')]
        if after is not None:
            plan = next((e for e in ev if e.get('kind') == 'round_plan_ready' and e.get('round') == after['round']), None)
            look = next((e for e in ev if e.get('kind') == 'round_observed' and e.get('round') == after['round']), None)
            if released is not None and look and plan:
                lines += [f"代价：放箱到重新拍完 {look['host_monotonic_s'] - released:.1f} 秒，再规划 {plan['host_monotonic_s'] - look['host_monotonic_s']:.1f} 秒，"
                          f"下一箱才开始动（共 {plan['host_monotonic_s'] - released:.1f} 秒）"]
        out[no] = dict(next=nxt, under=under, short=why, lines=lines, after=after['round'] if after else None)
    return out
