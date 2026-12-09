#!/usr/bin/env python3
"""ECO65 现场真机作业耗时统计（只读，可重复运行）。

读现场树 ``<树>/outputs/single_carton/`` 下的作业记录和任务记录，按作业、按轮、按箱间衔接
统计观测、规划、执行前检查、各段运动、到位停留、压力判定和软件等待的耗时。

只读：只打开 JSON / JSONL 文件读取，并对 ``trajectory-package.json`` 取文件大小和修改时间；
不写任何现场文件，不启动规划器、重放或原生进程，不连任何设备。大文件（运动记录
``motion/<id>/events.jsonl``，每个几 MB 到十几 MB）只读开头几行和末尾 2 MB。

时间都用记录里的 ``host_monotonic_s``（同一台机器的单调时钟）。口径：

- 机器人运动：每段第一个发送点到最后一个发送点（运动记录 ``send.sent_s``）。
- 到位停留：最后一个发送点到到位判定成立（``result.arrival_rule_satisfied_s``，含 0.4 s 驻留）。
- 压力判定：ESTABLISH_VACUUM、GRIP_FAILED_RELEASE、RELEASE 三个状态的持续时间（发阀 → 压力规则成立
  / 超时），全部是等压力，不含运动。
- 软件：窗口内其余全部时间（观测、规划、执行前检查、段提交、等待决策等）。
- 任务书口径（eco65_software_gap_4s_prompt.md 第 0 节）：G_batch = 上一批最后一箱 COMPLETE（或作业开始）
  到本批第 1 箱首个发送点；G_box = 批内上一箱 COMPLETE 到下一箱首个发送点；平均每箱软件时间 = 作业内
  所有间隙之和 / 箱数。

用法：
    python3 docs/evidence/20261209_timing/timing_summary.py [现场树或 single_carton 目录 ...] [--output OUT.json]
不给路径时读 /home/jd/eco65-field/*/ 下所有带 jobs/ 的现场树。
"""
import argparse
import datetime
import glob
import json
import os
import statistics
from pathlib import Path

FIELD = Path('/home/jd/eco65-field')
TELEMETRY = ('"kind": "robot_status"', '"kind": "pressure"', '"kind": "actual_contact_fk"')
PRESSURE_STATES = ('ESTABLISH_VACUUM', 'GRIP_FAILED_RELEASE', 'RELEASE')
SEGMENT_STATES = ('APPROACH', 'CONTACT', 'DETACH', 'TRANSFER_LOADED', 'RETURN_LOADED', 'DETACH_TRANSFER_LOADED',
                  'RETURN_EMPTY', 'WITHDRAW_EMPTY')
TAIL_BYTES = 2_000_000


# ----------------------------------------------------------------------------- reading helpers

def read_events(path, skip_telemetry=True):
    out = []
    try:
        f = open(path, 'r', encoding='utf-8')
    except (FileNotFoundError, NotADirectoryError):
        return out
    with f:
        for line in f:
            if skip_telemetry and any(t in line[:240] for t in TELEMETRY):
                continue
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def read_json(path):
    try:
        with open(path, 'r', encoding='utf-8') as f:
            return json.load(f)
    except (FileNotFoundError, NotADirectoryError, ValueError):
        return None


def r3(x):
    return None if x is None else round(x, 3)


def diff(a, b):
    """b - a, None if either is missing."""
    return None if a is None or b is None else b - a


def stats(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    p95 = xs[min(len(xs) - 1, int(round(0.95 * (len(xs) - 1))))]
    return dict(n=len(xs), min=r3(xs[0]), median=r3(statistics.median(xs)), p95=r3(p95), max=r3(xs[-1]),
                mean=r3(sum(xs) / len(xs)))


def local_time(utc_ns):
    if not utc_ns:
        return None
    return datetime.datetime.fromtimestamp(utc_ns / 1e9).strftime('%Y-%m-%d %H:%M:%S')


# ----------------------------------------------------------------------------- motion records

def motion_summary(mdir):
    """accepted / first send / last send / arrival of one motion task (head and tail of its journal only)."""
    out = dict(motion_dir=str(mdir))
    ev = mdir / 'events.jsonl'
    res = read_json(mdir / 'result.json') or {}
    out['state'] = res.get('state')
    out['arrival_rule_satisfied_s'] = res.get('arrival_rule_satisfied_s')
    out['arrival_stable_since_s'] = res.get('arrival_stable_since_s')
    out['result_s'] = res.get('monotonic_s')
    accepted = first = last = None
    if ev.is_file():
        with open(ev, 'rb') as f:
            for n, raw in enumerate(f):
                if raw.startswith(b'{"kind": "accepted"'):
                    try:
                        accepted = json.loads(raw)['monotonic_s']
                    except ValueError:
                        pass
                elif raw.startswith(b'{"kind": "send"'):
                    try:
                        first = json.loads(raw)
                        break
                    except ValueError:
                        pass
                if n > 2000:
                    break
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - TAIL_BYTES))
            lines = f.read().split(b'\n')
        for raw in reversed(lines):
            if raw.startswith(b'{"kind": "send"'):
                try:
                    last = json.loads(raw)
                    break
                except ValueError:
                    continue
    out['accepted_s'] = accepted
    out['first_send_s'] = None if first is None else first.get('sent_s')
    out['last_send_s'] = None if last is None else last.get('sent_s')
    out['sent_points'] = None if last is None else last.get('index', -1) + 1
    pkg = mdir / 'trajectory-package.json'
    if pkg.is_file():
        st = os.stat(pkg)
        out['package_bytes'] = st.st_size
        out['package_mtime_utc_s'] = st.st_mtime_ns / 1e9
    return out


# ----------------------------------------------------------------------------- one task

def analyse_task(root, task_id):
    d = root / task_id
    ev = read_events(d / 'events.jsonl')
    t = dict(task_id=task_id, stages=[], motions=[], valves=[], pressure_rules=[])
    for e in ev:
        k = e.get('kind')
        ts = e.get('host_monotonic_s')
        if k == 'stage':
            t['stages'].append(dict(t=ts, prev=e.get('previous'), state=e.get('state'), elapsed=e.get('elapsed_s'),
                                    result=e.get('result'), ended_at=e.get('ended_at'), reason=e.get('reason'),
                                    next_carton=e.get('next_carton')))
        elif k == 'motion_task':
            t['motions'].append(dict(t=ts, segment=e.get('segment'), id=e.get('motion_task_id'),
                                     utc_offset_s=e['host_utc_ns'] / 1e9 - ts))
        elif k == 'standing_observation':
            t['standing'] = dict(t=ts, forced=e.get('forced'), receipt_age_at_bind_s=e.get('receipt_age_at_bind_s'),
                                 build_s=e.get('build_s'), standing_id=e.get('standing_id'))
        elif k == 'perception':
            t['perception'] = dict(t=ts, duration_s=e.get('duration_s'), boxes=e.get('boxes'))
        elif k == 'planning':
            t['planning'] = dict(t=ts, duration_s=e.get('duration_s'), scope=e.get('scope'), full_path=e.get('full_path'))
        elif k == 'batch_preplan':
            b = e.get('batch') or {}
            t['preplan'] = dict(t=ts, head_task_id=e.get('batch_head_task_id') or b.get('head_task_id'),
                                batch=b.get('batch'), taken=b.get('taken'), selected=e.get('selected'),
                                deadline_remaining_s=e.get('deadline_remaining_s'))
        elif k == 'batch_preplan_process':
            st = e.get('status') or {}
            pr = e.get('process') or {}
            t['preplan_process'] = dict(t=ts, status=st.get('status'), process=st.get('process') or pr.get('mode'),
                                        nice=pr.get('nice'), nice_reported_by_process=(pr.get('info') or {}).get('nice'),
                                        pid=st.get('plan_process_pid'), dispatched_s=st.get('dispatched_s'),
                                        received_s=st.get('received_s'), reply_bytes=st.get('reply_bytes'))
        elif k == 'batch_preplan_discarded':
            t['preplan_discarded'] = dict(t=ts, reason=e.get('reason'))
        elif k == 'batch_promoted':
            pp_ = e.get('plan_process') or {}
            t['promoted'] = dict(t=ts, plan_age_s=e.get('plan_age_s'), process_planning_s=pp_.get('planning_s'),
                                 unpickle_s=pp_.get('unpickle_s'), promoted_s=pp_.get('promoted_s'), gc_collect_s=pp_.get('gc_collect_s'))
        elif k == 'rejected':
            t['rejected'] = dict(t=ts, reason=(e.get('reason') or '')[:200])
        elif k == 'valve_command':
            t['valves'].append(dict(t=ts, command=e.get('command'), sent_s=e.get('sent_s')))
        elif k == 'pressure_rule_satisfied':
            t['pressure_rules'].append(dict(t=ts, phase=e.get('phase'), valve_completed_s=e.get('valve_completed_s'),
                                            first_qualifying_s=e.get('first_qualifying_s'),
                                            pressure_received_s=e.get('pressure_received_s')))
        elif k == 'grip_failure_recorded':
            t['grip_failure'] = dict(t=ts, reason=e.get('reason'))
        elif k == 'release_confirmed_at_release_pose':
            t['release_confirmed_s'] = ts
        elif k == 'grip_failed_release_confirmed':
            t['grip_failed_release_confirmed_s'] = ts
        elif k == 'start_joint_check':
            t['start_joint_check'] = dict(t=ts, max_difference_deg=e.get('max_difference_deg'), limit_deg=e.get('limit_deg'))
        elif k == 'binding_hash':
            t['binding_hash_s'] = (e.get('evidence') or {}).get('seconds')
        elif k == 'ui_gc_collect_freeze':
            t['gc_collect_s'] = e.get('collect_s')
        elif k == 'receiver_gate_open':
            t['receiver_gate_open'] = dict(t=ts, waited_s=e.get('waited_s'), remaining_s=e.get('remaining_s'))
        elif k == 'next_carton_start_decision':
            t['next_carton_decision'] = dict(t=ts, action=e.get('action'), reason=e.get('reason'), waited_s=e.get('waited_s'))
        elif k == 'pre_execute_recheck':
            t['pre_execute_recheck'] = (e.get('evidence') or {}).get('status')
        elif k == 'memory_guard' and e.get('stage') == 'CYCLE_START':
            ev_ = e.get('evidence') or {}
            t['memory_guard_cycle_start'] = dict(result=ev_.get('result'), available_gib=ev_.get('available_gib'))
    # observation stamp (frame receipt) and detection round trip
    obs = read_json(d / 'observation.json')
    if obs:
        stamp = obs.get('stamp') or {}
        if stamp.get('received_monotonic_ns'):
            t['frame_received_s'] = stamp['received_monotonic_ns'] / 1e9
        ss = obs.get('stationary_samples') or []
        if ss:
            t['freeze_first_sample_s'] = ss[0].get('received_s')
        cc = obs.get('capture_checks') or {}
        t['freeze_window_s'] = cc.get('window_s')
    det = read_json(d / 'detections.json')
    if det and det.get('detections'):
        inf = det['detections'][0].get('inference') or {}
        t['detection_round_trip_s'] = inf.get('round_trip_s')
        t['detection_server_inference_s'] = inf.get('server_inference_s')
    # plan segments
    plan = read_json(d / 'complete-plan.json')
    t['plan_segments'] = []
    if plan and isinstance(plan.get('plan'), dict):
        for s in plan['plan'].get('segments') or []:
            pr = ((s.get('package') or {}).get('prepared')) or {}
            t['plan_segments'].append(dict(stage=s.get('stage'), send_duration_s=pr.get('send_duration_s'),
                                           time_scale=pr.get('time_scale'), source_duration_s=pr.get('source_duration_s')))
        t['plan_duration_s'] = plan['plan'].get('duration_s') if not isinstance(plan['plan'].get('duration_s'), dict) else None
    # targets the planner built a target world for in this task (batch head: every target it tried)
    t['targets_searched'] = len(glob.glob(str(d / '*-carton-*-target-world.json')))
    derive_task(d, t)
    return t


def derive_task(d, t):
    st = sorted(t['stages'], key=lambda s: s['t'])
    enter = {}
    elapsed = {}
    for s in st:
        enter.setdefault(s['state'], s['t'])
        if s['prev']:
            elapsed[s['prev']] = elapsed.get(s['prev'], 0.0) + (s['elapsed'] or 0.0)
    t['state_enter_s'] = enter
    t['state_elapsed_s'] = {k: r3(v) for k, v in elapsed.items()}
    # PLAN_READY entry: promoted preplans log IDLE->PLAN_READY; batch heads only PLAN_READY->APPROACH with elapsed
    plan_ready = enter.get('PLAN_READY')
    if plan_ready is None:
        for s in st:
            if s['prev'] == 'PLAN_READY':
                plan_ready = s['t'] - (s['elapsed'] or 0.0)
                break
    t['plan_ready_s'] = plan_ready
    t['approach_s'] = enter.get('APPROACH')
    t['complete_s'] = enter.get('COMPLETE')
    t['terminal_state'] = st[-1]['state'] if st else None
    comp = next((s for s in st if s['state'] == 'COMPLETE'), None)
    t['complete_result'] = comp and comp.get('result')
    t['complete_ended_at'] = comp and comp.get('ended_at')
    t['next_carton'] = comp and comp.get('next_carton')
    t['grip_failed'] = bool(t.get('grip_failure')) or 'GRIP_FAILED_RELEASE' in enter
    if t.get('release_confirmed_s') is None:
        rel = [p for p in t['pressure_rules'] if p['phase'] == 'release']
        if rel:
            t['release_confirmed_s'] = rel[-1]['t']
    # segments
    segs = []
    plan_segs = t.get('plan_segments') or []
    for m in sorted(t['motions'], key=lambda m: m['t']):
        prior = [s for s in st if s['t'] <= m['t'] + 1e-9]
        stage_ev = prior[-1] if prior else None
        later = [s for s in st if s['t'] > m['t']]
        idx = m['segment']
        plan_seg = plan_segs[idx] if isinstance(idx, int) and idx < len(plan_segs) else {}
        ms = motion_summary(d / 'motion' / m['id']) if m.get('id') else {}
        seg = dict(segment=idx, plan_stage=plan_seg.get('stage'), cycle_state=stage_ev and stage_ev['state'],
                   planned_send_s=plan_seg.get('send_duration_s'), time_scale=plan_seg.get('time_scale'),
                   source_duration_s=plan_seg.get('source_duration_s'),
                   stage_start_s=stage_ev and stage_ev['t'], commit_s=m['t'], accepted_s=ms.get('accepted_s'),
                   first_send_s=ms.get('first_send_s'), last_send_s=ms.get('last_send_s'),
                   arrival_s=ms.get('arrival_rule_satisfied_s'), motion_state=ms.get('state'),
                   sent_points=ms.get('sent_points'), package_bytes=ms.get('package_bytes'))
        if ms.get('package_mtime_utc_s') is not None:
            seg['package_written_s'] = ms['package_mtime_utc_s'] - m['utc_offset_s']
        exit_ev = later[0] if later else None
        seg['stage_exit_s'] = exit_ev and exit_ev['t']
        seg['stage_exit_to'] = exit_ev and exit_ev['state']
        seg['stage_elapsed_s'] = exit_ev and exit_ev['elapsed']
        seg['stage_to_commit_s'] = r3(diff(seg['stage_start_s'], seg['commit_s']))
        seg['stage_to_package_written_s'] = r3(diff(seg['stage_start_s'], seg.get('package_written_s')))
        seg['commit_to_first_send_s'] = r3(diff(seg['commit_s'], seg['first_send_s']))
        seg['stage_to_first_send_s'] = r3(diff(seg['stage_start_s'], seg['first_send_s']))
        seg['send_span_s'] = r3(diff(seg['first_send_s'], seg['last_send_s']))
        seg['send_minus_planned_s'] = r3(diff(seg['planned_send_s'], seg['send_span_s'])) if seg['send_span_s'] is not None else None
        seg['arrival_dwell_s'] = r3(diff(seg['last_send_s'], seg['arrival_s']))
        seg['arrival_to_stage_exit_s'] = r3(diff(seg['arrival_s'], seg['stage_exit_s']))
        seg['stage_minus_planned_s'] = r3(diff(seg['planned_send_s'], seg['stage_elapsed_s'])) if seg['stage_elapsed_s'] is not None and seg['planned_send_s'] is not None else None
        segs.append(seg)
    t['segments'] = segs
    t['first_send_s'] = segs[0]['first_send_s'] if segs else None
    t['first_commit_s'] = segs[0]['commit_s'] if segs else None
    # sent time added by the send-time slowdown (prepared.time_scale > 1): send - source duration
    t['slowdown_added_s'] = r3(sum((s['send_span_s'] or 0) - (s['source_duration_s'] or 0) for s in segs
                                   if s['time_scale'] and s['time_scale'] > 1 and s['source_duration_s'] and s['motion_state'] == 'SUCCEEDED'))
    # pressure rule timing: valve -> first qualifying sample -> rule satisfied (two fresh samples spanning >= 1 s)
    pd = {}
    for p in t['pressure_rules']:
        pd[p['phase']] = dict(valve_to_first_qualifying_s=r3(diff(p['valve_completed_s'], p['first_qualifying_s'])),
                              first_qualifying_to_satisfied_s=r3(diff(p['first_qualifying_s'], p['pressure_received_s'])),
                              valve_to_satisfied_s=r3(diff(p['valve_completed_s'], p['t'])))
    t['pressure_detail'] = pd
    # intervals for budgets
    motion_iv, dwell_iv, pressure_iv = [], [], []
    for s in segs:
        if s['first_send_s'] is not None and s['last_send_s'] is not None:
            motion_iv.append((s['first_send_s'], s['last_send_s']))
        if s['last_send_s'] is not None and s['arrival_s'] is not None and s['arrival_s'] > s['last_send_s']:
            dwell_iv.append((s['last_send_s'], s['arrival_s']))
    for i, s in enumerate(st):
        if s['state'] in PRESSURE_STATES:
            end = st[i + 1]['t'] if i + 1 < len(st) else None
            if end is not None:
                pressure_iv.append((s['t'], end))
    t['intervals'] = dict(motion=motion_iv, dwell=dwell_iv, pressure=pressure_iv)
    # cycle budget (APPROACH -> COMPLETE / -> release confirmation)
    t['cycle_budget'] = None
    if t['approach_s'] is not None:
        end = t['complete_s'] or (segs[-1]['arrival_s'] if segs else None)
        if end is not None:
            t['cycle_budget'] = budget(t['approach_s'], end, t['intervals'])
            t['cycle_budget']['software_detail'] = dict(
                segment_start_to_first_send_s=r3(sum(s['stage_to_first_send_s'] or 0 for s in segs)),
                arrival_to_next_state_s=r3(sum(s['arrival_to_stage_exit_s'] or 0 for s in segs)),
                wait_next_carton_at_release_s=t['state_elapsed_s'].get('WAIT_NEXT_CARTON_AT_RELEASE'),
                attachment_confirmed_s=t['state_elapsed_s'].get('ATTACHMENT_CONFIRMED'),
                wait_receiver_clear_s=t['state_elapsed_s'].get('WAIT_RECEIVER_CLEAR'))


def overlap(a, b, ivs):
    tot = 0.0
    for x, y in ivs:
        lo, hi = max(a, x), min(b, y)
        if hi > lo:
            tot += hi - lo
    return tot


def budget(a, b, iv):
    if a is None or b is None:
        return None
    m = overlap(a, b, iv['motion'])
    w = overlap(a, b, iv['dwell'])
    p = overlap(a, b, iv['pressure'])
    return dict(window_s=r3(b - a), robot_motion_s=r3(m), arrival_dwell_s=r3(w), pressure_s=r3(p),
                software_s=r3((b - a) - m - w - p))


# ----------------------------------------------------------------------------- one job

def index_preplans(root):
    idx = {}
    for td in root.iterdir():
        ev = td / 'events.jsonl'
        if not ev.is_file():
            continue
        try:
            with open(ev, 'r', encoding='utf-8') as f:
                first = f.readline()
        except OSError:
            continue
        if '"kind": "batch_preplan"' not in first[:300]:
            continue
        try:
            e = json.loads(first)
        except ValueError:
            continue
        head = e.get('batch_head_task_id') or (e.get('batch') or {}).get('head_task_id')
        idx.setdefault(head, []).append(td.name)
    return idx


def classify_job(rounds):
    executed = [r for r in rounds if r.get('task') and r['task'].get('first_send_s') is not None]
    if not executed:
        return 'NOT_MOVED'
    real = [r for r in executed if r['task'].get('complete_s') and not r['task'].get('grip_failed')]
    failed = [r for r in executed if r['task'].get('terminal_state') in ('FAILED', 'STOP_UNCONFIRMED', 'STOPPING')]
    if real and not failed:
        return 'REAL_CARTONS'
    if real:
        return 'REAL_CARTONS_WITH_FAILURE'
    if failed:
        return 'FAILED_DURING_MOTION'
    return 'EMPTY_RUN_GRIP_FAILED'


def analyse_job(tree, root, jobdir, preplan_index, task_cache):
    events = read_events(jobdir / 'events.jsonl', skip_telemetry=False)
    job = read_json(jobdir / 'job.json') or {}
    started = next((e for e in events if e.get('kind') == 'job_started'), None)
    ended = next((e for e in events if e.get('kind') == 'job_ended'), None)
    t0 = started and started['host_monotonic_s']
    settings = (started or {}).get('settings') or job.get('settings') or {}
    batch_settings = settings.get('batch') or {}
    out = dict(tree=tree, job_id=jobdir.name, job_short=jobdir.name[:8], started_local=local_time(started and started.get('host_utc_ns')),
               config=os.path.basename(job.get('config_path') or ''), max_cartons=settings.get('max_cartons') or job.get('max_cartons'),
               batch_mode=batch_settings.get('mode'), next_carton_start=(batch_settings.get('next_carton_start') or {}).get('mode'),
               receiver_wait_position=(settings.get('receiver_clearing') or {}).get('wait_position'),
               end_reason=ended and ended.get('reason'), end_detail=(ended and (ended.get('detail') or ''))[:160],
               job_physical_result=job.get('physical_result'),
               job_started_s=t0, job_ended_s=ended and ended['host_monotonic_s'])
    out['job_duration_s'] = r3(diff(t0, out['job_ended_s']))
    # rounds from the job journal
    rounds = {}
    rechecks, others = [], []
    for e in events:
        k = e.get('kind')
        r = e.get('round')
        if k == 'box_recheck':
            rechecks.append(dict(t=e['host_monotonic_s'], result=e.get('result'), failed=e.get('failed'),
                                 elapsed_s=r3(e.get('elapsed_s')), capture_after_terminal_s=r3(e.get('capture_after_terminal_s')),
                                 next_target=e.get('next_target'), preplan_task_id=e.get('preplan_task_id')))
            continue
        if k in ('batch_preplan_started', 'batch_preplan_finished', 'next_carton_direct', 'direct_next_not_taken',
                 'batch_ended', 'batch_after_grip_failure', 'batch_next_not_planned', 'grip_failed_target_skipped_for_job'):
            o = dict(t=e['host_monotonic_s'], kind=k)
            for kk in ('batch', 'queue', 'planned', 'preplan_s', 'error', 'reason', 'label', 'cartons', 'q_start_rule',
                       'result', 'preplan_task_id', 'continues'):
                if kk in e:
                    o[kk] = e[kk] if not isinstance(e[kk], str) else e[kk][:160]
            if k == 'direct_next_not_taken':
                o['decision'] = {kk: v for kk, v in (e.get('decision') or {}).items() if kk in ('action', 'reason')}
            others.append(o)
            continue
        if r is None:
            continue
        x = rounds.setdefault(r, dict(round=r))
        if k == 'round_observed':
            x['observed_s'] = e['host_monotonic_s']
            x['batch'] = e.get('batch')
            x['batch_position'] = e.get('batch_position')
            x['batch_queue'] = e.get('batch_queue')
            x['detections'] = e.get('detections')
            x['recheck'] = e.get('recheck')
        elif k == 'round_plan_ready':
            x['plan_ready_job_s'] = e['host_monotonic_s']
            x['task_id'] = e.get('task_id')
            x['plan_source'] = e.get('plan_source')
            x['plan_remaining_s'] = r3(e.get('plan_remaining_s'))
        elif k == 'round_planning_failed':
            x['planning_failed_s'] = e['host_monotonic_s']
            x['task_id'] = x.get('task_id') or e.get('task_id')
            x['planning_failed_reason'] = (e.get('reason') or '')[:200]
        elif k == 'round_execution_refused':
            x['execution_refused_s'] = e['host_monotonic_s']
            x['task_id'] = x.get('task_id') or e.get('task_id')
        elif k == 'round_cycle_terminal':
            x['terminal_s'] = e['host_monotonic_s']
            x['task_id'] = x.get('task_id') or e.get('task_id')
            cyc = e.get('cycle') or {}
            x['cycle_state'] = cyc.get('state')
            x['cycle_reason'] = (cyc.get('reason') or '')[:160]
    jr = {r.get('round'): r for r in job.get('rounds') or []}
    order = [rounds[k] for k in sorted(rounds)]
    for x in order:
        j = jr.get(x['round']) or {}
        x['plan_source'] = x.get('plan_source') or j.get('plan_source')
        x['target'] = j.get('target')
        x['job_cycle_state'] = j.get('cycle_state')
        x['grip_failed_job'] = j.get('grip_failed')
        tid = x.get('task_id')
        if tid and (root / tid).is_dir():
            if tid not in task_cache:
                task_cache[tid] = analyse_task(root, tid)
            x['task'] = task_cache[tid]
    out['class'] = classify_job(order)
    # preplans of this job (by batch head task)
    heads = {x.get('task_id') for x in order if x.get('task_id')}
    pre = []
    for h in heads:
        for pid in preplan_index.get(h, []):
            if pid not in task_cache:
                task_cache[pid] = analyse_task(root, pid)
            p = task_cache[pid]
            pp = p.get('preplan') or {}
            proc = p.get('preplan_process') or {}
            dispatched = proc.get('dispatched_s') or pp.get('t')
            received = proc.get('received_s') or (p.get('rejected') or {}).get('t')
            used_by = next((x['round'] for x in order if x.get('task_id') == pid), None)
            # the cycle that was running when it was dispatched
            running = None
            for x in order:
                tk = x.get('task') or {}
                a, c = tk.get('approach_s'), tk.get('complete_s') or tk.get('release_confirmed_s')
                if a is not None and dispatched is not None and a - 2.0 <= dispatched <= (c or a + 1e9):
                    running = x
            rt = (running or {}).get('task') or {}
            needed = rt.get('release_confirmed_s')
            pre.append(dict(task_id=pid, head_task_id=h, process=proc.get('process'), nice=proc.get('nice'),
                            nice_reported_by_process=proc.get('nice_reported_by_process'),
                            dispatched_s=dispatched, received_s=received, preplan_s=r3(diff(dispatched, received)),
                            planning_duration_s=r3((p.get('planning') or {}).get('duration_s')),
                            process_planning_s=r3((p.get('promoted') or {}).get('process_planning_s')),
                            promotion_to_plan_ready_s=r3(diff((p.get('promoted') or {}).get('promoted_s'), p.get('plan_ready_s'))),
                            outcome=('PROMOTED_ROUND_%s' % used_by) if used_by else (
                                'DISCARDED_' + p['preplan_discarded']['reason'] if p.get('preplan_discarded') else (
                                    'PLANNING_FAILED' if p.get('rejected') else 'UNUSED')),
                            planned=bool(proc.get('status') == 'PREPLANNED'),
                            during_round=(running or {}).get('round'),
                            finished_before_that_round_release=None if needed is None or received is None else received <= needed,
                            slack_to_that_round_release_s=r3(diff(received, needed)),
                            started_after_head_plan_ready_s=r3(diff((running or {}).get('task', {}).get('plan_ready_s') if running else None, dispatched))))
    out['preplans'] = sorted(pre, key=lambda p: p['dispatched_s'] or 0)
    out['rechecks'] = rechecks
    out['batch_events'] = others
    # per-round rows
    rows = []
    prev_exec = None
    for x in order:
        tk = x.get('task') or {}
        row = dict(round=x['round'], task_id=x.get('task_id'), plan_source=x.get('plan_source'), batch=x.get('batch'),
                   batch_position=x.get('batch_position'), batch_queue=x.get('batch_queue'), target=x.get('target'),
                   cycle_state=x.get('cycle_state') or tk.get('terminal_state'), cycle_reason=x.get('cycle_reason'),
                   grip_failed=tk.get('grip_failed') if tk else x.get('grip_failed_job'),
                   planning_failed_reason=x.get('planning_failed_reason'),
                   executed=tk.get('first_send_s') is not None)
        # observation
        if prev_exec is None:
            ref, ref_kind = t0, 'JOB_START'
        else:
            pt = prev_exec['task']
            ref, ref_kind = pt.get('complete_s') or x.get('terminal_s'), 'PREVIOUS_COMPLETE'
        if prev_exec is not None and x.get('task') is None and x.get('observed_s') is not None:
            # a round that never got a task (or failed planning): the reference is the previous job terminal
            pass
        own_frame = tk.get('frame_received_s') if x.get('plan_source') in (None, 'BATCH_HEAD') else None
        row['observation'] = dict(
            reference=ref_kind, reference_to_frame_s=r3(diff(ref, own_frame)), frame_to_observed_s=r3(diff(own_frame, x.get('observed_s'))),
            reference_to_observed_s=r3(diff(ref, x.get('observed_s'))),
            perception_build_s=r3((tk.get('standing') or {}).get('build_s') or (tk.get('perception') or {}).get('duration_s')) if own_frame else None,
            standing_forced=(tk.get('standing') or {}).get('forced') if own_frame else None,
            detection_round_trip_s=r3(tk.get('detection_round_trip_s')) if own_frame else None,
            detection_server_inference_s=r3(tk.get('detection_server_inference_s')) if own_frame else None,
            freeze_first_sample_minus_reference_s=r3(diff(ref, tk.get('freeze_first_sample_s'))) if own_frame else None,
            freeze_window_s=r3(tk.get('freeze_window_s')) if own_frame else None,
            recheck=x.get('recheck'))
        plan_ready = x.get('plan_ready_job_s') or tk.get('plan_ready_s')
        row['planning'] = dict(
            observed_to_plan_ready_s=r3(diff(x.get('observed_s'), plan_ready)),
            observed_to_planning_failed_s=r3(diff(x.get('observed_s'), x.get('planning_failed_s'))),
            targets_searched=tk.get('targets_searched') if own_frame else None,
            planning_duration_s=r3((tk.get('planning') or {}).get('duration_s')),
            planning_scope=(tk.get('planning') or {}).get('scope'),
            preplan_promoted_plan_age_s=r3((tk.get('promoted') or {}).get('plan_age_s')),
            plan_remaining_s=x.get('plan_remaining_s'))
        if tk.get('preplan_process'):
            pp = tk['preplan_process']
            row['planning']['preplan_s'] = r3(diff(pp.get('dispatched_s'), pp.get('received_s')))
            row['planning']['preplan_process'] = pp.get('process')
            row['planning']['preplan_nice'] = pp.get('nice')
        segs = tk.get('segments') or []
        row['pre_execute'] = dict(
            plan_ready_to_approach_s=r3(diff(plan_ready, tk.get('approach_s'))),
            approach_to_commit_s=r3(diff(tk.get('approach_s'), tk.get('first_commit_s'))),
            commit_to_first_send_s=r3(diff(tk.get('first_commit_s'), tk.get('first_send_s'))),
            plan_ready_to_first_send_s=r3(diff(plan_ready, tk.get('first_send_s'))),
            binding_hash_s=r3(tk.get('binding_hash_s')), gc_collect_s=r3(tk.get('gc_collect_s')),
            start_joint_offset_deg=r3((tk.get('start_joint_check') or {}).get('max_difference_deg')),
            pre_execute_recheck=tk.get('pre_execute_recheck'),
            memory_guard=tk.get('memory_guard_cycle_start'))
        row['segments'] = [dict(segment=s['segment'], stage=s['plan_stage'] or s['cycle_state'], cycle_state=s['cycle_state'],
                                planned_send_s=r3(s['planned_send_s']), time_scale=s['time_scale'], source_duration_s=r3(s['source_duration_s']),
                                actual_send_s=s['send_span_s'], send_minus_planned_s=s['send_minus_planned_s'],
                                stage_elapsed_s=r3(s['stage_elapsed_s']), stage_minus_planned_s=s['stage_minus_planned_s'],
                                stage_to_commit_s=s['stage_to_commit_s'], stage_to_package_written_s=s['stage_to_package_written_s'],
                                commit_to_first_send_s=s['commit_to_first_send_s'], stage_to_first_send_s=s['stage_to_first_send_s'],
                                arrival_dwell_s=s['arrival_dwell_s'], arrival_to_next_state_s=s['arrival_to_stage_exit_s'],
                                package_mb=None if s['package_bytes'] is None else round(s['package_bytes'] / 1e6, 2),
                                motion_state=s['motion_state']) for s in segs]
        se = tk.get('state_elapsed_s') or {}
        row['states_s'] = se
        row['pressure'] = dict(establish_vacuum_s=se.get('ESTABLISH_VACUUM'), grip_failed_release_s=se.get('GRIP_FAILED_RELEASE'),
                               release_s=se.get('RELEASE'), detail=tk.get('pressure_detail'))
        row['slowdown_added_s'] = tk.get('slowdown_added_s')
        rg = tk.get('receiver_gate_open') or {}
        nd = tk.get('next_carton_decision') or {}
        row['waits'] = dict(wait_next_carton_at_release_s=se.get('WAIT_NEXT_CARTON_AT_RELEASE'),
                            next_carton_decision=nd.get('action'), next_carton_reason=nd.get('reason'),
                            wait_receiver_clear_state_s=se.get('WAIT_RECEIVER_CLEAR'),
                            receiver_gate_waited_s=rg.get('waited_s'), receiver_gate_remaining_s=r3(rg.get('remaining_s')),
                            complete_ended_at=tk.get('complete_ended_at'))
        row['cycle_budget'] = tk.get('cycle_budget')
        row['times_s'] = dict(observed=x.get('observed_s'), plan_ready=plan_ready, approach=tk.get('approach_s'),
                              first_commit=tk.get('first_commit_s'), first_send=tk.get('first_send_s'),
                              release_confirmed=tk.get('release_confirmed_s'), complete=tk.get('complete_s'),
                              terminal=x.get('terminal_s'), planning_failed=x.get('planning_failed_s'))
        rows.append(row)
        if row['executed']:
            prev_exec = x
    out['rounds'] = rows
    out['boundaries'] = boundaries(out, order, t0)
    out['totals'] = job_totals(out, order, t0)
    return out


def boundaries(job, order, t0):
    """Inter-carton connections: previous executed round -> next round (executed, or failed to plan)."""
    res = []
    prev = None
    for x in order:
        tk = x.get('task') or {}
        executed = tk.get('first_send_s') is not None
        src = x.get('plan_source')
        if prev is None:
            kind = 'JOB_START'
        elif src == 'BATCH_PREPLAN_DIRECT_FROM_RELEASE':
            kind = 'DIRECT_FROM_RELEASE'
        elif src in ('BATCH_PREPLAN', 'BATCH_PREPLAN_AFTER_GRIP_FAILURE'):
            kind = 'RETURN_TO_OBSERVATION_RECHECK'
        else:
            kind = 'RETURN_TO_OBSERVATION_NEW_OBSERVATION'
        if not executed:
            kind += '_NOT_EXECUTED'
        pt = (prev or {}).get('task') or {}
        b = dict(kind=kind, from_round=prev and prev['round'], to_round=x['round'], to_plan_source=src,
                 from_grip_failed=pt.get('grip_failed') if prev else None, to_grip_failed=tk.get('grip_failed') if executed else None)
        rel = pt.get('release_confirmed_s') if prev else None
        comp = pt.get('complete_s') if prev else t0
        if prev is None:
            rel = t0
        b['release_or_job_start_s'] = rel
        b['complete_or_job_start_s'] = comp
        # return segment of the previous round (if it went back to the observation start)
        ret = next((s for s in (pt.get('segments') or []) if (s.get('plan_stage') == 'return_empty' or s.get('cycle_state') == 'RETURN_EMPTY')), None) if prev else None
        b['previous_returned_to_observation'] = bool(ret)
        if ret:
            b['return'] = dict(start_to_first_send_s=ret['stage_to_first_send_s'], send_s=ret['send_span_s'], planned_send_s=r3(ret['planned_send_s']),
                               arrival_dwell_s=ret['arrival_dwell_s'], arrival_to_complete_s=ret['arrival_to_stage_exit_s'])
        b['release_to_decision_s'] = (pt.get('state_elapsed_s') or {}).get('WAIT_NEXT_CARTON_AT_RELEASE') if prev else None
        b['next_carton_decision'] = (pt.get('next_carton_decision') or {}).get('action') if prev else None
        b['next_carton_reason'] = (pt.get('next_carton_decision') or {}).get('reason') if prev else None
        own_frame = tk.get('frame_received_s') if src in (None, 'BATCH_HEAD') else None
        plan_ready = x.get('plan_ready_job_s') or tk.get('plan_ready_s')
        b['parts_s'] = dict(
            complete_to_frame=r3(diff(comp, own_frame)),
            frame_to_observed=r3(diff(own_frame, x.get('observed_s'))),
            complete_to_observed=r3(diff(comp, x.get('observed_s'))),
            observed_to_plan_ready=r3(diff(x.get('observed_s'), plan_ready)),
            observed_to_planning_failed=r3(diff(x.get('observed_s'), x.get('planning_failed_s'))),
            plan_ready_to_approach=r3(diff(plan_ready, tk.get('approach_s'))),
            approach_to_commit=r3(diff(tk.get('approach_s'), tk.get('first_commit_s'))),
            commit_to_first_send=r3(diff(tk.get('first_commit_s'), tk.get('first_send_s'))))
        # rechecks / grip-failure preplans in between
        lo = (prev or {}).get('terminal_s') or comp
        hi = x.get('observed_s') or tk.get('approach_s')
        b['rechecks_between'] = [r for r in job['rechecks'] if lo is not None and hi is not None and lo <= r['t'] <= hi]
        b['preplans_between'] = [dict(task_id=p['task_id'][:8], preplan_s=p['preplan_s'], outcome=p['outcome'],
                                      complete_to_dispatched_s=r3(diff(comp, p['dispatched_s'])),
                                      complete_to_received_s=r3(diff(comp, p['received_s'])))
                                 for p in job['preplans'] if lo is not None and hi is not None and p['dispatched_s'] is not None and lo - 0.5 <= p['dispatched_s'] <= hi]
        for r in b['rechecks_between']:
            r['complete_to_recheck_result_s'] = r3(diff(comp, r['t']))
        if executed:
            fs = tk['first_send_s']
            b['G_task_book_s'] = r3(diff(comp, fs))  # COMPLETE (or job start) -> first sent point
            b['G_task_book_kind'] = 'G_box' if kind in ('DIRECT_FROM_RELEASE', 'RETURN_TO_OBSERVATION_RECHECK') else 'G_batch'
            b['release_to_first_send_s'] = r3(diff(rel, fs))
            b['release_to_first_commit_s'] = r3(diff(rel, tk.get('first_commit_s')))
            robot = (ret or {}).get('send_span_s') or 0.0
            dwell = (ret or {}).get('arrival_dwell_s') or 0.0
            b['software_release_to_first_send_s'] = r3(diff(rel, fs) - robot - dwell) if rel is not None else None
            # previous release -> arm arrived at this carton's approach end (pre-contact pose): what the next
            # carton really costs between two releases before contact, whichever way it connects
            seg0 = (tk.get('segments') or [{}])[0]
            b['approach_send_s'] = seg0.get('send_span_s')
            b['release_to_approach_arrival_s'] = r3(diff(rel, seg0.get('arrival_s'))) if prev else None
        else:
            end = x.get('planning_failed_s') or x.get('execution_refused_s') or x.get('terminal_s')
            b['release_to_end_s'] = r3(diff(rel, end))
            b['end_reason'] = x.get('planning_failed_reason') or ('EXECUTION_REFUSED' if x.get('execution_refused_s') else None)
        res.append(b)
        if executed:
            prev = x
    return res


def job_totals(job, order, t0):
    ivs = dict(motion=[], dwell=[], pressure=[])
    executed = [x for x in order if (x.get('task') or {}).get('first_send_s') is not None]
    for x in executed:
        for k in ivs:
            ivs[k] += x['task']['intervals'][k]
    real = [x for x in executed if x['task'].get('complete_s') and not x['task'].get('grip_failed')]
    empty = [x for x in executed if x['task'].get('grip_failed')]
    out = dict(rounds=len(order), executed_rounds=len(executed), real_cartons=len(real), empty_rounds_grip_failed=len(empty))
    if not executed:
        return out
    last = executed[-1]['task']
    end_active = last.get('complete_s') or last.get('release_confirmed_s') or (last['segments'][-1]['arrival_s'] if last.get('segments') else None)
    out['active_window'] = budget(t0, end_active, ivs)  # job start -> last executed COMPLETE
    out['tail_after_last_complete_s'] = r3(diff(end_active, job.get('job_ended_s')))
    # per-carton release-to-release windows
    per = []
    prev_rel = t0
    for x in executed:
        rel = x['task'].get('release_confirmed_s')
        if rel is None:
            continue
        bb = budget(prev_rel, rel, ivs)
        bb.update(round=x['round'], grip_failed=x['task'].get('grip_failed'), plan_source=x.get('plan_source'))
        per.append(bb)
        prev_rel = rel
    out['release_to_release'] = per
    gaps = [b for b in job['boundaries'] if b.get('G_task_book_s') is not None]
    n = len(executed)
    out['task_book'] = dict(
        gaps_s=[b['G_task_book_s'] for b in gaps], kinds=[b['G_task_book_kind'] + ':' + b['kind'] for b in gaps],
        mean_software_per_executed_round_s=r3(sum(b['G_task_book_s'] for b in gaps) / n) if n else None,
        mean_software_per_executed_round_excl_job_start_s=r3(sum(b['G_task_book_s'] for b in gaps if b['kind'] != 'JOB_START') / n) if n else None)
    out['software_per_executed_round_s'] = r3(out['active_window']['software_s'] / n) if out['active_window'] else None
    return out


# ----------------------------------------------------------------------------- standalone executed tasks

def standalone_tasks(tree, root, in_jobs, task_cache):
    res = []
    for td in sorted(root.iterdir()):
        if td.name == 'jobs' or td.name in in_jobs or not (td / 'events.jsonl').is_file() or not (td / 'motion').is_dir():
            continue
        if td.name not in task_cache:
            task_cache[td.name] = analyse_task(root, td.name)
        t = task_cache[td.name]
        if t.get('first_send_s') is None:
            continue
        res.append(dict(tree=tree, task_id=td.name, terminal_state=t.get('terminal_state'), grip_failed=t.get('grip_failed'),
                        planning_duration_s=r3((t.get('planning') or {}).get('duration_s')),
                        perception_build_s=r3((t.get('standing') or {}).get('build_s')),
                        plan_ready_to_approach_s=r3(diff(t.get('plan_ready_s'), t.get('approach_s'))),
                        cycle_budget=t.get('cycle_budget'),
                        segments=[dict(stage=s['plan_stage'] or s['cycle_state'], planned_send_s=r3(s['planned_send_s']), actual_send_s=s['send_span_s'],
                                       stage_elapsed_s=r3(s['stage_elapsed_s']), stage_to_first_send_s=s['stage_to_first_send_s'],
                                       arrival_dwell_s=s['arrival_dwell_s']) for s in t.get('segments') or []]))
    return res


# ----------------------------------------------------------------------------- summary

def summarise(jobs, standalone):
    def pick(fn, filt=lambda j: True):
        vals = []
        for j in jobs:
            if filt(j):
                vals += fn(j)
        return vals

    def day(j):
        return (j.get('started_local') or '')[:10]

    S = {}
    for label, filt in (('2026-12-09_a1fb97b_direct_next', lambda j: j['tree'] == '20261209-a1fb97b'),
                        ('2026-12-09_bf91403_morning', lambda j: j['tree'] == '20261208-bf91403'),
                        ('2026-12-07', lambda j: day(j) == '2026-12-07'),
                        ('2026-12-08', lambda j: day(j) == '2026-12-08'),
                        ('2026-12-05', lambda j: day(j) == '2026-12-05'),
                        ('2026-12-01_02', lambda j: day(j) in ('2026-12-01', '2026-12-02'))):
        js = [j for j in jobs if filt(j)]
        if not js:
            continue
        s = dict(jobs=len(js), classes={}, real_cartons=sum(j['totals']['real_cartons'] for j in js),
                 empty_rounds=sum(j['totals']['empty_rounds_grip_failed'] for j in js))
        for j in js:
            s['classes'][j['class']] = s['classes'].get(j['class'], 0) + 1
        bnd = [b for j in js for b in j['boundaries']]
        s['boundaries'] = {}
        for kind in sorted({b['kind'] for b in bnd}):
            bs = [b for b in bnd if b['kind'] == kind]
            s['boundaries'][kind] = dict(
                n=len(bs),
                G_task_book_s=stats([b.get('G_task_book_s') for b in bs]),
                release_to_first_send_s=stats([b.get('release_to_first_send_s') for b in bs]),
                software_release_to_first_send_s=stats([b.get('software_release_to_first_send_s') for b in bs]),
                approach_send_s=stats([b.get('approach_send_s') for b in bs]),
                release_to_approach_arrival_s=stats([b.get('release_to_approach_arrival_s') for b in bs]),
                return_send_s=stats([(b.get('return') or {}).get('send_s') for b in bs]),
                return_dwell_s=stats([(b.get('return') or {}).get('arrival_dwell_s') for b in bs]),
                complete_to_frame_s=stats([b['parts_s']['complete_to_frame'] for b in bs]),
                frame_to_observed_s=stats([b['parts_s']['frame_to_observed'] for b in bs]),
                complete_to_observed_s=stats([b['parts_s']['complete_to_observed'] for b in bs]),
                observed_to_plan_ready_s=stats([b['parts_s']['observed_to_plan_ready'] for b in bs]),
                observed_to_planning_failed_s=stats([b['parts_s']['observed_to_planning_failed'] for b in bs]),
                plan_ready_to_approach_s=stats([b['parts_s']['plan_ready_to_approach'] for b in bs]),
                approach_to_commit_s=stats([b['parts_s']['approach_to_commit'] for b in bs]),
                commit_to_first_send_s=stats([b['parts_s']['commit_to_first_send'] for b in bs]),
                release_to_end_s=stats([b.get('release_to_end_s') for b in bs]))
        rows = [r for j in js for r in j['rounds']]
        heads = [r for r in rows if r['plan_source'] in (None, 'BATCH_HEAD')]
        s['batch_head_planning'] = dict(
            planning_duration_s_plan_ready=stats([r['planning']['planning_duration_s'] for r in heads if r['planning']['observed_to_plan_ready_s'] is not None]),
            observed_to_plan_ready_s=stats([r['planning']['observed_to_plan_ready_s'] for r in heads]),
            observed_to_planning_failed_s=stats([r['planning']['observed_to_planning_failed_s'] for r in heads]))
        s['perception'] = dict(build_s=stats([r['observation']['perception_build_s'] for r in heads]),
                               detection_round_trip_s=stats([r['observation']['detection_round_trip_s'] for r in heads]),
                               detection_server_inference_s=stats([r['observation']['detection_server_inference_s'] for r in heads]),
                               job_start_to_frame_s=stats([r['observation']['reference_to_frame_s'] for r in heads if r['observation']['reference'] == 'JOB_START']),
                               previous_complete_to_frame_s=stats([r['observation']['reference_to_frame_s'] for r in heads if r['observation']['reference'] == 'PREVIOUS_COMPLETE']))
        pre = [p for j in js for p in j['preplans']]
        s['preplans'] = dict(n=len(pre), outcomes={}, preplan_s_planned=stats([p['preplan_s'] for p in pre if p['planned']]),
                             preplan_s_failed=stats([p['preplan_s'] for p in pre if not p['planned']]),
                             slack_to_running_release_s=stats([p['slack_to_that_round_release_s'] for p in pre]),
                             process_planning_s_promoted=stats([p['process_planning_s'] for p in pre]),
                             finished_before_running_release=sum(1 for p in pre if p['finished_before_that_round_release']),
                             processes=sorted({'%s/nice %s (process reports nice %s)' % (p['process'], p['nice'], p['nice_reported_by_process']) for p in pre}))
        for p in pre:
            key = p['outcome'].split('_ROUND_')[0]
            s['preplans']['outcomes'][key] = s['preplans']['outcomes'].get(key, 0) + 1
        ex = [r for r in rows if r['executed']]
        s['pre_execute'] = dict(plan_ready_to_approach_s=stats([r['pre_execute']['plan_ready_to_approach_s'] for r in ex]),
                                approach_to_commit_s=stats([r['pre_execute']['approach_to_commit_s'] for r in ex]),
                                commit_to_first_send_s=stats([r['pre_execute']['commit_to_first_send_s'] for r in ex]),
                                binding_hash_s=stats([r['pre_execute']['binding_hash_s'] for r in ex]),
                                gc_collect_s=stats([r['pre_execute']['gc_collect_s'] for r in ex]))
        s['batch_head_planning']['targets_searched'] = stats([r['planning']['targets_searched'] for r in heads])
        segs = {}
        for r in ex:
            for sg in r['segments']:
                if sg['motion_state'] != 'SUCCEEDED':  # a stopped segment is not a timing sample
                    continue
                key = sg['stage'] + (' (from release)' if sg['segment'] == 0 and r['plan_source'] == 'BATCH_PREPLAN_DIRECT_FROM_RELEASE' else '')
                segs.setdefault(key, []).append(sg)
        s['segments'] = {k: dict(n=len(v), planned_send_s=stats([x['planned_send_s'] for x in v]), actual_send_s=stats([x['actual_send_s'] for x in v]),
                                 send_minus_planned_s=stats([x['send_minus_planned_s'] for x in v]),
                                 stage_elapsed_s=stats([x['stage_elapsed_s'] for x in v]), stage_minus_planned_s=stats([x['stage_minus_planned_s'] for x in v]),
                                 stage_to_first_send_s=stats([x['stage_to_first_send_s'] for x in v]),
                                 stage_to_package_written_s=stats([x['stage_to_package_written_s'] for x in v]),
                                 package_mb=stats([x['package_mb'] for x in v]),
                                 arrival_dwell_s=stats([x['arrival_dwell_s'] for x in v]),
                                 arrival_to_next_state_s=stats([x['arrival_to_next_state_s'] for x in v]),
                                 time_scale=sorted({x['time_scale'] for x in v if x['time_scale'] is not None}))
                         for k, v in segs.items()}
        s['pressure'] = dict(establish_vacuum_ok_s=stats([r['pressure']['establish_vacuum_s'] for r in ex if not r['grip_failed']]),
                             establish_vacuum_failed_s=stats([r['pressure']['establish_vacuum_s'] for r in ex if r['grip_failed']]),
                             grip_failed_release_s=stats([r['pressure']['grip_failed_release_s'] for r in ex]),
                             release_s=stats([r['pressure']['release_s'] for r in ex]))
        for ph in ('grip', 'release'):
            dd = [((r['pressure'].get('detail') or {}).get(ph) or {}) for r in ex]
            s['pressure'][ph + '_valve_to_first_qualifying_s'] = stats([x.get('valve_to_first_qualifying_s') for x in dd])
            s['pressure'][ph + '_first_qualifying_to_satisfied_s'] = stats([x.get('first_qualifying_to_satisfied_s') for x in dd])
        s['slowdown_added_per_cycle_s'] = stats([r.get('slowdown_added_s') for r in ex if r['cycle_state'] == 'COMPLETE'])
        s['waits'] = dict(wait_next_carton_at_release_s=stats([r['waits']['wait_next_carton_at_release_s'] for r in ex]),
                          receiver_gate_waited_s=stats([r['waits']['receiver_gate_waited_s'] for r in ex]),
                          receiver_gate_remaining_s=stats([r['waits']['receiver_gate_remaining_s'] for r in ex]),
                          wait_receiver_clear_state_entries=sum(1 for r in ex if r['waits']['wait_receiver_clear_state_s'] is not None))
        cyc = [r['cycle_budget'] for r in ex if r['cycle_budget'] and r['cycle_state'] == 'COMPLETE']
        s['cycle_approach_to_complete'] = {k: stats([c[k] for c in cyc]) for k in ('window_s', 'robot_motion_s', 'arrival_dwell_s', 'pressure_s', 'software_s')}
        s['cycle_software_detail'] = {k: stats([(c.get('software_detail') or {}).get(k) for c in cyc]) for k in ('segment_start_to_first_send_s', 'arrival_to_next_state_s', 'wait_next_carton_at_release_s')}
        rr = [w for j in js for w in (j['totals'].get('release_to_release') or [])]
        keys = ('window_s', 'robot_motion_s', 'arrival_dwell_s', 'pressure_s', 'software_s')
        s['release_to_release'] = dict(
            real={k: stats([w[k] for w in rr if not w['grip_failed']]) for k in keys},
            empty={k: stats([w[k] for w in rr if w['grip_failed']]) for k in keys},
            real_by_source={src: {k: stats([w[k] for w in rr if not w['grip_failed'] and (w['plan_source'] or 'NONE') == src]) for k in keys}
                            for src in sorted({(w['plan_source'] or 'NONE') for w in rr if not w['grip_failed']})})
        S[label] = s
    return S


def find_roots(paths):
    roots = []
    if not paths:
        paths = sorted(str(p) for p in FIELD.glob('*/') if (p / 'outputs' / 'single_carton' / 'jobs').is_dir())
    for p in map(Path, paths):
        if (p / 'outputs' / 'single_carton').is_dir():
            roots.append((p.name, p / 'outputs' / 'single_carton'))
        elif (p / 'jobs').is_dir():
            roots.append((p.parent.parent.name, p))
    return roots


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('paths', nargs='*')
    ap.add_argument('--output', default=str(Path(__file__).with_name('timing-summary.json')))
    a = ap.parse_args()
    jobs, standalone = [], []
    for tree, root in find_roots(a.paths):
        cache = {}
        pidx = index_preplans(root)
        in_jobs = set()
        for jd in sorted((root / 'jobs').glob('*/')):
            if not (jd / 'events.jsonl').is_file():
                continue
            j = analyse_job(tree, root, jd, pidx, cache)
            jobs.append(j)
            in_jobs |= {r['task_id'] for r in j['rounds'] if r.get('task_id')}
            in_jobs |= {p['task_id'] for p in j['preplans']}
        standalone += standalone_tasks(tree, root, in_jobs, cache)
    jobs.sort(key=lambda j: j.get('started_local') or '')
    out = dict(schema='eco65_field_timing_summary_v1',
               generated_local=datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
               sources=[str(r) for _, r in find_roots(a.paths)],
               definitions=dict(
                   robot_motion='每段第一个发送点到最后一个发送点（motion/<id>/events.jsonl 的 send.sent_s）',
                   arrival_dwell='最后一个发送点到到位判定成立（result.arrival_rule_satisfied_s，规则含 0.4 s 驻留）',
                   pressure='ESTABLISH_VACUUM / GRIP_FAILED_RELEASE / RELEASE 状态持续时间（发阀到压力规则成立或超时）',
                   software='窗口内其余时间',
                   G_task_book='上一执行轮 COMPLETE（首轮为 job_started）到本轮第一段首个发送点；DIRECT/RECHECK 记 G_box，其余记 G_batch',
                   release_to_first_send='上一轮释放压力确认（首轮为 job_started）到本轮首个发送点；software_release_to_first_send 再减去其间空载回程的发送和到位停留',
                   release_to_release='上一轮释放确认（首轮为 job_started）到本轮释放确认的窗口，按上面四类拆分'),
               jobs=jobs, standalone_executed_tasks=standalone, summary=summarise(jobs, standalone))
    text = json.dumps(out, indent=1, ensure_ascii=False, default=str)
    Path(a.output).write_text(text, encoding='utf-8')
    # short console table
    print('%-17s %-19s %-8s %-28s %-24s %s' % ('tree', 'start', 'job', 'class', 'end', 'rounds (source/state/grip_failed)'))
    for j in jobs:
        rs = ' | '.join('%s/%s/%s' % ((r['plan_source'] or '-').replace('BATCH_', '').replace('PREPLAN_DIRECT_FROM_RELEASE', 'DIRECT'),
                                      r['cycle_state'] or ('PLAN_FAILED' if r['planning_failed_reason'] else '-'), 'GF' if r['grip_failed'] else '')
                        for r in j['rounds'])
        print('%-17s %-19s %-8s %-28s %-24s %s' % (j['tree'], j['started_local'], j['job_short'], j['class'], j['end_reason'], rs))
    print('written', a.output)


if __name__ == '__main__':
    main()
