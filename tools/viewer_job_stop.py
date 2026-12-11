"""Why a continuous job stopped, for ``tools/view_field_failures_in_sim.py`` (user 2026-12-11 "把作业停下的原因，做到三维查看器里").

Reads a field job's records only (``jobs/<id>/job.json`` and ``events.jsonl``, the task records it names): the job's
end reason in words, each batch's end, the round the job stopped at and, for that round, the frame to show:

- the round's own task record (a planning failure, the last grip-failed cycle);
- the frame the job wrote when it ended at an observation (``stop_frame``, written since 2026-12-11 by
  ``ContinuousJob._record_stop_frame``);
- for older jobs that ended at an observation, nothing of that frame is on disk: the batch head frame of the previous
  batch with that batch's taken cartons removed is shown instead, said so in words, without detection labels (the
  detection numbers of the stop round are not that frame's).

Display only: no device import or connection, no permit, no motion or valve command.
"""
import datetime
import json
import re
from pathlib import Path

import numpy as np

try:
    from unloading_sim.workbench.continuous.job import END_REASONS
except Exception:      # display only: the words are optional
    END_REASONS = {}

BATCH_END = {'RECHECK_FAILED': '箱间复核没过', 'LAST_CARTON_OF_BATCH': '本批最后一箱已完成', 'CYCLE_GRIP_FAILED': '吸附失败，批次结束',
             'NEXT_NOT_PLANNED': '下一箱没规划出来', 'BATCH_FRAME_EXPIRED': '批首帧过期', 'QUEUE_DONE': '本批都抓完了'}
RECHECK_ITEM = {'target_unchanged': '下一箱和批首帧比变了（深度 / 颜色）', 'free_space': '要经过的空间里出现了新东西',
                'depth_coverage': '深度丢得太多', 'camera_pose': '相机位置变了', 'cycle': '上一轮没正常结束', 'start': '起点偏了'}
UNRESOLVED_TEXT = {'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD': '看不全，尺寸 / 厚度定不下来，不能抓',
                   'RESTING_UNDER_RESOLVED_UPPER': '下层箱，上面压着已识别的箱子'}


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default


def hhmm(ns):
    return datetime.datetime.fromtimestamp(ns/1e9).strftime('%H:%M:%S') if ns else '?'


def events(job_dir):
    """The job's events without the per-sample ones."""
    out = []
    try:
        with open(job_dir/'events.jsonl', encoding='utf-8') as f:
            for line in f:
                if '"kind": "feedback"' in line or '"kind": "tracking"' in line:
                    continue
                try:
                    out.append(json.loads(line))
                except ValueError:
                    continue
    except OSError:
        pass
    return out


def job_entries(records):
    """Every job of a record root with rounds, oldest first: dict(id, dir, job, events, title, summary)."""
    out = []
    for d in sorted((records/'jobs').glob('*'), key=lambda p: p.stat().st_mtime):
        job = read_json(d/'job.json', {}) or {}
        if not job.get('rounds'):
            continue
        ev = events(d)
        entry = dict(id=d.name, dir=d, job=job, events=ev)
        entry['summary'] = summary(records, entry)
        s = entry['summary']
        entry['title'] = f"{d.name[:8]} · {s['start']}–{s['end']} · 抓走 {s['carried']} 箱 · 停：{s['label']}"
        out.append(entry)
    return out


def _numbers(indices):
    return '、'.join(f'{i} 号' for i in indices)


def recheck_shift_mm(records, preplan_task, head_task):
    """(median depth change in mm, + = farther; % of pixels changed > 4 mm) of the next carton's judged mask in a
    failed batch recheck against its batch head frame, or None."""
    task, head = preplan_task, head_task
    if not task or not head:
        return None
    try:
        with np.load(records/task/'batch-recheck-failure.npz', allow_pickle=False) as r:
            mask = r['target_mask'].astype(bool); depth = r['depth'].astype(float)
        with np.load(records/head/'observation.npz', allow_pickle=False) as h:
            head_depth = h['depth'].astype(float)
        scale = float((read_json(records/head/'observation.json', {}) or {}).get('depth_scale_m') or .001)
        valid = mask & (depth > 0) & (head_depth > 0)
        if valid.sum() < 50:
            return None
        diff = (depth - head_depth)[valid]*scale*1000
        return float(np.median(diff)), float(np.mean(np.abs(np.round(diff, 2)) > 4)*100)
    except (OSError, KeyError, ValueError):
        return None


def summary(records, entry):
    """dict(start, end, carried, reason, label, detail, stop_round, lines) of one job."""
    job = entry['job']; ev = entry['events']; rounds = job.get('rounds') or []
    end = job.get('end') or {}
    reason = end.get('reason') or job.get('state') or '?'
    label = end.get('label') or END_REASONS.get(reason, reason)
    started = next((e['host_utc_ns'] for e in ev if e.get('kind') == 'job_started'), None)
    carried = sum(1 for r in rounds if r.get('cycle_state') == 'COMPLETE' and not (r.get('grip_failed') or r.get('carton_still_present')))
    stop = rounds[-1] if rounds else {}
    lines = [f"■ 作业 {entry['id'][:8]} 在第 {stop.get('round', '?')} 轮停下：{label}（{reason}）",
             f"   {hhmm(started)} 开始，{hhmm(end.get('utc_ns'))} 停；共 {len(rounds)} 轮，实际抓走 {carried} 箱"]
    # Each batch: its rounds and why it ended.
    heads = {}
    for r in rounds:
        if r.get('batch_position') == 1 and r.get('task_id'):
            heads[r.get('batch')] = r['task_id']
    for e in ev:
        if e.get('kind') == 'batch_ended':
            b = e.get('batch'); members = [r for r in rounds if r.get('batch') == b and r.get('cycle_state')]
            took = [r for r in members if not r.get('grip_failed')]
            text = f"   第 {b} 批：{len(members)} 轮" + (f"（抓走 {_numbers([r.get('target_detection_index') for r in took])}）" if took else '') \
                + f" → {BATCH_END.get(e.get('reason'), e.get('reason'))}"
            if e.get('reason') == 'RECHECK_FAILED':
                rc = next((x for x in ev if x.get('kind') == 'box_recheck' and x.get('batch') == b and x.get('result') == 'FAIL'), None)
                if rc is not None:
                    nxt = re.search(r'carton-(\d+)$', str(rc.get('next_target')))
                    text += '：' + '、'.join(RECHECK_ITEM.get(i, i) for i in rc.get('failed') or [])
                    shift = recheck_shift_mm(records, rc.get('preplan_task_id'), heads.get(b))
                    if nxt:
                        text += f"（下一箱 {nxt.group(1)} 号"
                        text += (f"，整面中位{'后退' if shift[0] > 0 else '前移'} {abs(shift[0]):.0f} mm，{shift[1]:.0f}% 的点变了 4 mm 以上）"
                                 if shift else '）')
            lines.append(text)
    grip = [r for r in rounds if r.get('grip_failed')]
    if grip:
        lines.append('   吸附没成功的轮：' + '、'.join(f"第 {r['round']} 轮（{r.get('target_detection_index')} 号）" for r in grip)
                     + '：吸盘没建立真空，箱子留在原处')
    # The stop itself.
    if reason in ('NO_ELIGIBLE_TARGET', 'ONLY_GRIP_FAILED_TARGETS_LEFT'):
        skipped = (stop.get('target_order') or {}).get('skipped') or []
        unresolved = stop.get('unresolved') or []
        if unresolved:
            by = {}
            for u in unresolved:
                by.setdefault(u.get('reason'), []).append(u.get('detection_index'))
            for why, idx in by.items():
                lines.append(f"   {_numbers(idx)}：{UNRESOLVED_TEXT.get(why, why)}")
        for s in skipped:
            if s.get('reason') == 'CARTON_RESTING_ON_TOP':
                lines.append(f"   {s['detection_index']} 号：能测全，但上面压着 {_numbers(s.get('above') or [])}，要先抓上面的")
            else:
                lines.append(f"   {s['detection_index']} 号：跳过（{s.get('reason')}）")
        above = sorted({a for s in skipped for a in s.get('above') or []})
        if above and unresolved and set(above) <= {u.get('detection_index') for u in unresolved}:
            lines.append(f"   → 压在上面的 {_numbers(above)} 都看不全、抓不了，下面的又不能先抓：这一帧没有能抓的箱，作业停")
    elif reason == 'NO_COMPLETE_PLAN':
        lines.append('   这一轮批首规划，排队的箱子都没规划出来（各箱原因见下表，选中一箱看它的失败线路）')
    elif reason == 'GRIP_FAILED_REPEATEDLY':
        lines.append('   连续 3 轮吸附没成功就停（GRIP_FAILED_REPEATEDLY，规则未变）')
    elif end.get('detail'):
        lines.append(f"   {str(end.get('detail'))[:300]}")
    sf = stop.get('stop_frame') or {}
    if not stop.get('task_id'):
        if sf.get('status') == 'WRITTEN':
            lines.append(f"   停下这一轮的帧：已写盘（{str(sf.get('task_id'))[:8]}），三维和 RGB 显示的就是它")
        else:
            lines.append('   停下这一轮的帧当时没写盘（当时的程序作业停时不存这一帧，只在内存里）：三维显示的是上一批批首帧去掉'
                         '本批已取箱后的预测场景，RGB 是那一帧（未标编号，编号和停下这一轮不同）')
    return dict(start=hhmm(started), end=hhmm(end.get('utc_ns')), carried=carried, reason=reason, label=label,
                detail=end.get('detail'), stop_round=stop.get('round'), lines=lines)


def stop_frame_task(records, rnd):
    """The task folder holding the frame of a round that ended the job at its observation (or None)."""
    sf = rnd.get('stop_frame') or {}
    task = sf.get('task_id') if sf.get('status') == 'WRITTEN' else None
    return task if task and (records/task/'observation.npz').exists() else None


def fallback_frame(rounds, stop):
    """(batch head task, taken target ids) of the batch before ``stop``: the predicted scene the stop round looked at."""
    prev = [r for r in rounds if r.get('round', 0) < stop.get('round', 0) and r.get('batch') == stop.get('batch', 0) - 1]
    head = next((r.get('task_id') for r in prev if r.get('batch_position') == 1 and r.get('task_id')), None)
    taken = [r.get('target') for r in prev if r.get('target') and r.get('cycle_state') == 'COMPLETE' and not r.get('grip_failed')]
    return head, taken


def rows_without_frame(rnd):
    """Rows of a stop round whose frame is not on disk: from the job record only."""
    rows = []
    for s in (rnd.get('target_order') or {}).get('skipped') or []:
        rows.append((s['detection_index'], None, 'SKIPPED', '跳过：上面压着 ' + _numbers(s.get('above') or [])
                     if s.get('reason') == 'CARTON_RESTING_ON_TOP' else f"跳过：{s.get('reason')}"))
    for u in rnd.get('unresolved') or []:
        why = u.get('reason')
        rows.append((u.get('detection_index'), None, 'LOWER' if why == 'RESTING_UNDER_RESOLVED_UPPER' else
                     'UNSEEN' if why == 'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD' else 'REFUSED',
                     UNRESOLVED_TEXT.get(u.get('reason'), u.get('reason'))))
    return sorted(rows, key=lambda r: (r[0] is None, r[0]))


# -- 3D display objects for detections that are not measured boxes ---------------------------------------------------
def detection_objects(geo_dir, rows):
    """{detection index: (pose 4x4, half size, kind)} for rejected detections of the frame in ``geo_dir``: a demoted
    lower carton by its demoted envelope, any other (e.g. HIDDEN_EXTENT) by the box around its mask's depth returns
    (5th-95th percentile, at least 1 cm thick: the visible part only, never its unknown extent)."""
    g = read_json(geo_dir/'geometry.json', {}) or {}
    rejected = {r['detection_index']: r for r in g.get('rejected') or []}
    wanted = {r[0] for r in rows if r[1] is None and r[0] in rejected}
    out = {}
    if not wanted:
        return out
    obs = read_json(geo_dir/'observation.json', {}) or {}
    try:
        with np.load(geo_dir/'observation.npz', allow_pickle=False) as z:
            depth = z['depth'].astype(float)
        seg = np.load(geo_dir/'segmentation.npz', allow_pickle=False)
    except OSError:
        seg = None; depth = None
    intr = obs.get('intrinsics') or {}
    T = np.asarray(obs['T_world_camera'], float) if 'T_world_camera' in obs else None
    scale = float(obs.get('depth_scale_m') or .001)
    for i in sorted(wanted):
        ev = rejected[i].get('evidence') or {}
        env = ev.get('demoted_envelope')
        if isinstance(env, dict) and 'pose' in env and 'size_m' in env:
            out[i] = (np.asarray(env['pose'], float), np.asarray(env['size_m'], float)/2, 'LOWER')
            continue
        if seg is None or T is None or not intr or f'mask_{i}' not in seg.files:
            continue
        mask = seg[f'mask_{i}'].astype(bool) & (depth > 0)
        if mask.sum() < 30:
            continue
        v, u = np.nonzero(mask); z = depth[v, u]*scale
        pts = np.stack([(u - intr['ppx'])*z/intr['fx'], (v - intr['ppy'])*z/intr['fy'], z], 1) @ T[:3, :3].T + T[:3, 3]
        lo, hi = np.percentile(pts, 5, axis=0), np.percentile(pts, 95, axis=0)
        half = np.maximum((hi - lo)/2, .005); P = np.eye(4); P[:3, 3] = (lo + hi)/2
        out[i] = (P, half, 'VISIBLE_PART')
    if seg is not None:
        seg.close()
    return out
