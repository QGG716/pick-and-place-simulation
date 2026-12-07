"""Round 4 task 4.1: every rejected object of a 0a run and the time spent on it.

Objects: targets (a searched target that failed; a target rejected before its search), detach profiles of a
searched candidate (5f precheck, region exhausted, detach audit), release-region points (rejected in the screen;
screened beyond the chosen point and discarded). Per object: stage, reason label, wall from its first event to
the decision, native worker time (`handled_s` of its requests), the part on the critical path (the lane waits for
it), and the work on the same object still running after the decision (its audit chunks after a profile was
rejected, every event of a failed target after its search ended, discarded points after the chosen one).
Per record: the critical-path time spent on finally rejected work by category; the "3_3 tail" (OUTWARD 60 mm
profile whose every screened point fell on the transfer line before the next profile) is its own category.

Reads only the replay outputs (timing-replay.json with ECO65_TIMING=1, replay-report.json, release-region-*.json,
*-end-precheck.json, complete-plan-NOT-EXECUTABLE.json); no decision is recomputed.
Usage: rejected_work_0a.py RUN_DIR [--output out.json]   (RUN_DIR holds rep1/<record>/)
"""
import argparse, json, math, re, statistics as st
from pathlib import Path


def p95(v):
    v = sorted(v)
    return v[min(len(v) - 1, max(0, math.ceil(.95 * len(v)) - 1))]


def stats(v):
    v = list(v)
    if not v:
        return dict(n=0)
    return dict(n=len(v), median=round(st.median(v), 3), p95=round(p95(v), 3), mean=round(st.mean(v), 3),
                max=round(max(v), 3), total=round(sum(v), 3))


def end(e):
    return e['start_monotonic_s'] + e['duration_s']


def handled(e):
    return float(((e.get('native') or {}).get('handled_s')) or 0.)


def profile_of(record):
    return 'OUTWARD' if record == 'detach' else record[len('detach-'):].upper()


def profile_record(profile):
    return 'detach' if profile == 'OUTWARD' else 'detach-' + profile.lower()


def label(reason):
    """Reason label: the leading token(s) of a reason string, without the JSON detail."""
    if reason is None:
        return None
    s = str(reason)
    m = re.match(r"([A-Za-z_]+:)?([A-Z0-9_]+)", s)
    head = s.split(':{')[0].split(': ')[0].split(':[')[0].split(":'")[0]
    sub = re.search(r"'reason': '([A-Z_]+)'|\"reason\": \"([A-Z_]+)\"", s)
    detail = (sub.group(1) or sub.group(2)) if sub else None
    return head + (f' / {detail}' if detail else '')


class Record:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.name = self.folder.name
        t = json.loads((self.folder / 'timing-replay.json').read_text())
        self.events = sorted((e for e in t['events'] if e.get('start_monotonic_s') is not None),
                             key=lambda e: e['start_monotonic_s'])
        self.report = json.loads((self.folder / 'replay-report.json').read_text())
        entry = [e for e in self.events if e['name'] == 'replay.plan_cycle_entry']
        self.t0 = entry[0]['start_monotonic_s'] if entry else self.events[0]['start_monotonic_s']
        self.plan_ready = entry[0]['duration_s'] if entry else None
        plan = self.folder / 'complete-plan-NOT-EXECUTABLE.json'
        self.plan = json.loads(plan.read_text())['plan'] if plan.exists() else None

    def rel(self, t):
        return round(t - self.t0, 3)

    def candidate_dirs(self):
        return sorted(p for p in self.folder.iterdir() if p.is_dir() and re.search(r'-carton-\d+-\d+$', p.name))

    def in_window(self, s, e, name=None, thread=None):
        for x in self.events:
            if x['start_monotonic_s'] < s - 1e-9 or x['start_monotonic_s'] > e + 1e-9:
                continue
            if name is not None and x['name'] != name:
                continue
            if thread is not None and not x.get('thread', '').startswith(thread):
                continue
            yield x


def analyse(folder):
    r = Record(folder)
    out = dict(record=r.name, plan_ready_s=r.plan_ready, objects=[], critical_path_rejected={})
    cp = out['critical_path_rejected']

    def add_cp(cat, v):
        cp[cat] = round(cp.get(cat, 0.) + v, 6)

    searches = [e for e in r.events if e['name'] == 'plan_cycle.search_box']
    failures = r.report.get('failures') or []
    searched_failures = [f for f in failures if 'candidate' in f]
    pre_failures = [f for f in failures if 'candidate' not in f]
    for f in pre_failures:
        out['objects'].append(dict(kind='TARGET', target=f.get('target'), stage='BEFORE_SEARCH', label=label(f.get('reason')),
                                   wall_s=None, native_s=0., critical_path_s=0., after_rejection_s=0.,
                                   note='rejected by the pre-search rest overlap check (no search span)'))
    dirs = r.candidate_dirs()
    windows = []
    for i, s in enumerate(searches):
        failed = i < len(searched_failures)
        target = searched_failures[i]['target'] if failed else None
        failed_ids = [f['target'] for f in searched_failures]
        mine = [d for d in dirs if (target is not None and d.name.startswith(target + '-')) or
                (target is None and not any(d.name.startswith(t + '-') for t in failed_ids))]
        windows.append(dict(start=s['start_monotonic_s'], end=end(s), failed=failed, target=target,
                            reason=searched_failures[i]['reason'] if failed else None,
                            folder=mine[0] if mine else None))
    for i, w in enumerate(windows):
        s, e = w['start'], w['end']
        evs = list(r.in_window(s, e))
        native = sum(handled(x) for x in evs if x['name'] == 'native.request')
        if w['failed']:
            # work of this target still running after its search ended
            after = sum(max(0., end(x) - e) for x in evs if x['name'] in ('pipeline.audit_chunk',) or
                        (x['name'] == 'native.request' and x.get('thread', '').startswith(('audit-worker', 'release-region'))))
            after_wall = max([end(x) for x in evs] + [e]) - e
            out['objects'].append(dict(kind='TARGET', target=w['target'], stage='SEARCH', label=label(w['reason']),
                                       start_s=r.rel(s), wall_s=round(e - s, 3), native_s=round(native, 3),
                                       critical_path_s=round(e - s, 3), after_rejection_worker_s=round(after, 3),
                                       after_rejection_wall_s=round(after_wall, 3)))
            add_cp('failed_target', e - s)
        profiles(r, w, evs, out, add_cp)
    return out


def profiles(r, w, evs, out, add_cp):
    lane = [x for x in evs if x.get('thread', '').startswith('candidate-lane')]
    starts = [x for x in lane if x['name'] == 'native.request' and re.fullmatch(r'detach(-[a-z0-9_]+)?-pilz-ladder', x.get('record', ''))]
    lane_end = max([end(x) for x in lane if x['name'] == 'lane.plan_candidate'] + [w['end']])
    alt = [x for x in lane if x['name'] == 'native.request' and '-alt' in x.get('record', '')]
    rejected = {}
    if w['failed'] and 'ALL_PROFILES_REJECTED:' in (w['reason'] or ''):
        try:
            for x in json.loads(w['reason'].split('ALL_PROFILES_REJECTED:', 1)[1]):
                rejected.setdefault(x['profile'], x['reason'])
        except ValueError:
            pass
    chosen_profile = None
    if not w['failed'] and r.plan is not None:
        for seg in r.plan.get('segments', []):
            ev = (seg.get('package') or {}).get('evidence') or {}
            if ev.get('detach_profile'):
                chosen_profile = ev['detach_profile']
                for x in ev.get('rejected_detach_profiles') or []:
                    rejected.setdefault(x['profile'], x['reason'])
    for j, st_ev in enumerate(starts):
        rec = st_ev['record'][:-len('-pilz-ladder')]
        prof = profile_of(rec)
        p_start = st_ev['start_monotonic_s']
        nxt = [x['start_monotonic_s'] for x in starts[j + 1:]] + [x['start_monotonic_s'] for x in alt if x['start_monotonic_s'] > p_start]
        p_end = min(nxt) if nxt else lane_end
        folder = w['folder']
        pre = folder / f'{rec}-end-precheck.json' if folder else None
        pre_result = json.loads(pre.read_text()).get('result') if pre and pre.exists() else None
        region_file = folder / f'release-region-{prof.lower()}.json' if folder else None
        region = json.loads(region_file.read_text()) if region_file and region_file.exists() else None
        tag = prof.lower()
        point_rows = point_objects(r, w, evs, region, tag, prof) if region else []
        if region and region.get('_schedule'):
            out.setdefault('region_schedules', []).append(dict(profile=prof, target=w['target'] or 'chosen target', **region['_schedule']))
        is_chosen = (prof == chosen_profile) and not w['failed']
        if is_chosen:
            for p in point_rows:
                out['objects'].append(p)
            chosen = [p for p in point_rows if p['stage'] == 'CHOSEN']
            first = min([p['start_abs'] for p in point_rows], default=None)
            if chosen and first is not None:
                wait = chosen[0]['start_abs'] - first
                add_cp('release_points_before_chosen', max(0., wait))
            continue
        reason = rejected.get(prof)
        if pre_result == 'REJECTED':
            stage = '5F_PRECHECK'
        elif region is not None and region.get('result') not in (None, 'CHOSEN') and not region.get('chosen'):
            stage = 'REGION_EXHAUSTED'
        elif reason is not None and 'SENT_PATH' in reason:
            stage = 'DETACH_AUDIT'
        else:
            stage = 'OTHER'
        all_line = bool(point_rows) and all(p['stage'] == 'REJECTED' and (p['label'] or '').startswith('TRANSFER_LINE')
                                            for p in point_rows if p['stage'] != 'NOT_REACHED')
        tail = stage == 'REGION_EXHAUSTED' and prof == 'OUTWARD' and all_line
        chunks = [x for x in evs if x['name'] == 'pipeline.audit_chunk' and x.get('record') == rec]
        after = sum(max(0., end(x) - max(x['start_monotonic_s'], p_end)) for x in chunks)
        after_wall = max([end(x) for x in chunks] + [p_end]) - p_end
        native = sum(handled(x) for x in evs if x['name'] == 'native.request' and p_start - 1e-9 <= x['start_monotonic_s'] < p_end
                     and x.get('thread', '').startswith(('candidate', 'release-region')))
        audit_native = sum(handled(x) for x in evs if x['name'] == 'native.request' and re.fullmatch(re.escape(rec) + r'-sent-p\d+', x.get('record', '')))
        obj = dict(kind='PROFILE', target=w['target'] or 'chosen target', profile=prof, stage=stage,
                   label=label(reason) if reason else stage, start_s=r.rel(p_start), wall_s=round(p_end - p_start, 3),
                   native_s=round(native, 3), audit_native_s=round(audit_native, 3), critical_path_s=round(p_end - p_start, 3),
                   after_rejection_worker_s=round(after, 3), after_rejection_wall_s=round(after_wall, 3),
                   points_screened=len([p for p in point_rows if p['stage'] != 'NOT_REACHED']), tail_3_3=tail)
        out['objects'].append(obj)
        for p in point_rows:
            p['in_rejected_profile'] = True
            out['objects'].append(p)
        if not w['failed']:
            add_cp('outward_60mm_tail_3_3' if tail else f'rejected_profile_{stage.lower()}', p_end - p_start)


def point_objects(r, w, evs, region, tag, prof):
    rows = []
    reqs = [x for x in evs if x['name'] == 'native.request' and x.get('record', '').startswith('release-region-')]
    spans = [x for x in evs if x['name'] == 'search.release_region_point']
    chosen_order = (region.get('chosen') or {}).get('order') if isinstance(region.get('chosen'), dict) else None
    decision = None
    for row in region.get('screened', []):
        k = row['order']
        mine = [x for x in reqs if re.fullmatch(r'release-region-[a-z-]+-' + re.escape(tag) + '-' + str(k), x['record'])]
        if not mine:
            rows.append(dict(kind='POINT', profile=prof, order=k, stage='NOT_REACHED', label=row.get('reason')))
            continue
        a = min(x['start_monotonic_s'] for x in mine)
        span = [x for x in spans if x.get('order') == k and x['start_monotonic_s'] <= a + 1e-6 and end(x) >= a]
        s0 = min([x['start_monotonic_s'] for x in span] + [a])
        e0 = max([end(x) for x in span] + [end(x) for x in mine])
        result = row.get('result')
        stage = 'CHOSEN' if result == 'CHOSEN' else 'REJECTED' if result == 'REJECTED' else str(result)
        if result == 'CHOSEN':
            decision = e0
        rows.append(dict(kind='POINT', profile=prof, order=k, stage=stage,
                         label=(row.get('reason') or '').split(':{')[0].split(':[')[0] if result != 'CHOSEN' else None,
                         start_s=r.rel(s0), start_abs=s0, wall_s=round(e0 - s0, 3), native_s=round(sum(handled(x) for x in mine), 3),
                         requests=len(mine), worker=(span[0].get('thread') if span else None)))
    region_schedule(rows, region)
    if chosen_order is not None:
        # points of the same batch screened beside the chosen one: not in the region record (the walk stops at
        # the chosen point), only their requests show them; their work is discarded.
        later = {}
        for x in reqs:
            m = re.fullmatch(r'release-region-[a-z-]+-' + re.escape(tag) + r'-(\d+)', x['record'])
            if m and int(m.group(1)) > chosen_order:
                later.setdefault(int(m.group(1)), []).append(x)
        for k, mine in sorted(later.items()):
            s0 = min(x['start_monotonic_s'] for x in mine); e0 = max(end(x) for x in mine)
            rows.append(dict(kind='POINT', profile=prof, order=k, stage='SCREENED_BESIDE_CHOSEN_DISCARDED', label=None,
                             start_s=r.rel(s0), start_abs=s0, wall_s=round(e0 - s0, 3),
                             native_s=round(sum(handled(x) for x in mine), 3), requests=len(mine)))
    if decision is not None:
        for p in rows:
            if p['stage'] == 'REJECTED' and p['order'] > chosen_order:
                p['stage'] = 'SCREENED_AFTER_CHOSEN_DISCARDED'
    return rows


def region_schedule(rows, region):
    """Barrier cost of the batched screen: the first point alone, then batches of one point per worker that wait
    for their slowest point. Estimate of a queue schedule with the same point durations (a worker takes the next
    point as soon as it is free; the decision still waits for every earlier point): the time until the chosen point
    (or the last point) is resolved. Only an estimate (point durations are those measured under the batch schedule)."""
    pts = sorted((p for p in rows if p.get('start_abs') is not None), key=lambda p: p['order'])
    if len(pts) < 2:
        return
    workers = max(1, int(region.get('workers') or 3))
    t0 = pts[0]['start_abs']
    batch_end = max(p['start_abs'] + p['wall_s'] for p in pts) - t0
    stop = next((i for i, p in enumerate(pts) if p['stage'] == 'CHOSEN'), len(pts) - 1)
    free = [pts[0]['wall_s']] * workers   # first point alone, as now
    done = [pts[0]['wall_s']]
    for p in pts[1:stop + 1]:
        k = min(range(workers), key=lambda i: free[i])
        free[k] += p['wall_s']
        done.append(free[k])
    queue_end = max(done)
    measured_end = max(p['start_abs'] + p['wall_s'] for p in pts[:stop + 1]) - t0
    region['_schedule'] = dict(measured_s=round(measured_end, 3), queue_estimate_s=round(queue_end, 3),
                               saving_estimate_s=round(measured_end - queue_end, 3), points=stop + 1, workers=workers)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--output')
    a = ap.parse_args()
    recs = sorted(p for p in (Path(a.run) / 'rep1').iterdir() if p.is_dir() and (p / 'timing-replay.json').exists())
    rows = [analyse(p) for p in recs]
    cats = sorted({c for x in rows for c in x['critical_path_rejected']})
    per_frame = [sum(x['critical_path_rejected'].values()) for x in rows]
    sched = [s for x in rows for s in x.get('region_schedules', [])]
    agg = dict(region_queue_schedule=dict(screens=len(sched), saving_estimate=stats([s['saving_estimate_s'] for s in sched]),
                                          per_frame_saving_estimate=stats([sum(s['saving_estimate_s'] for s in x.get('region_schedules', [])) for x in rows])),
               per_frame_total=stats(per_frame),
               per_category={c: stats([x['critical_path_rejected'].get(c, 0.) for x in rows]) for c in cats},
               frames_with_rejected_work=sum(1 for v in per_frame if v > 0))
    kinds = {}
    for x in rows:
        for o in x['objects']:
            key = f"{o['kind']}:{o['stage']}"
            kinds.setdefault(key, []).append(o)
    agg['objects'] = {k: dict(count=len(v), wall=stats([o['wall_s'] for o in v if o.get('wall_s') is not None]),
                              native=stats([o.get('native_s', 0.) for o in v]),
                              after_rejection_worker=stats([o.get('after_rejection_worker_s', 0.) for o in v if 'after_rejection_worker_s' in o]),
                              labels=sorted({str(o.get('label')) for o in v})[:12]) for k, v in sorted(kinds.items())}
    for x in rows:
        for o in x['objects']:
            o.pop('start_abs', None)
    out = dict(schema='eco65_round4_rejected_work_v1', run=str(a.run), aggregate=agg, records=rows)
    if a.output:
        Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps(agg, indent=1, ensure_ascii=False)[:6000])
    for x in rows:
        if x['critical_path_rejected']:
            print(x['record'], {k: round(v, 2) for k, v in x['critical_path_rejected'].items()})


if __name__ == '__main__':
    main()
