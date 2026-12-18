#!/usr/bin/env python3
"""Per-carton planning time breakdown (read only; 2026-12-18 plan overhead step 0).

Input: one carton's record folder - an offline ``tools/batch_feasibility.py`` ``carton-k`` folder or a field task
folder under ``outputs/single_carton/``. Nothing in it is changed.

Output (JSON, and a short text table with --text):
* phases on the planning timeline: preparation, candidate generation (ends at ``<target>-candidates.json``),
  endpoint screen (ends at ``top-grip-screening.json`` / ``candidate-priority.json``; the screen's own
  ``decided_after_s`` is reported too), candidate chain (per candidate: approach / contact / detach profiles /
  release region / detach_transfer / return; ends at ``complete-plan.json`` or the next target), and after;
* native requests per candidate, segment and fallback branch (profile, region point, via angle);
* per request class: elapsed_s, request_wall_s, transport_and_worker_s and the native workspace / audit fields
  (eligible_pairs, pair_cache, pair_filter_s, prepare_s, phases.*.broad_phase_s / narrow_s / proxy_sphere_cleared,
  sent_path_audit.constraint_s, mtc_plan_s, scene_import_s, legacy_intersection_s);
* the wall-clock share of "fixed overhead / collision computation / planner solve / Python scheduling": every
  instant of the carton's planning window is split evenly over the native requests in flight then (each split by
  its own fixed / collision / solve proportions); an instant with no request in flight is Python scheduling (or
  disk writes, which are mostly asynchronous and reported by bytes and by ``disk.write`` spans);
* evidence bytes written.

Times: with ``timing-events.json`` (``ECO65_TIMING=1`` offline replays of this branch) every native request has
its monotonic start, its folder, its request id and the worker's own ``native_timing`` segments. Without it (field
records, older replays) a request ends at its record file's modification time and starts ``elapsed_s`` earlier;
records are written asynchronously, so those times carry a 0.1-0.3 s error. Every number says which source it used.
"""
import argparse
import json
import math
import os
import re
import sys
from pathlib import Path

NATIVE_SUFFIX = '-native.json'
# Native top-level segments (worker native_timing) by category. Nested segments are listed for the detail table
# only and never added to the categories.
FIXED_SEGMENTS = {'dispatch.scene_handle_expand', 'dispatch.request_copy', 'dispatch.geometry_ref_expand',
                  'allowed_pairs.derive', 'scene.diff_acm_attachment', 'process_policy.construct',
                  'clearance.construct_and_workspace', 'validate.reply_evidence', 'world.compare_same_fingerprint',
                  'world.import_new_scene', 'plan.solution_to_points'}
COLLISION_SEGMENTS = {'validate.legacy_collision', 'validate.endpoint_state', 'validate.check_path', 'plan.start_goal_checks',
                      'plan.start_legacy_collision', 'plan.solution_predicate_check', 'plan.output_check_path'}
SOLVE_SEGMENTS = {'plan.solve_pilz', 'plan.solve_ompl', 'ik'}
NESTED_PREFIXES = ('workspace.', 'sub.', 'clearance.single_carton_contact', 'clearance.workspace_allocation', 'clearance.state_copy_update')


def load(path):
    try:
        return json.loads(Path(path).read_text())
    except Exception:
        return None


def quantile(values, q):
    v = sorted(x for x in values if x is not None and math.isfinite(x))
    if not v:
        return None
    k = (len(v)-1)*q
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] if lo == hi else v[lo]+(v[hi]-v[lo])*(k-lo)


def classify(name):
    """(segment, branch, is_sent_audit) of a native record name (without -native.json)."""
    sent = '-sent-' in name or name.endswith('-sent')
    if name.startswith('approach-vias-') or name.startswith('approach-via-'):
        m = re.match(r'approach-vias?-(-?\d+)-(\d+)', name)
        return 'screen.approach_via', (f'via {m.group(1)} leg {m.group(2)}' if m else name), False
    for stem in ('approach-endpoint-ik', 'approach-endpoint', 'contact-endpoint-ik', 'contact-endpoint', 'detach-endpoint', 'approach-line'):
        if name == stem:
            return 'screen.'+stem.replace('-', '_'), None, False
    if name.startswith('release-region-'):
        m = re.match(r'release-region-([a-z-]+?)-(.*?)-(\d+)(-edge\d+)?$', name)
        kind = m.group(1) if m else 'other'
        return 'chain.release_region', (f"{m.group(2)} point {m.group(3)} {kind}" if m else name), False
    if name.startswith('detach-transfer'):
        m = re.match(r'detach-transfer-region-(\d+)', name)
        return 'chain.detach_transfer', (f'point {m.group(1)}' if m else name), sent
    if name.startswith('detach-'):
        prof = name[len('detach-'):]
        prof = re.split(r'-(?:end-precheck|pilz|sent|native|probe)', prof)[0]
        return 'chain.detach', prof, sent
    for seg in ('approach', 'contact', 'return_empty', 'withdraw', 'transfer'):
        if name == seg or name.startswith(seg+'-'):
            return 'chain.'+seg, None, sent
    if name.startswith('scene-upload') or name.startswith('layout-') or name.startswith('release-'):
        return 'prep.'+name.split('-')[0], None, False
    if 'record' in name:
        return 'record_only', None, sent
    return 'other', None, sent


def native_categories(event_native, handled_wall, elapsed):
    """Seconds per category of one request from the worker's native_timing (None without it)."""
    if not isinstance(event_native, dict):
        return None
    seg = {k: float(v.get('seconds', 0.)) for k, v in (event_native.get('segments') or {}).items()}
    top = {k: v for k, v in seg.items() if not k.startswith(NESTED_PREFIXES)}
    cat = dict(fixed=0., collision=0., solve=0., native_other=0.)
    for k, v in top.items():
        cat['fixed' if k in FIXED_SEGMENTS else 'collision' if k in COLLISION_SEGMENTS else 'solve' if k in SOLVE_SEGMENTS else 'native_other'] += v
    handled = event_native.get('handled_s') or handled_wall or 0.
    total = sum(cat.values())
    if handled and total > handled > 0:  # sc_validate_group: sub-requests in parallel threads, scale to the wall
        cat = {k: v*handled/total for k, v in cat.items()}
    else:
        cat['fixed'] += max(0., handled-total)  # entry, copies and checks outside every span
    parse = event_native.get('request_parse_s') or 0.
    cat['fixed'] += parse
    if elapsed is not None and handled:
        cat['transport'] = max(0., elapsed-handled-parse)
    detail = {k: v for k, v in seg.items() if k.startswith(NESTED_PREFIXES) or k in FIXED_SEGMENTS}
    return cat, detail, seg


def record_categories(result, elapsed):
    """Approximate categories from the record alone (no native_timing): fixed = workspace allocation + scene import +
    transport; collision = broad + narrow + legacy + audit constraints; solve = mtc plan; the rest native_other."""
    wall = result.get('request_wall_s') or 0.
    clr = result.get('clearance') or {}
    ws = clr.get('workspace') or {}
    alloc = ((clr.get('profile') or {}).get('workspace_allocation_s')) or 0.
    coll = sum((p.get('broad_phase_s') or 0.)+(p.get('narrow_s') or 0.)+(p.get('transform_aabb_update_s') or 0.)
               for p in (ws.get('phases') or {}).values())
    coll += (result.get('legacy_intersection_s') or 0.)+((clr.get('sent_path_audit') or {}).get('constraint_s') or 0.)
    solve = result.get('mtc_plan_s') or 0.
    fixed = alloc+(result.get('scene_import_s') or 0.)
    other = max(0., wall-fixed-coll-solve)
    cat = dict(fixed=fixed, collision=coll, solve=solve, native_other=other)
    if elapsed is not None and wall:
        cat['transport'] = max(0., elapsed-wall)
    return cat


def request_fields(result):
    clr = result.get('clearance') or {}
    ws = clr.get('workspace') or {}
    phases = ws.get('phases') or {}
    return dict(eligible_pairs=ws.get('eligible_pairs'), pair_cache=ws.get('pair_cache'), pair_filter_s=ws.get('pair_filter_s'),
                prepare_s=ws.get('prepare_s'), workspace_allocation_s=(clr.get('profile') or {}).get('workspace_allocation_s'),
                phases={k: dict(broad_phase_s=v.get('broad_phase_s'), narrow_s=v.get('narrow_s'), narrow_calls=v.get('narrow_calls'),
                                proxy_sphere_cleared=v.get('proxy_sphere_cleared'), queries=v.get('queries')) for k, v in phases.items()},
                constraint_s=(clr.get('sent_path_audit') or {}).get('constraint_s'), mtc_plan_s=result.get('mtc_plan_s'),
                scene_import_s=result.get('scene_import_s'), legacy_intersection_s=result.get('legacy_intersection_s'))


def breakdown(folder):
    folder = Path(folder).resolve()
    files = [p for p in folder.rglob('*') if p.is_file()]
    timing = load(folder/'timing-events.json')
    events = (timing or {}).get('events') or []
    if timing:
        t0, source = float(timing['planning_started_monotonic_s']), 'TIMING_EVENTS'
        t_end_plan = t0+float(timing['planning_s'])
    else:
        t0, source = min(p.stat().st_mtime for p in files), 'FILE_MTIMES_ASYNC_WRITES_0P1_0P3_S'
        t_end_plan = None
    mtime = lambda p: (p.stat().st_mtime-t0) if not timing else None
    # File modification times on the monotonic clock: offset = wall - monotonic, from the request events (each
    # event's end vs. its record file's final write; the median, never below the earliest).
    offset = None
    by_key = {}
    for e in events:
        if e.get('name') == 'native.request' and e.get('start_monotonic_s') is not None:
            by_key.setdefault((e.get('folder'), e.get('record')), []).append(e)
    native_files = [p for p in files if p.name.endswith(NATIVE_SUFFIX)]
    if timing:
        deltas = []
        for p in native_files:
            for e in by_key.get((p.parent.name, p.name[:-len(NATIVE_SUFFIX)]), []):
                deltas.append(p.stat().st_mtime-(e['start_monotonic_s']+e['duration_s']))
        offset = quantile(deltas, 0.1) if deltas else None
    def at(p):
        """Seconds since the planning start at which file p was last written."""
        if timing and offset is not None:
            return p.stat().st_mtime-offset-t0
        return p.stat().st_mtime-t0 if not timing else None

    requests = []
    for p in native_files:
        d = load(p)
        if not isinstance(d, dict):
            continue
        name = p.name[:-len(NATIVE_SUFFIX)]
        result = d.get('result') if isinstance(d.get('result'), dict) else {}
        req = d.get('request') or {}
        seg, branch, sent = classify(name)
        rel = p.parent.relative_to(folder).as_posix()
        m = re.search(r'-(\d+)$', p.parent.name)
        candidate = int(m.group(1)) if (m and rel != '.') else None
        elapsed = d.get('elapsed_s')
        ev = None
        cands = by_key.get((p.parent.name, name)) or by_key.get((p.parent.name, d.get('group')), [])
        if cands:
            rid = result.get('request_id')
            ev = next((e for e in cands if rid and e.get('request_id') == rid), cands[-1])
        if ev is not None:
            start, end, tsrc = ev['start_monotonic_s']-t0, ev['start_monotonic_s']-t0+ev['duration_s'], 'EVENT'
        else:
            end = at(p)
            start, tsrc = (end-(elapsed or 0.)) if end is not None else None, 'MTIME'
        nc = native_categories(ev.get('native') if ev else None, result.get('request_wall_s'), elapsed) if ev else None
        cat, detail, segs = (nc if nc else (record_categories(result, elapsed), None, None))
        requests.append(dict(file=f'{rel}/{p.name}', folder=rel, candidate=candidate, name=name, segment=seg, branch=branch,
                             sent_audit=sent, op=req.get('op'), stage=req.get('stage'), status=d.get('status'),
                             result_status=result.get('status'), start_s=start, end_s=end, time_source=tsrc,
                             elapsed_s=elapsed, request_wall_s=result.get('request_wall_s'),
                             transport_and_worker_s=result.get('transport_and_worker_s'), group=d.get('group'),
                             categories=cat, category_source='NATIVE_TIMING' if nc else 'RECORD_FIELDS',
                             native_detail=detail, native_segments=segs, _event=ev, **request_fields(result)))
    if timing:
        # Requests with no record file of their own (2026-12-18 fix): a record written again under the same name
        # (a candidate's second IK branch, alt1, rewrites alt0's files), scene uploads, and native calls that write no
        # record. Each such native.request event still has its own times and the worker's native_timing; without this
        # their time counted as Python scheduling (06e49d08 carton 2: 41 s reported, 11 s with no request in flight).
        matched = {id(r.pop('_event')) for r in requests if r.get('_event') is not None}
        for e in events:
            if e.get('name') != 'native.request' or e.get('start_monotonic_s') is None or id(e) in matched:
                continue
            nc = native_categories(e.get('native'), e.get('request_wall_s'), e.get('duration_s'))
            cat = nc[0] if nc else dict(native_other=float(e.get('duration_s') or 0.))
            rec = str(e.get('record') or '')
            seg, branch, sent = classify(rec)
            requests.append(dict(file=None, folder=e.get('folder'), candidate=None, name=rec, segment=seg, branch=branch,
                                 sent_audit=sent, op=e.get('op'), stage=e.get('stage'), status=e.get('status'), result_status=None,
                                 start_s=e['start_monotonic_s']-t0, end_s=e['start_monotonic_s']-t0+e['duration_s'],
                                 time_source='EVENT_WITHOUT_RECORD', elapsed_s=e.get('duration_s'),
                                 request_wall_s=e.get('request_wall_s'), transport_and_worker_s=e.get('transport_and_worker_s'),
                                 group=None, categories=cat, category_source='NATIVE_TIMING' if nc else 'EVENT_DURATION',
                                 native_detail=nc[1] if nc else None, native_segments=nc[2] if nc else None, **request_fields({})))
    for r in requests:
        r.pop('_event', None)
    requests.sort(key=lambda r: (r['start_s'] if r['start_s'] is not None else 1e9))

    # Phase boundaries per target attempt (target folder prefix = the box id, other-face-* subfolders).
    def first(pattern):
        hits = sorted((at(p), p) for p in files if re.fullmatch(pattern, p.name) and at(p) is not None)
        return hits
    cand_files = first(r'.*-candidates\.json')
    attempts = []
    span_events = [e for e in events if e.get('start_monotonic_s') is not None and e.get('name') != 'native.request']
    def spans(name):
        return [(e['start_monotonic_s']-t0, e['start_monotonic_s']-t0+e['duration_s'], e) for e in span_events if e.get('name') == name]
    for k, (t_cand, p) in enumerate(cand_files):
        box = p.name[:-len('-candidates.json')]
        base = p.parent
        screen_files = sorted(at(q) for q in base.iterdir() if q.is_file() and at(q) is not None and at(q) >= t_cand-1e-6 and
                              (q.name == box+'-top-grip-screening.json' or q.name == 'candidate-priority.json'))
        lazy = load(base/(box+'-top-grip-screening.json'))
        rest = base/(box+'-payload-rest-check.json')
        attempts.append(dict(target=box, folder=base.relative_to(folder).as_posix(), candidates_written_s=t_cand,
                             rest_check_written_s=at(rest) if rest.exists() else None,
                             screen_written_s=screen_files[0] if screen_files else None,
                             screen_decided_after_s=(lazy or {}).get('decided_after_s'),
                             candidates=len(load(p) or []) if isinstance(load(p), list) else None))
    gen = spans('search.contact_candidates'); rest_sp = spans('search.payload_rest_check'); scr = spans('search.screen_candidate')
    plan_file = folder/'complete-plan.json'
    t_plan = at(plan_file) if plan_file.exists() else None
    if timing:
        reg = spans('plan_cycle.binding')
        t_plan_ready = reg[0][0] if reg else (t_end_plan-t0)
    else:
        t_plan_ready = t_plan
    if timing:
        end_all = t_end_plan-t0
    else:  # the plan record, else the failure record, else the last file (later files belong to record-only work)
        fails = [at(folder/n) for n in ('planning-failures.json', 'skipped-target-failures.json') if (folder/n).exists()]
        end_all = t_plan if t_plan is not None else (max(fails) if fails else max(at(p) for p in files))
    phases = []
    prev_end = 0.
    for k, a in enumerate(attempts):
        gstart = rest_sp[k][0] if k < len(rest_sp) else (a['rest_check_written_s'] if a['rest_check_written_s'] is not None else a['candidates_written_s'])
        gend = gen[k][1] if k < len(gen) else a['candidates_written_s']
        sstart = min((s for s, _, _ in scr if s >= gend-1e-3), default=gend)
        send = a['screen_written_s'] if a['screen_written_s'] is not None else sstart
        nxt = (rest_sp[k+1][0] if k+1 < len(rest_sp) else attempts[k+1]['rest_check_written_s'] or attempts[k+1]['candidates_written_s']) if k+1 < len(attempts) else (t_plan_ready if t_plan_ready is not None else end_all)
        phases += [dict(phase='preparation' if k == 0 else 'between_targets', target=a['target'], start_s=prev_end, end_s=gstart),
                   dict(phase='candidate_generation', target=a['target'], start_s=gstart, end_s=gend),
                   dict(phase='endpoint_screen', target=a['target'], start_s=gend, end_s=send,
                        decided_after_screen_start_s=a['screen_decided_after_s']),
                   dict(phase='candidate_chain', target=a['target'], start_s=send, end_s=nxt)]
        prev_end = nxt
    if t_plan_ready is not None:
        phases.append(dict(phase='plan_ready_registration', start_s=prev_end, end_s=end_all))
    for ph in phases:
        ph['duration_s'] = (ph['end_s']-ph['start_s']) if ph['end_s'] is not None and ph['start_s'] is not None else None

    # Wall-clock share: sweep over request intervals inside [0, end_all].
    share = dict(fixed=0., collision=0., solve=0., native_other=0., transport=0., python_scheduling=0.)
    marks = []
    for r in requests:
        if r['start_s'] is None or r['end_s'] is None:
            continue
        s, e = max(0., r['start_s']), min(end_all, r['end_s'])
        if e <= s:
            continue
        c = r['categories']; tot = sum(c.values()) or 1.
        marks.append((s, 1, r, {k: v/tot for k, v in c.items()})); marks.append((e, -1, r, None))
    marks.sort(key=lambda x: (x[0], x[1]))
    live = {}; t = 0.
    for x, kind, r, w in marks:
        dt = x-t
        if dt > 0:
            if live:
                for frac in live.values():
                    for k, v in frac.items():
                        share[k] = share.get(k, 0.)+dt*v/len(live)
            else:
                share['python_scheduling'] += dt
        t = x
        if kind == 1:
            live[id(r)] = w
        else:
            live.pop(id(r), None)
    if end_all > t:
        share['python_scheduling'] += end_all-t

    # Request counts per candidate / segment / branch, and per class statistics.
    counts = {}
    for r in requests:
        key = (str(r['candidate']), r['segment'], r['branch'] or '')
        counts[key] = counts.get(key, 0)+1
    classes = {}
    for r in requests:
        cls = r['segment']+(' [sent audit]' if r['sent_audit'] else '')
        c = classes.setdefault(cls, dict(count=0, elapsed_s=[], request_wall_s=[], transport_and_worker_s=[], pair_filter_s=[],
                                         prepare_s=[], workspace_allocation_s=[], pair_cache={}, eligible_pairs=[], broad_phase_s=[],
                                         narrow_s=[], proxy_sphere_cleared=[], constraint_s=[], fixed_s=[], collision_s=[], solve_s=[]))
        c['count'] += 1
        for k in ('elapsed_s', 'request_wall_s', 'transport_and_worker_s', 'pair_filter_s', 'prepare_s', 'workspace_allocation_s', 'eligible_pairs', 'constraint_s'):
            if r.get(k) is not None:
                c[k].append(r[k])
        if r['pair_cache']:
            c['pair_cache'][r['pair_cache']] = c['pair_cache'].get(r['pair_cache'], 0)+1
        c['broad_phase_s'].append(sum((v.get('broad_phase_s') or 0.) for v in r['phases'].values()))
        c['narrow_s'].append(sum((v.get('narrow_s') or 0.) for v in r['phases'].values()))
        c['proxy_sphere_cleared'].append(sum((v.get('proxy_sphere_cleared') or 0) for v in r['phases'].values()))
        c['fixed_s'].append(r['categories'].get('fixed', 0.)+r['categories'].get('transport', 0.))
        c['collision_s'].append(r['categories'].get('collision', 0.)); c['solve_s'].append(r['categories'].get('solve', 0.))
    summary = {}
    for cls, c in classes.items():
        row = dict(count=c['count'], pair_cache=c['pair_cache'])
        for k in ('elapsed_s', 'request_wall_s', 'transport_and_worker_s', 'pair_filter_s', 'prepare_s', 'workspace_allocation_s', 'broad_phase_s',
                  'narrow_s', 'constraint_s', 'fixed_s', 'collision_s', 'solve_s', 'proxy_sphere_cleared', 'eligible_pairs'):
            v = c[k]
            row[k] = dict(sum=sum(v), p50=quantile(v, .5), p95=quantile(v, .95), max=max(v)) if v else None
        summary[cls] = row
    # Native segment totals (with native_timing).
    seg_tot = {}
    for r in requests:
        for k, v in (r.get('native_segments') or {}).items():
            seg_tot[k] = seg_tot.get(k, 0.)+v
    disk = dict(files=len(files), bytes=sum(p.stat().st_size for p in files),
                json_bytes=sum(p.stat().st_size for p in files if p.suffix == '.json'),
                npy_bytes=sum(p.stat().st_size for p in files if p.suffix == '.npy'),
                native_record_bytes=sum(p.stat().st_size for p in native_files))
    writes = [e for e in events if e.get('name') in ('disk.write', 'json.dumps')]
    disk['timed_writes'] = dict(count=sum(1 for e in writes if e['name'] == 'disk.write'),
                                write_s=sum(e.get('duration_s', 0.) for e in writes if e['name'] == 'disk.write'),
                                dumps_s=sum(e.get('duration_s', 0.) for e in writes if e['name'] == 'json.dumps'))
    plan = load(plan_file) if plan_file.exists() else None
    outcome = 'PLAN_READY' if plan else ('NO_PLAN' if (folder/'planning-failures.json').exists() else 'UNKNOWN')
    chosen = None
    if plan:
        chosen = (plan.get('candidate') or {}).get('index') if isinstance(plan.get('candidate'), dict) else plan.get('candidate_index')
    return dict(schema='eco65_planning_breakdown_v1', folder=str(folder), time_source=source, outcome=outcome, chosen_candidate=chosen,
                planning_s=(timing or {}).get('planning_s'), window_s=end_all, plan_ready_s=t_plan_ready, phases=phases,
                attempts=attempts, wall_share_s=share, request_count=len(requests),
                requests_per_candidate_segment_branch=[dict(candidate=k[0], segment=k[1], branch=k[2] or None, requests=v) for k, v in sorted(counts.items())],
                request_classes=summary, native_segment_totals_s=seg_tot, disk=disk,
                requests=requests if ARGS.requests else None,
                note=('Times from timing-events.json (monotonic, exact request starts).' if timing else
                      'Times from record modification times (records are written asynchronously: 0.1-0.3 s error).'))


def text(b):
    out = [f"{b['folder']}  [{b['outcome']}, {b['time_source']}]  planning_s={b['planning_s']}  window={b['window_s']:.2f}s  requests={b['request_count']}"]
    for ph in b['phases']:
        d = ph['duration_s']
        out.append(f"  {ph['phase']:<24} {ph.get('target','')[-12:]:>12} {ph['start_s']:7.2f} -> {ph['end_s']:7.2f}  {d:6.2f} s"
                   + (f"  (decided {ph['decided_after_screen_start_s']:.2f} s after screen start)" if ph.get('decided_after_screen_start_s') else ''))
    s = b['wall_share_s']; tot = sum(s.values()) or 1.
    out.append('  wall share: '+', '.join(f"{k} {v:.2f}s ({100*v/tot:.0f}%)" for k, v in s.items()))
    out.append(f"  disk: {b['disk']['bytes']/1e6:.1f} MB in {b['disk']['files']} files (native records {b['disk']['native_record_bytes']/1e6:.1f} MB)")
    for cls, r in sorted(b['request_classes'].items(), key=lambda x: -(x[1]['elapsed_s'] or {}).get('sum', 0)):
        e = r['elapsed_s'] or {}; w = r['request_wall_s'] or {}; pf = r['pair_filter_s'] or {}
        out.append(f"    {cls:<34} n={r['count']:4d} elapsed sum {e.get('sum',0):6.2f} p50 {e.get('p50') or 0:5.3f}  wall p50 {w.get('p50') or 0:5.3f}"
                   f"  pair_filter p50 {pf.get('p50') or 0:5.3f}  cache {r['pair_cache']}")
    return '\n'.join(out)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('folders', nargs='+')
    ap.add_argument('--json', help='write the breakdowns (a list) to this file')
    ap.add_argument('--requests', action='store_true', help='include every request in the JSON')
    ap.add_argument('--text', action='store_true')
    ARGS = ap.parse_args()
    results = [breakdown(f) for f in ARGS.folders]
    if ARGS.json:
        Path(ARGS.json).write_text(json.dumps(results, indent=1, ensure_ascii=False, default=str))
    if ARGS.text or not ARGS.json:
        for b in results:
            print(text(b))
