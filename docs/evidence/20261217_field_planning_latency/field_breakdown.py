"""Read-only audit of the linked revision and the three latest jobs at the time of the question."""
import argparse
import hashlib
import json
import statistics
from collections import Counter
from pathlib import Path

JOBS = [('86fb39c', '8fc154b3'), ('3dd040c', '89134528'),
        ('3dd040c-gate80', '75f00297'), ('3dd040c-gate80', 'ccd5557e')]
SCREEN = ('loaded-release-', 'approach-endpoint-', 'contact-endpoint-', 'detach-endpoint-',
          'approach-line-', 'approach-vias-')


def read(path):
    return json.loads(path.read_text())


def events(path):
    return [json.loads(line) for line in (path/'events.jsonl').read_text().splitlines()]


def one(folder, pattern):
    (result,) = folder.glob(pattern)
    return result


def pair_stats(folder, start):
    # Only actual deadline-bound native call records, not summary copies,
    # retries without metadata or post-ready diagnostic workers at task root.
    lengths, per_worker = {}, {}
    unique_ids = set()
    cache = Counter()
    total, primary, bounds = 0, [], []
    for path in sorted(folder.glob('*-carton-*/*-native.json')):
        data = read(path)
        req = data.get('request', {})
        if not data.get('planning_deadline') or 'elapsed_s' not in data or 'allowed_pairs' not in req:
            continue
        assert data['status'] == 'REPLIED'
        result = data['result']
        key = result['request_id']
        if key in unique_ids:
            raise ValueError(('duplicate request', path, key))
        unique_ids.add(key)
        cache[result.get('clearance', {}).get('workspace', {}).get('pair_cache')] += 1
        raw = json.dumps(req['allowed_pairs'], separators=(',', ':')).encode()
        total += len(raw)
        digest = hashlib.sha256(raw).digest()
        lengths[digest] = len(raw)
        worker = key.rsplit('-', 1)[0]
        per_worker[worker, digest] = len(raw)
        # deadline_native_call stores min(120, deadline - started + 10).
        if path.name.startswith(SCREEN) and data['ipc_timeout_s'] < 120:
            t = data['planning_deadline']['absolute_monotonic_s'] + 10 - data['ipc_timeout_s'] - start
            bounds.append((t, t + data['elapsed_s']))
            if path.name == 'loaded-release-native.json':
                primary.append(t)
    return dict(requests=len(unique_ids), distinct_lists=len(lengths), compact_bytes=total,
                distinct_bytes=sum(lengths.values()), per_worker_lists=len(per_worker),
                per_worker_bytes=sum(per_worker.values()), pair_cache=dict(cache),
                loaded_release_checks=len(primary), first_screen_s=min(primary),
                last_screen_reply_s=max(t1 for _, t1 in bounds))


def prefix_check(folder, candidates):
    # Counterfactual on recorded results. Preserve generation order and both
    # orientations for the chosen position. Never infer feasibility from IK alone.
    cap = read(one(folder, '*-top-placement-cap.json'))
    assert cap['max_placements'] == 1
    positions = [tuple(round(row[i][3], 6) for i in range(3))
                 for row in (c['tcp_pose'] for c in candidates)]
    clear = set(cap['clear'])
    first = min(clear or cap['screened'])
    same = [i for i, xyz in enumerate(positions) if xyz == positions[first]]
    remaining = [i for i in cap['screened'] if i in same]
    assert remaining == cap['kept']
    n = max(same)+1 if clear else len(candidates)
    assert all(i < n for i in remaining)
    checks = {}
    for label in ('approach-line-', 'approach-vias-'):
        records = list(folder.glob('*-carton-*/' + label + '*native.json'))
        checks[label.rstrip('-')] = dict(all=len(records), kept=sum(
            int(x.parent.name.rsplit('-', 1)[1]) in remaining for x in records))
    return dict(clear=len(clear), kept=remaining, ordered_prefix=n, omitted=len(candidates)-n,
                approach_records=checks,
                check='same kept indices on saved outcomes only')


def planned(folder):
    ev = events(folder)
    obs, = [x for x in ev if x['kind'] == 'standing_observation']
    done, = [x for x in ev if x['kind'] == 'planning']
    sec = done['duration_s']
    start = done['host_monotonic_s']-sec
    plan = read(folder/'complete-plan.json')['plan']
    hist = read(one(folder, '*-inherited.json'))
    candidates = read(one(folder, '*-candidates.json'))
    winner = plan['candidate_index']
    top = candidates[winner]['contact_search'].get('top_contact', {}).get('grip') == 'TOP_FACE'
    stats = pair_stats(folder, start)
    assert stats['loaded_release_checks'] == len(candidates)
    # mtime is only a cross-check. It can lag the end of the native work because
    # the writer is asynchronous. Never use it for the total planning duration.
    priority_s = (folder/'candidate-priority.json').stat().st_mtime - done['host_utc_ns']/1e9 + sec
    assert 0 < stats['first_screen_s'] < stats['last_screen_reply_s'] < sec
    logs = [read(path) for path in folder.glob('*-carton-*/release-region-*.json')
            if not path.name.endswith('-native.json')]
    region, = [log for log in logs if 'chosen' in log]
    audits = {}
    for path in folder.glob('*-carton-*/*-sent-check.json'):
        check = read(path)
        audits[path.name.removesuffix('-sent-check.json')] = dict(
            wall_s=check['wall_s'], checked_states=check['sent_path_audit']['checked_states'])
    return dict(grip='top' if top else 'front', planning_s=sec, observation_build_s=obs['build_s'],
                forced=obs['forced'], resident=read(folder/'planning-task-lifecycle.json')['resident_pool_at_start'],
                available=hist['available'], history_matches=len(hist['matched']),
                matched_candidate_indices=[m['nearest_candidate'] for m in hist['matched']],
                candidates=len(candidates), winner=winner, prefix=prefix_check(folder, candidates)
                if list(folder.glob('*-top-placement-cap.json')) else None,
                before_screen_s=stats['first_screen_s'],
                screen_span_s=stats['last_screen_reply_s']-stats['first_screen_s'],
                after_screen_s=sec-stats['last_screen_reply_s'], priority_file_s_approx=priority_s,
                native=stats, release_cache_snapshot=plan['release_side_cache']['counts'],
                region=dict(profile=region['profile'], wall_s=region['wall_s'],
                            checked=len(region['screened']), chosen=region['chosen']['point'],
                            inherited=region.get('inherited_points_first', []),
                            outcomes=[(x.get('reason') or x['result']).split(':')[0] for x in region['screened']]),
                audits=audits)


def collect(base, tree, job):
    root = base/('20261217-'+tree)/'outputs/single_carton'
    folder = one(root/'jobs', job+'*')
    job_data = read(folder/'job.json')
    ev = events(folder)
    result = dict(tree=tree, job=job, end=ev[-1]['reason'], rounds=[], preplans=[])
    for r in job_data['rounds']:
        i = r['round']
        timeline = {x['kind']: x['host_monotonic_s'] for x in ev if x.get('round') == i}
        row = dict(round=i, queue=r.get('batch_queue'), task=r.get('task_id','')[:8],
                   status=r.get('planning', 'NO_PLAN_REQUEST'))
        if row['status'] == 'PLAN_READY':
            assert r['plan_source'] == 'BATCH_HEAD'
            row.update(planned(root/r['task_id']))
        end = timeline.get('round_plan_ready', timeline.get('round_planning_failed'))
        if end:
            row['observed_to_result_s'] = end - timeline['round_observed']
        result['rounds'].append(row)
    for x in ev:
        if x['kind'] == 'batch_preplan_finished':
            result['preplans'].append({key:x[key] for key in ('batch','planned','preplan_s','deadline_s','error')})
        if x['kind'] == 'direct_next_not_taken':
            result['preplans'][-1]['release_wait_s'] = x['decision']['waited_s']
    return result


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('field', type=Path, nargs='?', default=Path.home()/'eco65-field')
    args = ap.parse_args()
    data = [collect(args.field, *job) for job in JOBS]
    rows = [row for job in data[1:] for row in job['rounds'] if row['status']=='PLAN_READY']
    summary = {}
    for grip in ('front', 'top', 'both'):
        group = [r for r in rows if grip in ('both',r['grip'])]
        summary[grip] = dict(n=len(group), median_s=statistics.median(r['planning_s'] for r in group),
            candidates=sum(r['candidates'] for r in group),
            prefix_count=sum(r['prefix']['ordered_prefix'] if r['prefix'] else r['candidates'] for r in group),
            history_hit=sum(bool(r['history_matches']) for r in group))
    print(json.dumps(dict(recent=summary, jobs=data), indent=2, ensure_ascii=False))
