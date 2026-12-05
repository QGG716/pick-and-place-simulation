"""Round 2 section 4 step 1 input: where the search wall time of each 0a record goes on its critical chain
(planning thread -> screening lane -> winning candidate lane -> planning thread), split into native work
inside the worker (handled_s), client/IPC overhead of those requests, and Python between requests.
Reads the timing-replay.json of every record of a 0a run (ECO65_TIMING=1)."""
import argparse, collections, json, statistics as st
from pathlib import Path


def union(intervals):
    total = 0.; end = None; start = None
    for a, b in sorted(intervals):
        if end is None or a > end:
            if end is not None:
                total += end - start
            start, end = a, b
        else:
            end = max(end, b)
    if end is not None:
        total += end - start
    return total


def clip(a, b, lo, hi):
    return max(a, lo), min(b, hi)


def analyse(path):
    ev = [e for e in json.loads(path.read_text())['events'] if e.get('start_monotonic_s') is not None and e.get('duration_s') is not None]
    for e in ev:
        e['end'] = e['start_monotonic_s'] + e['duration_s']
    by = collections.defaultdict(list)
    for e in ev:
        by[e.get('thread')].append(e)
    planning = next(t for t in by if t and t.startswith('planning-task'))
    pre = [e for e in by[planning] if e['name'] == 'plan_cycle.pre.layout_start_check']
    t0 = pre[0]['end'] if pre else min(e['start_monotonic_s'] for e in by[planning])
    registers = [e for e in by[planning] if e['name'] == 'plan_cycle.register']
    t_reg = min(e['start_monotonic_s'] for e in registers)
    lanes = [e for e in ev if e['name'] == 'lane.plan_candidate']
    win = max(lanes, key=lambda e: e['end']) if lanes else None   # the lane whose plan was accepted ends last
    screens = [e for e in ev if e['name'] == 'search.screen_candidate']
    out = dict(record=path.parent.name, search_s=t_reg - t0)

    def part(thread, lo, hi, label, helpers=()):
        # helpers: threads the lane waits for (release region screening workers, candidate chains)
        reqs = [e for t in (thread, *helpers) for e in by[t] if e['name'] == 'native.request' and e['end'] > lo and e['start_monotonic_s'] < hi]
        inflight = union([clip(e['start_monotonic_s'], e['end'], lo, hi) for e in reqs])
        handled = sum(min((e.get('native') or {}).get('handled_s') or 0., e['duration_s']) for e in reqs)
        # wall share of native work: in-flight union scaled by handled/duration (parallel requests overlap)
        dur = sum(e['duration_s'] for e in reqs) or 1.
        handled = inflight * handled / dur
        out[label + '_wall_s'] = hi - lo
        out[label + '_native_handled_s'] = handled
        out[label + '_ipc_overhead_s'] = max(0., inflight - handled)
        out[label + '_python_s'] = max(0., hi - lo - inflight)
        out[label + '_requests'] = len(reqs)
        names = collections.Counter()
        for e in by[thread]:
            if e['name'] not in ('native.request', 'json.dumps', 'disk.write') and e['end'] > lo and e['start_monotonic_s'] < hi:
                a, b = clip(e['start_monotonic_s'], e['end'], lo, hi); names[e['name']] += b - a
        out[label + '_spans'] = dict(names.most_common(8))
    cc = [e for e in by[planning] if e['name'] == 'search.contact_candidates']
    if cc:
        part(planning, t0, cc[0]['end'], 'candidates')
    if screens:
        s = min(screens, key=lambda e: e['start_monotonic_s'])
        part(s['thread'], s['start_monotonic_s'], s['end'], 'screen')
    if win is not None:
        suffix = win['thread'].rsplit('-', 1)[-1]
        helpers = [t for t in by if t and (t.startswith('release-region') or t == 'candidate-chain_' + suffix)]
        part(win['thread'], win['start_monotonic_s'], win['end'], 'lane', helpers)
        part(planning, win['end'], t_reg, 'verify')
        out['handoff_s'] = out['search_s'] - sum(out.get(k + '_wall_s', 0.) for k in ('candidates', 'screen', 'lane', 'verify'))
    out['region_threads'] = sorted({e['thread'] for e in ev if e['name'] == 'search.release_region_point'})
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('--output', required=True)
    a = ap.parse_args()
    rows = [analyse(p) for p in sorted(Path(a.run).glob('rep1/*/timing-replay.json'))]
    keys = [k for k in rows[0] if k.endswith('_s') and not k.endswith('_spans')]
    summary = {k: dict(median=round(st.median(r.get(k, 0.) for r in rows), 3), mean=round(st.mean(r.get(k, 0.) for r in rows), 3))
               for k in keys}
    Path(a.output).write_text(json.dumps(dict(schema='eco65_round2_critical_path_v1', run=a.run, summary=summary, rows=rows),
                                         indent=1, ensure_ascii=False))
    for k, v in summary.items():
        print(f'{k:32s} median {v["median"]:7.3f}  mean {v["mean"]:7.3f}')


if __name__ == '__main__':
    main()
