"""2026-12-07 detach_profile_switch k=1 report (read only).

0a: per record entry -> PLAN_READY, release grid wall per profile, the first OUTWARD point's rejection class,
chosen profile/point, plan identity to the base; paired difference on records whose decision is unchanged (drift).
0f: per frame batch size and stop, per carton planned / profile / point / planning_s for reference and runs.
Usage: report_k1.py --queue Q --runs 0a-k1 0a-k5 --f-runs 0f-k1 0f-k5 --f-base C/0f-base --output out.json
"""
import argparse, glob, json, math, os, statistics as st


def own(row, box):
    reason = str(row.get('reason') or '')
    if row.get('result') != 'REJECTED' or not reason.startswith('TRANSFER_LINE:'):
        return False
    try:
        pair = json.loads(reason.split(':', 1)[1]).get('pair') or []
    except ValueError:
        return False
    # support_front_policy splits the own support into <id>_top / <id>_body (stack_support.SUPPORT_FRONT_PART_SUFFIXES);
    # both parts are still the box's own support (pointed out by the support_front_pull session 2026-12-07).
    def o(x):
        if not isinstance(x, str) or not x.startswith('rgbd_resting_support_'):
            return False
        for s in ('_top', '_body'):
            if x.endswith(s) and x[:-len(s)].endswith('_for_' + str(box)):
                return True
        return x.endswith('_for_' + str(box))
    return len(pair) == 2 and ((pair[0] == box and o(pair[1])) or (pair[1] == box and o(pair[0])))


def first_class(row, box):
    if row.get('result') != 'REJECTED':
        return 'PASS'
    if own(row, box):
        return 'OWN_SUPPORT'
    r = str(row.get('reason'))
    if r.startswith('TRANSFER_LINE:'):
        pair = json.loads(r.split(':', 1)[1]).get('pair') or []
        return 'LINE:' + ','.join(x for x in pair if x != box)
    return r[:60]


def region(sub):
    """Release grid per profile in one candidate directory."""
    out = {}
    for p in ('outward', 'outward_100mm'):
        f = f'{sub}/release-region-{p}.json'
        if not os.path.exists(f):
            continue
        d = json.load(open(f))
        rows = d.get('screened', [])
        box = os.path.basename(sub.rstrip('/'))
        box = box[:box.rfind('-')]          # <uuid>-carton-N-<candidate> -> <uuid>-carton-N
        chosen = [(r['order'], r['point']) for r in rows if str(r.get('result', '')).startswith('CHOSEN')]
        out[p] = dict(screened=len(rows), first=first_class(rows[0], box) if rows else None,
                      own=sum(own(r, box) for r in rows), result=d.get('result', 'CHOSEN' if chosen else None),
                      chosen=chosen[0] if chosen else None, wall_s=round(d.get('wall_s', 0.0), 3))
    return out


def candidates(record_dir):
    """Candidate directories that reached the release grid, in name order."""
    return {os.path.basename(s.rstrip('/')): region(s) for s in sorted(glob.glob(record_dir + '/*/'))
            if glob.glob(s + 'release-region-outward*.json') and 'release-region' not in s}


def pr(v):
    return None if v is None else round(v, 3)


def stats(v):
    v = sorted(x for x in v if x is not None)
    if not v:
        return None
    return dict(n=len(v), median=round(st.median(v), 3), p95=round(v[min(len(v) - 1, math.ceil(.95 * len(v)) - 1)], 3),
                mean=round(st.mean(v), 3))


def entry(summary, rec):
    s = json.load(open(summary))['per_record'].get(rec)
    return s and s.get('median')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--queue', required=True)
    ap.add_argument('--base', default='0a-base')
    ap.add_argument('--runs', nargs='*', default=[])
    ap.add_argument('--f-runs', nargs='*', default=[])
    ap.add_argument('--f-base', default=None)
    ap.add_argument('--output', required=True)
    ap.add_argument('--exclude', nargs='*', default=[], help='records left out of the paired drift statistics (interference)')
    a = ap.parse_args()
    Q = a.queue
    out = dict(schema='eco65_detach_switch_k1_report_v1', queue=Q, a={}, f={})
    runs = [a.base] + a.runs
    recs = sorted(os.listdir(f'{Q}/{a.base}/rep1')) if os.path.isdir(f'{Q}/{a.base}/rep1') else []
    recs = [r for r in recs if os.path.isdir(f'{Q}/{a.base}/rep1/{r}')]
    identical = {r: {x['record']: bool(x.get('identical_to')) for x in json.load(open(f'{Q}/{r}-vs-base.json'))['rows']}
                 for r in a.runs if os.path.exists(f'{Q}/{r}-vs-base.json')}
    rows = []
    for rec in recs:
        row = dict(record=rec)
        for r in runs:
            d = f'{Q}/{r}/rep1/{rec}'
            if not os.path.isdir(d):
                continue
            row[r] = dict(entry_to_plan_ready_s=pr(entry(f'{Q}/{r}-summary.json', rec)) if os.path.exists(f'{Q}/{r}-summary.json') else None,
                          candidates=candidates(d), identical_to_base=identical.get(r, {}).get(rec))
        rows.append(row)
    out['a']['rows'] = rows
    # Records whose release grid differs (the base's first OUTWARD point rejected on the own support).
    def first_own(row):
        return any((c.get('outward') or {}).get('first') == 'OWN_SUPPORT' for c in row.get(a.base, {}).get('candidates', {}).values())
    affected = [r['record'] for r in rows if first_own(r)]
    out['a']['affected'] = affected
    tab = {}
    for r in runs:
        ent = [x.get(r, {}).get('entry_to_plan_ready_s') for x in rows]
        grid = [sum(p['wall_s'] for c in x.get(r, {}).get('candidates', {}).values() for p in c.values()) for x in rows if r in x]
        tab[r] = dict(entry_all=stats(ent), entry_affected=stats([x.get(r, {}).get('entry_to_plan_ready_s') for x in rows if x['record'] in affected]),
                      grid_all=stats(grid), plans_changed=sum(1 for x in rows if x.get(r, {}).get('identical_to_base') is False))
        if r != a.base:
            diff = lambda sel: stats([x[r]['entry_to_plan_ready_s'] - x[a.base]['entry_to_plan_ready_s'] for x in rows
                                      if sel(x) and r in x and x[r]['entry_to_plan_ready_s'] is not None and x[a.base]['entry_to_plan_ready_s'] is not None])
            tab[r]['paired_affected'] = diff(lambda x: x['record'] in affected)
            tab[r]['paired_unaffected_drift'] = diff(lambda x: x['record'] not in affected)
            if a.exclude:
                tab[r]['paired_unaffected_drift_excluding'] = diff(lambda x: x['record'] not in affected and x['record'] not in a.exclude)
    out['a']['excluded_from_drift'] = a.exclude
    out['a']['table'] = tab
    # 0f
    def frame(d):
        f = f'{d}/batch-feasibility.json'
        if not os.path.exists(f):
            return None
        b = json.load(open(f))
        cs = []
        for c in b['cartons']:
            cdir = f"{d}/carton-{c['carton']}"
            cand = candidates(cdir) if os.path.isdir(cdir) else {}
            chosen = [(k, p, v['chosen']) for k, prof in cand.items() for p, v in prof.items() if v.get('chosen')]
            cs.append(dict(carton=c['carton'], outcome=c['outcome'], planning_s=pr(c.get('planning_s')), error=(c.get('error') or '')[:160] or None,
                           chosen=chosen[-1] if chosen else None,
                           grid={k: {p: (v['screened'], v['first'], v['result'], v['wall_s']) for p, v in prof.items()} for k, prof in cand.items()}))
        return dict(batch_size=b['batch_size'], stop=b['stop'], cartons=cs)
    if a.f_base:
        names = sorted(n for n in os.listdir(a.f_base) if os.path.isdir(f'{a.f_base}/{n}'))
        fr = []
        for n in names:
            row = dict(frame=n, base=frame(f'{a.f_base}/{n}'))
            for r in a.f_runs:
                row[r] = frame(f'{Q}/{r}/{n}')
            fr.append(row)
        out['f']['rows'] = fr
        for r in a.f_runs:
            cmp = f'{Q}/{r}-vs-base.json'
            out['f'][r] = json.load(open(cmp))['summary'] if os.path.exists(cmp) else None
            ps = {k: stats([c['planning_s'] for x in fr if x.get(r) for c in x[r]['cartons'] if c['carton'] == k and c['outcome'] == 'PLAN_READY'])
                  for k in (1, 2)}
            out['f'][r + '_planning_s'] = ps
        out['f']['base_planning_s'] = {k: stats([c['planning_s'] for x in fr if x.get('base') for c in x['base']['cartons']
                                                 if c['carton'] == k and c['outcome'] == 'PLAN_READY']) for k in (1, 2)}
    json.dump(out, open(a.output, 'w'), ensure_ascii=False, indent=1)
    # Short text
    print('0a affected:', affected)
    for r, t in tab.items():
        print(r, json.dumps(t, ensure_ascii=False))
    for x in rows:
        if x['record'] in affected:
            print(x['record'], {r: (x.get(r, {}).get('entry_to_plan_ready_s'), x.get(r, {}).get('identical_to_base'),
                                    {k: {p: (v['screened'], v['first'], v['chosen'], v['wall_s']) for p, v in c.items()}
                                     for k, c in x.get(r, {}).get('candidates', {}).items()}) for r in runs})
    for r in a.f_runs:
        print(r, out['f'].get(r), out['f'].get(r + '_planning_s'))
    if a.f_base:
        print('0f base planning', out['f']['base_planning_s'])


if __name__ == '__main__':
    main()
