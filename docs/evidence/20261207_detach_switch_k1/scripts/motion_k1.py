"""2026-12-07 detach_profile_switch k=1: planned motion time of the cartons whose plan the switch changes (read only).

0a: per record the chosen profile / release point and the four segments' send_duration_s for 0a-base, 0a-k1, 0a-k5.
0f: the same for every carton of the frames whose decisions differ from queue C's 0f-base.
Support front check: how many release grids of the support_front_pull queue (V0 = before, V3 = variant 20261208) still
have their first OUTWARD point rejected on the box's own support (the only case where the switch acts).
Usage: motion_k1.py --queue Q --f-base C/0f-base --sfp SFP_QUEUE --output out.json
"""
import argparse, glob, json, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from report_k1 import own  # noqa: E402


def find(o, key, out):
    if isinstance(o, dict):
        for k, v in o.items():
            if k == key:
                out.append(v)
            else:
                find(v, key, out)
    elif isinstance(o, list):
        for v in o:
            find(v, key, out)
    return out


def chosen(d):
    ch = []
    for f in sorted(glob.glob(d + '/*/release-region-outward*.json')):
        for row in json.load(open(f)).get('screened', []):
            if str(row.get('result', '')).startswith('CHOSEN'):
                ch.append([os.path.basename(f)[len('release-region-'):-5], row['order'], row['point']])
    return ch[-1] if ch else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--queue', required=True)
    ap.add_argument('--f-base', required=True)
    ap.add_argument('--sfp', default=None)
    ap.add_argument('--output', required=True)
    a = ap.parse_args()
    Q = a.queue
    out = dict(schema='eco65_detach_switch_k1_motion_v1', a={}, f={}, support_front=None)
    for rd in sorted(glob.glob(f'{Q}/0a-base/rep1/*/')):
        rec = os.path.basename(rd.rstrip('/'))
        row = {}
        for r in ('0a-base', '0a-k1', '0a-k5'):
            d = f'{Q}/{r}/rep1/{rec}'
            segs = json.load(open(d + '/replay-report.json'))['plan_cycle_entry']['segments']
            dur = [s['send_duration_s'] for s in segs]
            row[r] = dict(chosen=chosen(d), send_duration_s=dur, total_s=round(sum(dur), 3))
        row['k1_minus_base_motion_s'] = round(row['0a-k1']['total_s'] - row['0a-base']['total_s'], 3)
        out['a'][rec] = row
    differing = set()
    for r in ('0f-k1', '0f-k5'):
        f = f'{Q}/{r}-vs-base.json'
        if os.path.exists(f):
            differing |= set(json.load(open(f))['summary']['differing'])
    for fr in sorted(differing):
        row = {}
        for name, root in (('base', a.f_base), ('0f-k1', f'{Q}/0f-k1'), ('0f-k5', f'{Q}/0f-k5')):
            fd = glob.glob(f'{root}/{fr}*/')[0]
            b = json.load(open(fd + 'batch-feasibility.json'))
            cs = []
            for c in b['cartons']:
                p = glob.glob(f"{fd}carton-{c['carton']}/complete-plan.json")
                dur = find(json.load(open(p[0])), 'send_duration_s', [])[:4] if p and c['outcome'] == 'PLAN_READY' else None
                cs.append(dict(carton=c['carton'], outcome=c['outcome'], chosen=chosen(f"{fd}carton-{c['carton']}"),
                               send_duration_s=dur, total_s=round(sum(dur), 3) if dur else None,
                               error=(c.get('error') or '')[:300] or None))
            row[name] = dict(batch_size=b['batch_size'], stop=b['stop'], cartons=cs)
        out['f'][fr] = row
    if a.sfp:
        sf = {}
        for v in ('V0', 'V3'):
            hits, n = [], 0
            for f in sorted(glob.glob(f'{a.sfp}/{v}/**/release-region-outward*.json', recursive=True)):
                n += 1
                rows = json.load(open(f)).get('screened', [])
                box = os.path.basename(os.path.dirname(f))
                box = box[:box.rfind('-')]
                if rows and own(rows[0], box):
                    hits.append(os.path.relpath(f, a.sfp))
            sf[v] = dict(grids=n, first_point_own_support=len(hits), files=hits)
        out['support_front'] = sf
    json.dump(out, open(a.output, 'w'), ensure_ascii=False, indent=1)
    for rec, row in out['a'].items():
        if row['k1_minus_base_motion_s'] or row['0a-base']['chosen'] != row['0a-k1']['chosen']:
            print(rec, row['0a-base']['chosen'], row['0a-base']['total_s'], '->', row['0a-k1']['chosen'], row['0a-k1']['total_s'],
                  'k1-base', row['k1_minus_base_motion_s'])
    for fr, row in out['f'].items():
        print(fr, {n: [(c['carton'], c['outcome'], c['chosen'] and c['chosen'][0], c['total_s']) for c in v['cartons']] for n, v in row.items()})
    if out['support_front']:
        print({v: (x['grids'], x['first_point_own_support']) for v, x in out['support_front'].items()})


if __name__ == '__main__':
    main()
