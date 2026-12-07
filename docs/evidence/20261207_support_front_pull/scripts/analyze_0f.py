"""2026-12-07 follow-up: 0f (25 frames x 2 cartons) with the 20261208 variant (V3, one straight pull [0.06]) against
V0 (20261207_default_size) and round 4 queue C's 0f-base (software_gap_20261207, tree ee0889a). Read only.

Per frame and carton: outcome, error, chosen profile / release order, the first OUTWARD point's class, own-support
rejections in the grid, points screened, planning_s, the planned motion (send_duration_s of the first four segments,
at the configured 0.10 rad/s; not comparable with planning time). Own support = rgbd_resting_support_*_for_<box>
including the support_front_policy parts _top / _body (report_k1.own() of the k1 evidence misses those suffixes).
Usage: analyze_0f.py --runs base=DIR V0=DIR V3=DIR --sfp-0a SFP_QUEUE --output out.json
"""
import argparse, glob, json, os, statistics as st

FOCUS = ['0289b141', 'cbf75e19', 'a4fd78b6', 'bf0ab8b6', 'f2482243']


def own_support(x, box):
    # The box's own support body or its two parts; not another upper's support clipped as this box's adjacent
    # contact (<support>_adj_for_<box>, shared lower; planner.own_resting_support_id counts that one too).
    end = '_for_' + str(box)
    return (isinstance(x, str) and x.startswith('rgbd_resting_support_') and '_adj_for_' not in x
            and (x.endswith(end) or x.endswith(end + '_top') or x.endswith(end + '_body')))


def adj_contact(row, box):
    p = pair(row)
    return bool(p) and len(p) == 2 and any(isinstance(x, str) and '_adj_for_' + str(box) in x for x in p)


def pair(row):
    r = str(row.get('reason') or '')
    if row.get('result') != 'REJECTED' or not r.startswith('TRANSFER_LINE:'):
        return None
    try:
        return json.loads(r.split(':', 1)[1]).get('pair') or []
    except ValueError:
        return None


def own(row, box):
    p = pair(row)
    return bool(p) and len(p) == 2 and ((p[0] == box and own_support(p[1], box)) or (p[1] == box and own_support(p[0], box)))


def first_class(row, box):
    if row.get('result') != 'REJECTED':
        return 'PASS' if str(row.get('result', '')).startswith('CHOSEN') or row.get('result') is None else str(row.get('result'))[:40]
    if own(row, box):
        return 'OWN_SUPPORT'
    if adj_contact(row, box):
        return 'ADJ_CONTACT'
    p = pair(row)
    if p is not None:
        return 'LINE:' + ','.join(x for x in p if x != box)
    return str(row.get('reason'))[:60]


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


def grids(cdir):
    out = {}
    for f in sorted(glob.glob(cdir + '/*/release-region-outward*.json')):
        d = json.load(open(f))
        rows = d.get('screened', [])
        box = os.path.basename(os.path.dirname(f))
        box = box[:box.rfind('-')]
        prof = os.path.basename(f)[len('release-region-'):-5]
        ch = [(r['order'], r['point']) for r in rows if str(r.get('result', '')).startswith('CHOSEN')]
        out[os.path.basename(os.path.dirname(f)) + '/' + prof] = dict(
            screened=len(rows), first=first_class(rows[0], box) if rows else None, own=sum(own(r, box) for r in rows), adj=sum(adj_contact(r, box) for r in rows),
            result=d.get('result', 'CHOSEN' if ch else None), chosen=ch[0] if ch else None)
    return out


def frame(d):
    f = d + '/batch-feasibility.json'
    if not os.path.exists(f):
        return None
    b = json.load(open(f))
    cs = []
    for c in b['cartons']:
        cdir = f"{d}/carton-{c['carton']}"
        g = grids(cdir) if os.path.isdir(cdir) else {}
        chosen = [(k, v['chosen']) for k, v in g.items() if v['chosen']]
        plan = glob.glob(cdir + '/complete-plan.json')
        dur = find(json.load(open(plan[0])), 'send_duration_s', [])[:4] if plan and c['outcome'] == 'PLAN_READY' else None
        scene = glob.glob(f"{cdir}/native-scene-{c.get('target')}.json")
        ids = [o.get('id') for o in (json.load(open(scene[0])).get('world') or [])] if scene else []
        end = '_for_' + str(c.get('target'))
        own_parts = sum(isinstance(i, str) and i.startswith('rgbd_resting_support_') and (i.endswith(end + '_top') or i.endswith(end + '_body')) for i in ids)
        own_whole = sum(isinstance(i, str) and i.startswith('rgbd_resting_support_') and i.endswith(end) and '_adj_for_' not in i for i in ids)
        cs.append(dict(carton=c['carton'], target=c.get('target'), own_parts=own_parts, own_whole=own_whole, outcome=c['outcome'], error=(c.get('error') or '')[:240] or None,
                       planning_s=round(c['planning_s'], 3) if c.get('planning_s') is not None else None,
                       chosen=chosen[-1] if chosen else None, grids=g, motion_s=round(sum(dur), 3) if dur else None))
    return dict(batch_size=b['batch_size'], stop=b['stop'], cartons=cs)


def med(v):
    v = [x for x in v if x is not None]
    return dict(n=len(v), median=round(st.median(v), 3)) if v else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', nargs='+', required=True, help='NAME=DIR, the first is the reference')
    ap.add_argument('--sfp-0a', default=None, help='support_front_pull queue: first-point classes of the 0a V0 / V3 grids')
    ap.add_argument('--output', required=True)
    a = ap.parse_args()
    runs = [x.split('=', 1) for x in a.runs]
    names = sorted(n for n in os.listdir(runs[0][1]) if os.path.isdir(f'{runs[0][1]}/{n}'))
    out = dict(schema='eco65_sfp_0f_v1', runs=dict(runs), frames={}, summary={})
    for n in names:
        out['frames'][n] = {name: frame(f'{d}/{n}') for name, d in runs}
    for name, _ in runs:
        fr = [v[name] for v in out['frames'].values() if v.get(name)]
        cs = [c for f in fr for c in f['cartons']]
        g = [x for c in cs for x in c['grids'].values()]
        out['summary'][name] = dict(
            frames=len(fr), batch2=sum(f['batch_size'] >= 2 and len(f['cartons']) >= 2 and f['cartons'][1]['outcome'] == 'PLAN_READY' for f in fr),
            planned=sum(c['outcome'] == 'PLAN_READY' for c in cs), cartons=len(cs),
            stops={s: sum(f['stop'] == s for f in fr) for s in sorted({f['stop'] for f in fr})},
            grids=len(g), first_own_support=sum(x['first'] == 'OWN_SUPPORT' for x in g), own_rejects=sum(x['own'] for x in g), adj_contact_rejects=sum(x['adj'] for x in g),
            switched=sum(str(x['result']).startswith('SWITCHED') for x in g),
            profile_100mm=sum(1 for c in cs if c['chosen'] and c['chosen'][0].endswith('outward_100mm')),
            planning_s={k: med([c['planning_s'] for c in cs if str(c['carton']) == k and c['outcome'] == 'PLAN_READY']) for k in ('1', '2')},
            motion_s={k: med([c['motion_s'] for c in cs if str(c['carton']) == k]) for k in ('1', '2')},
            own_support_parts=sum(c['own_parts'] for c in cs), own_support_whole=sum(c['own_whole'] for c in cs))
    # Carton-level differences against the reference (outcome / target / chosen point).
    ref = runs[0][0]
    for name, _ in runs[1:]:
        diff = []
        for n, v in out['frames'].items():
            r, c = v.get(ref), v.get(name)
            if not r or not c:
                diff.append(dict(frame=n, missing=True)); continue
            rr = [(x['carton'], x['target'], x['outcome'], x['chosen']) for x in r['cartons']]
            cc = [(x['carton'], x['target'], x['outcome'], x['chosen']) for x in c['cartons']]
            if rr != cc or r['batch_size'] != c['batch_size']:
                diff.append(dict(frame=n, ref=dict(batch=r['batch_size'], stop=r['stop'], cartons=rr),
                                 run=dict(batch=c['batch_size'], stop=c['stop'], cartons=cc)))
        out['summary'][name + '_vs_' + ref] = dict(differing_frames=len(diff), rows=diff)
    if a.sfp_0a:
        sf = {}
        for v in ('V0', 'V3'):
            n, first, ownr = 0, [], 0
            for f in sorted(glob.glob(f'{a.sfp_0a}/{v}/**/release-region-outward*.json', recursive=True)):
                n += 1
                rows = json.load(open(f)).get('screened', [])
                box = os.path.basename(os.path.dirname(f)); box = box[:box.rfind('-')]
                ownr += sum(own(r, box) for r in rows)
                if rows and own(rows[0], box):
                    first.append(os.path.relpath(f, a.sfp_0a))
            sf[v] = dict(grids=n, first_point_own_support=len(first), own_rejects=ownr, files=first)
        out['sfp_0a_own_support'] = sf
    json.dump(out, open(a.output, 'w'), ensure_ascii=False, indent=1)
    for name, s in out['summary'].items():
        if '_vs_' in name:
            print(name, 'differing frames', s['differing_frames'])
            for r in s['rows']:
                print('  ', json.dumps(r, ensure_ascii=False)[:400])
        else:
            print(name, json.dumps(s, ensure_ascii=False))
    for n in FOCUS:
        v = out['frames'].get(n) or {}
        print(n)
        for name, _ in runs:
            f = v.get(name)
            if f:
                print('  ', name, f['batch_size'], f['stop'], [(c['carton'], c['outcome'], c['chosen'], c['motion_s'],
                                                                {k.split('/')[-1]: (x['screened'], x['first'], x['own']) for k, x in c['grids'].items()})
                                                               for c in f['cartons']])
    if out.get('sfp_0a_own_support'):
        print('0a own support', {v: (x['grids'], x['first_point_own_support'], x['own_rejects']) for v, x in out['sfp_0a_own_support'].items()})


if __name__ == '__main__':
    main()
