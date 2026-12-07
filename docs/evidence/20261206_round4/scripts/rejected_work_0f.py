"""Round 4 task 4.1, 0f part: rejected objects of a 0f run (batch head + in-batch preplan per frame) from what the 0f
outputs keep (no per-event timing there): per carton the outcome and failure label and planning time; per detach profile
the 5f precheck result and the release-region screen (points screened, result, wall); per frame the time on finally
rejected work = failed cartons' whole planning + exhausted profiles' region screens (their wall: no point was chosen, so
the screen is all of it) + an estimate for the rejected points before the chosen one (the region wall_s also contains the
chosen point's transfer planning, so it is not split): first point alone, then batches of 3 workers, 0.315 s per point
(0a-base mean point wall). Failed targets inside a carton (the carton moved to its next target) and 5f prechecks are
counted from their files.
Usage: rejected_work_0f.py RUN_DIR [--output out.json]   (RUN_DIR holds <record>/batch-feasibility.json)"""
import argparse, json, math, statistics as st
POINT_S = .315
from pathlib import Path


def stats(v):
    v = list(v)
    if not v:
        return dict(n=0)
    s = sorted(v)
    return dict(n=len(v), median=round(st.median(v), 3), p95=round(s[min(len(s) - 1, max(0, math.ceil(.95 * len(s)) - 1))], 3),
                mean=round(st.mean(v), 3), max=round(max(v), 3))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('--output'); a = ap.parse_args()
    rows = []
    for f in sorted(Path(a.run).glob('*/batch-feasibility.json')):
        x = json.loads(f.read_text()); frame = f.parent.name
        row = dict(record=frame, cartons=[], rejected_s=0., by_category={})
        def add(cat, v):
            row['by_category'][cat] = round(row['by_category'].get(cat, 0.) + v, 4); row['rejected_s'] += v
        for c in x['cartons']:
            k = c['carton']; folder = f.parent / f'carton-{k}'
            item = dict(carton=k, outcome=c['outcome'], planning_s=round(c['planning_s'] or 0., 3),
                        label=(str(c.get('error') or '')[:120] or None), profiles=[])
            if c['outcome'] != 'PLAN_READY':
                add('failed_carton_' + ('head' if k == 1 else 'in_batch'), c['planning_s'] or 0.)
            for region in sorted(folder.glob('*/release-region-*.json')):
                if region.name.endswith('-native.json') or not region.name.startswith('release-region-outward'):
                    continue
                r = json.loads(region.read_text()); prof = r.get('profile')
                tag = region.name[len('release-region-'):-len('.json')]
                pre = region.parent / (('detach' if tag == 'outward' else 'detach-' + tag) + '-end-precheck.json')
                pre_result = json.loads(pre.read_text()).get('result') if pre.exists() else None
                screened = r.get('screened') or []
                rej = [p for p in screened if p.get('result') == 'REJECTED']
                labels = sorted({(p.get('reason') or '').split(':')[0] for p in rej})
                chosen = r.get('result') == 'CHOSEN' or r.get('chosen') is not None or any(p.get('result') == 'CHOSEN' for p in screened)
                wall = float(r.get('wall_s') or 0.)
                item['profiles'].append(dict(profile=prof, target_dir=region.parent.name[-14:], precheck=pre_result, screened=len(screened),
                                             rejected=len(rej), labels=labels, chosen=chosen, wall_s=round(wall, 3)))
                if c['outcome'] == 'PLAN_READY':
                    if not chosen:
                        add('outward_60mm_tail_3_3' if prof == 'OUTWARD' and labels == ['TRANSFER_LINE'] else 'rejected_profile', wall)
                    elif rej:
                        add('points_before_chosen_estimate', POINT_S * (1 + math.ceil((len(rej) - 1) / 3)))
            item['failed_targets_inside'] = max(0, len([d for d in folder.iterdir() if d.is_dir() and '-carton-' in d.name]) - 1)
            item['prechecks'] = {}
            for pre in folder.glob('*/detach*-end-precheck.json'):
                r = json.loads(pre.read_text()).get('result'); item['prechecks'][r] = item['prechecks'].get(r, 0) + 1
            if item['failed_targets_inside']:
                row['failed_targets_inside'] = row.get('failed_targets_inside', 0) + item['failed_targets_inside']
            row['cartons'].append(item)
        row['rejected_s'] = round(row['rejected_s'], 4)
        rows.append(row)
    cats = sorted({k for r in rows for k in r['by_category']})
    agg = dict(frames=len(rows), per_frame_rejected_s=stats([r['rejected_s'] for r in rows]),
               per_category={c: stats([r['by_category'].get(c, 0.) for r in rows]) for c in cats},
               head_failed=sum(1 for r in rows for c in r['cartons'] if c['carton'] == 1 and c['outcome'] != 'PLAN_READY'),
               in_batch_failed=sum(1 for r in rows for c in r['cartons'] if c['carton'] > 1 and c['outcome'] != 'PLAN_READY'),
               in_batch_labels=sorted({str(c['label'])[:80] for r in rows for c in r['cartons'] if c['carton'] > 1 and c['outcome'] != 'PLAN_READY'}),
               prechecks={k: sum(c['prechecks'].get(k, 0) for r in rows for c in r['cartons']) for k in ('PASS', 'REJECTED')},
               failed_targets_inside_cartons={r['record']: r['failed_targets_inside'] for r in rows if r.get('failed_targets_inside')},
               points_rejected_before_chosen=dict(head=stats([sum(p['rejected'] for p in c['profiles'] if p['chosen']) for r in rows for c in r['cartons'] if c['carton'] == 1]),
                                                  in_batch=stats([sum(p['rejected'] for p in c['profiles'] if p['chosen']) for r in rows for c in r['cartons'] if c['carton'] > 1])),
               planning_s=dict(head=stats([c['planning_s'] for r in rows for c in r['cartons'] if c['carton'] == 1]),
                               in_batch=stats([c['planning_s'] for r in rows for c in r['cartons'] if c['carton'] > 1])))
    out = dict(schema='eco65_round4_rejected_work_0f_v1', run=a.run, aggregate=agg, records=rows)
    if a.output:
        Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps(agg, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
