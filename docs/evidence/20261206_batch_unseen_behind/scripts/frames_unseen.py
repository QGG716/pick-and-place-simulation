"""Per-frame table of the 0f runs of queue q20261206u (user decision 2026-12-06 "整块不加，且箱间复核先不做"):
for each frame and run the queue length, the batch size and each planned carton's outcome, with a failed carton's
cause reduced to HIDDEN (its envelope meets batch_hidden_behind_<taken> at rest), PEN:<support> (detach sent path
SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION against that support object) or the start of the error.
Usage: python frames_unseen.py REF_0F_MERGED QUEUE_ROOT --out OUT.json"""
import argparse, json, re
from pathlib import Path


def cause(c):
    if c['outcome'] == 'PLAN_READY':
        return 'PLAN_READY'
    e = c.get('error') or ''
    if 'batch_hidden_behind' in e and 'GEOMETRY_UNCERTAINTY_BLOCKED_AT_REST' in e:
        return 'HIDDEN_BEHIND_TAKEN_AT_REST'
    m = re.search(r"'support': '([a-z_]+?)_\d", e)
    if 'SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION' in e:
        return 'DETACH_PAYLOAD_SUPPORT_PENETRATION:' + (m.group(1) if m else '?')
    return e[:80]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('ref'); ap.add_argument('queue_root'); ap.add_argument('--out', required=True)
    a = ap.parse_args()
    q = Path(a.queue_root)
    runs = dict(merged=Path(a.ref), unseen=q / '0f-unseen', nodebug=q / '0f-nodebug', unseen_nodebug=q / '0f-unseen_nodebug')
    frames = sorted(p.parent.name for p in runs['unseen'].glob('*/batch-feasibility.json'))
    rows, counts = [], {k: dict(batch2=0, causes={}) for k in runs}
    for f in frames:
        row = dict(frame=f)
        for k, p in runs.items():
            b = json.loads((p / f / 'batch-feasibility.json').read_text())
            out = [dict(carton=c['carton'], outcome=cause(c), skipped_before=c.get('skipped_before') or []) for c in b['cartons']]
            row[k] = dict(queue=b['queue'], batch_size=b['batch_size'], stop=b['stop'],
                          hidden_behind_taken=b.get('hidden_behind_taken'), cartons=out)
            counts[k]['batch2'] += b['batch_size'] == 2
            for c in out:
                if c['outcome'] != 'PLAN_READY':
                    key = f"carton{c['carton']}:{c['outcome']}"
                    counts[k]['causes'][key] = counts[k]['causes'].get(key, 0) + 1
        rows.append(row)
    Path(a.out).write_text(json.dumps(dict(schema='eco65_batch_unseen_frames_v1', runs={k: str(v) for k, v in runs.items()},
                                           counts=counts, rows=rows), indent=1, ensure_ascii=False))
    print(json.dumps(counts, ensure_ascii=False))
    for r in rows:
        print(r['frame'], '  '.join(f"{k}:b{r[k]['batch_size']}:" + ','.join(c['outcome'][:28] for c in r[k]['cartons']) for k in runs))


if __name__ == '__main__':
    main()
