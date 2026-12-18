#!/usr/bin/env python3
"""Plan-level equivalence of two replay trees (read only; 2026-12-18 plan overhead, after
docs/evidence/20261217_native_pairs/compare_plans.py): for every frame / carton-k of REF and NEW the outcome, and for two
PLAN_READY cartons the plan arrays (content-hashed .npy names: equal names = bitwise equal send points and times) and the
plan JSON with volatile keys removed; planning-failures.json, skipped-target-failures.json and the targets' candidate
records likewise. Prints one line per carton and writes the details with --json.

    python3 compare_plans.py REF_ROOT NEW_ROOT [--json OUT]
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'20261217_native_pairs'))
from compare_plans import diff, norm  # noqa: E402  (same volatile-key rules)

EXTRA_SKIP = {'workspace_template', 'native_workspace_template', 'approach_via_screen', 'detach_self_precheck',
              'record_only_audits', 'basis'}


def clean(o):
    if isinstance(o, dict):
        return {k: clean(v) for k, v in o.items() if k not in EXTRA_SKIP}
    if isinstance(o, list):
        return [clean(v) for v in o]
    return o


def outcome(folder):
    plan = folder/'complete-plan.json'
    if plan.exists():
        return 'PLAN_READY'
    return 'NO_PLAN' if folder.exists() else 'ABSENT'


def compare(a, b):
    row = dict(ref=outcome(a), new=outcome(b))
    if row['ref'] == row['new'] == 'PLAN_READY':
        aa = sorted(p.name for p in (a/'complete-plan-arrays').glob('*.npy'))
        ab = sorted(p.name for p in (b/'complete-plan-arrays').glob('*.npy'))
        row.update(arrays=len(aa), arrays_identical=aa == ab,
                   plan_json_diff=diff(clean(norm(json.loads((a/'complete-plan.json').read_text()))),
                                       clean(norm(json.loads((b/'complete-plan.json').read_text()))))[:15])
    records = {}
    names = {'planning-failures.json', 'skipped-target-failures.json'} | {p.name for p in a.glob('*-candidates.json')}
    for name in sorted(names):
        x, y = a/name, b/name
        if x.exists() != y.exists():
            records[name] = 'PRESENT_IN_ONE_ONLY'
        elif x.exists():
            d = diff(clean(norm(json.loads(x.read_text()))), clean(norm(json.loads(y.read_text()))))
            records[name] = d[:5] if d else 'SAME'
    row['records'] = records
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('ref'); ap.add_argument('new'); ap.add_argument('--json')
    args = ap.parse_args()
    ref, new = Path(args.ref), Path(args.new); rows = []
    for frame in sorted(p for p in ref.iterdir() if p.is_dir()):
        cartons = sorted({p.name for p in frame.glob('carton-*')} | {p.name for p in (new/frame.name).glob('carton-*')})
        for carton in cartons:
            row = dict(frame=frame.name, carton=carton, **compare(frame/carton, new/frame.name/carton))
            same = (row['ref'] == row['new'] and row.get('arrays_identical', True) and not row.get('plan_json_diff')
                    and all(v == 'SAME' for v in row['records'].values()))
            row['identical'] = same; rows.append(row)
            print(f"{frame.name} {carton} {row['ref']:10s} {row['new']:10s} arrays={row.get('arrays_identical')} "
                  f"json_diff={len(row.get('plan_json_diff') or [])} records={ {k: (v if v in ('SAME', 'PRESENT_IN_ONE_ONLY') else len(v)) for k, v in row['records'].items()} }")
    summary = dict(cartons=len(rows), identical=sum(r['identical'] for r in rows))
    print(json.dumps(summary))
    if args.json:
        Path(args.json).write_text(json.dumps(dict(schema='eco65_plan_overhead_compare_plans_v1', ref=str(ref), new=str(new),
                                                   summary=summary, rows=rows), ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
