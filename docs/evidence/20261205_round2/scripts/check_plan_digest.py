"""Round 2 3.1: the optimized canonical tree digest against the reference on saved plans (bit for bit), and timings.
For every plan: the whole plan, each segment, each package, the binding - in the record's loaded form and in the
in-memory form (arrays as Python lists); plus the issue-side memo effect (packages first, then the plan).
Usage: check_plan_digest.py ROOT --output OUT.json   (ROOT/rep1/<record>/complete-plan-NOT-EXECUTABLE.json)"""
import argparse, json, statistics, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'src'))
from unloading_sim.workbench import plan_record, plan_digest as D


def tolist(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, dict):
        return {k: tolist(v) for k, v in o.items()}
    if isinstance(o, list):
        return [tolist(v) for v in o]
    return o


def timed(f, *a):
    t = time.perf_counter(); out = f(*a); return out, time.perf_counter() - t


ap = argparse.ArgumentParser(); ap.add_argument('root'); ap.add_argument('--output', required=True); a = ap.parse_args()
rows = []
for f in sorted(Path(a.root).glob('rep1/*/complete-plan-NOT-EXECUTABLE.json')):
    loaded = plan_record.load(f); plan = tolist(loaded)
    parts = dict(plan=plan, binding=plan['binding'], **{f'segment{i}': s for i, s in enumerate(plan['segments'])},
                 **{f'package{i}': s['package'] for i, s in enumerate(plan['segments'])})
    same = {k: D._digest(v, {}) == D._digest_fast(v, {}) for k, v in parts.items()}
    same['loaded_form_plan'] = D._digest(loaded, {}) == D._digest_fast(loaded, {})
    ref, t_ref = timed(lambda: D._digest(plan, {}))
    fast, t_fast = timed(lambda: D._digest_fast(plan, {}))
    memo = {}
    _, t_pk = timed(lambda: [D._digest_fast(s['package'], memo) for s in plan['segments']])
    with_memo, t_memo = timed(lambda: D._digest_fast(plan, memo))
    rows.append(dict(record=f.parent.name, identical=all(same.values()), parts=len(same), memo_digest_identical=with_memo == ref,
                     reference_s=t_ref, optimized_s=t_fast, packages_with_memo_s=t_pk, plan_after_packages_s=t_memo))
summary = dict(plans=len(rows), all_identical=all(r['identical'] and r['memo_digest_identical'] for r in rows),
               reference_median_s=statistics.median(r['reference_s'] for r in rows),
               optimized_median_s=statistics.median(r['optimized_s'] for r in rows),
               plan_after_packages_median_s=statistics.median(r['plan_after_packages_s'] for r in rows))
Path(a.output).write_text(json.dumps(dict(summary=summary, rows=rows), indent=1)); print(json.dumps(summary))
