"""Compare the off / on replays of each task (allowed_pairs_derivation): plan arrays (content-hashed .npy, so equal
names = bitwise equal send points and times), the plan JSON, planning-failures.json, skipped-target-failures.json and
the target's candidates record, with volatile keys (timings, session / plan ids, file paths, the pair list itself)
removed; prints every differing JSON path, the planning time and the JSON record size of each run.
Usage: python compare_plans.py RUN_DIR   (RUN_DIR holds <task>-off/ and <task>-on/, each with plan/ and replay.log)
"""
import json
import re
import sys
from pathlib import Path

VOLATILE = ('_s', 'time', 'wall', 'elapsed', 'stamp', 'created', 'monotonic', 'deadline', 'timing', 'duration_ms')
SKIP = {'allowed_pairs', 'allowed_pairs_source', 'allowed_pairs_native', 'files', 'implementation_commit', 'pid',
        'config_digest', 'seconds', 'session', 'plan_id', 'config_sha256', 'config', 'record', 'folder', 'path',
        'evidence_file', 'request_id', 'store',
        'pair_cache'}  # which worker's cache was warm for a chunk: scheduling, never a decision


def norm(o):
    if isinstance(o, dict):
        return {k: norm(v) for k, v in o.items() if k not in SKIP and not any(k.endswith(x) or x in k for x in VOLATILE)}
    if isinstance(o, list):
        return [norm(v) for v in o]
    return o


def diff(a, b, path='', out=None):
    out = [] if out is None else out
    if type(a) != type(b):
        out.append(path)
    elif isinstance(a, dict):
        for k in set(a) | set(b):
            if k not in a or k not in b:
                out.append(path+'/'+k)
            else:
                diff(a[k], b[k], path+'/'+k, out)
    elif isinstance(a, list):
        if len(a) != len(b):
            out.append(f'{path}[len {len(a)}!={len(b)}]')
        else:
            for i, (x, y) in enumerate(zip(a, b)):
                diff(x, y, f'{path}[{i}]', out)
    elif a != b:
        out.append(path)
    return out


def run_facts(d):
    log = (d/'replay.log').read_text(errors='replace') if (d/'replay.log').exists() else ''
    m = re.search(r'"entry_to_plan_ready_s": ([0-9.]+)', log); o = re.search(r'"outcome": "([A-Z_]+)"', log)
    size = sum(p.stat().st_size for p in (d/'plan').rglob('*.json')) if (d/'plan').exists() else 0
    return dict(plan_ready_s=float(m.group(1)) if m else None, outcome=o.group(1) if o else None, json_mb=round(size/1e6, 1))


def main(root):
    rows = []
    for off in sorted(Path(root).glob('*-off')):
        task = off.name[:-4]; on = Path(root)/f'{task}-on'
        row = dict(task=task, off=run_facts(off), on=run_facts(on))
        po, pn = off/'plan/complete-plan-NOT-EXECUTABLE.json', on/'plan/complete-plan-NOT-EXECUTABLE.json'
        if po.exists() and pn.exists():
            ao = sorted(p.name for p in (off/'plan/complete-plan-arrays').glob('*.npy'))
            an = sorted(p.name for p in (on/'plan/complete-plan-arrays').glob('*.npy'))
            row.update(arrays=len(ao), arrays_identical=ao == an,
                       plan_json_diff=diff(norm(json.loads(po.read_text())), norm(json.loads(pn.read_text())))[:15])
        records = {}
        for f in ['planning-failures.json', 'skipped-target-failures.json'] + [x.name for x in (off/'plan').glob('*-candidates.json')]:
            a, b = off/'plan'/f, on/'plan'/f
            if a.exists() != b.exists():
                records[f] = 'PRESENT_IN_ONE_ONLY'
            elif a.exists():
                dd = diff(norm(json.loads(a.read_text())), norm(json.loads(b.read_text())))
                records[f] = dd[:5] if dd else 'SAME'
        row['records'] = records
        rows.append(row)
    print(json.dumps(rows, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
