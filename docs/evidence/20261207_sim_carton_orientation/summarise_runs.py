"""Summarise face-unloading simulation runs (tools/simulate_eco65_face_unloading.py)
into small evidence files: per carton result, mode, attempts and a failure class.

python docs/evidence/20261207_sim_carton_orientation/summarise_runs.py RUN [RUN ...] --out-dir DIR
Reads only simulation-report.json of each run; no planning, no device."""
import argparse
from collections import Counter
import json
from pathlib import Path
import re


def failure_class(attempt):
    """First failure of one suction attempt -> a short class label."""
    if attempt.get('success'): return None
    if attempt.get('error'): return 'ERROR:'+attempt['error'].split(':')[0]
    reasons = [f['reason'] for f in attempt.get('failures') or []]
    if not reasons: return 'NO_FAILURE_RECORDED'
    r = reasons[0]
    stage = r.split(':', 1)[0]
    if 'ALL_PROFILES_REJECTED' in r:   # detach: each profile's own first failure, e.g. return:NATIVE_REJECTED:X
        inner = sorted({f'{s}:{x}' for s, x in re.findall(r'"reason": "([a-z_]+):(?:NATIVE_REJECTED:)?([A-Z0-9_]+)', r)})
        return f'{stage}:ALL_PROFILES_REJECTED({",".join(inner)})'
    tokens = [t for t in r.split(':')[1:] if re.fullmatch(r'[A-Z0-9_]+', t.strip())]
    tokens = [t for t in tokens if t != 'NATIVE_REJECTED'] or tokens
    return stage+':'+(tokens[0] if tokens else r.split(':', 2)[1][:60] if ':' in r else r[:60])


def pairs(attempt):
    """Collision pairs named in the first failures (text search, display only)."""
    out = []
    for f in attempt.get('failures') or []:
        out += re.findall(r'"pair": \[\s*"([^"]+)",\s*"([^"]+)"\]', f['reason'])
    return sorted({' / '.join(p) for p in out})[:6]


def summarise(run):
    d = json.loads((run/'simulation-report.json').read_text(encoding='utf-8'))
    rows = []
    for r in d['results']:
        rows.append(dict(id=r['id'], layer=r['layer'], column=r['column'], orientation=r.get('orientation'), extent_m=r.get('extent_m'),
                         result=r['result'], mode=r.get('mode'), on_top=r.get('on_top'),
                         attempts=[dict(mode=a['mode'], success=a['success'], seconds=a['seconds'], motion_s=a.get('motion_s'),
                                        sealing=[c.get('sealing') for c in a.get('contacts') or []], failure_class=failure_class(a),
                                        failure_pairs=pairs(a), first_failure=(a.get('failures') or [{}])[0].get('reason', '')[:400],
                                        error=a.get('error')) for a in r['attempts']]))
    final = Counter()
    for row in rows:
        if row['result'] == 'NOT_UNLOADED': final[' | '.join(a['failure_class'] or '' for a in row['attempts'])] += 1
    return dict(run=str(run), scope=d['scope'], hardware_execution=d['hardware_execution'],
                parameters={k: d.get(k) for k in ('config', 'gap_m', 'remove_top_layers', 'belt_top_z', 'candidates_per_mode',
                                                    'budget_s_per_attempt', 'ompl_budget_s', 'stack_front_x_m', 'release')},
                carton=d.get('carton', dict(size_lwh_m=[0.18, 0.13, 0.11], face_orientation='LEGACY_LONG_ALONG_X (before 2026-12-07)')),
                grid=d['grid'], total=d['total'], attempted=d['attempted'], unloaded=d['unloaded'],
                results=dict(Counter(r['result'] for r in rows)), modes=dict(Counter(r['mode'] for r in rows if r['mode'])),
                not_unloaded_by_failure=dict(final), seconds=d['seconds'], rows=rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('runs', nargs='+', type=Path)
    p.add_argument('--out-dir', type=Path, required=True)
    a = p.parse_args(); a.out_dir.mkdir(parents=True, exist_ok=True)
    for run in a.runs:
        s = summarise(run.resolve())
        name = run.resolve().parent.name+'_'+run.resolve().name+'.json'
        (a.out_dir/name).write_text(json.dumps(s, ensure_ascii=False, indent=1), encoding='utf-8')
        print(name, s['unloaded'], '/', s['total'], s['results'], s['not_unloaded_by_failure'])


if __name__ == '__main__':
    main()
