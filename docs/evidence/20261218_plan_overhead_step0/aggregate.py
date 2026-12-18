#!/usr/bin/env python3
"""Step 0 aggregation (read only): per-carton planning time of the baseline replays, grouped front grip / top grip /
failed, with p50 / p95, the phase table and the wall-clock shares from tools/planning_breakdown.py.

    .venv-workbench/bin/python docs/evidence/20261218_plan_overhead_step0/aggregate.py ROOT LABEL [LABEL ...] --json OUT
ROOT/LABEL/<frame>/carton-k (tools/batch_feasibility.py outputs with ECO65_TIMING=1).
"""
import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
TOOL = HERE.parents[2]/'tools/planning_breakdown.py'
PHASES = ('preparation', 'candidate_generation', 'endpoint_screen', 'candidate_chain', 'plan_ready_registration', 'after')


def quantile(values, q):
    v = sorted(x for x in values if x is not None and math.isfinite(x))
    if not v:
        return None
    k = (len(v)-1)*q; lo, hi = math.floor(k), math.ceil(k)
    return v[lo]+(v[hi]-v[lo])*(k-lo)


def grip(folder):
    plan = folder/'complete-plan.json'
    if not plan.exists():
        return None
    # The gripped face is the candidate's face (a reference to a target face); its outward normal in the base frame
    # decides: within 45 deg of +Z a top grip, else a front grip.
    try:
        root = json.loads(plan.read_text())['plan']
        # Offline records keep the cycle under binding/physical_cycle, field records of older trees at the top.
        cycle = (root.get('binding') or {}).get('physical_cycle') or root
        face = cycle['candidate']['face']
        if isinstance(face, dict) and '$same_as' in face:      # a JSON pointer into the plan
            face = root
            for part in cycle['candidate']['face']['$same_as'].strip('/').split('/'):
                face = face[int(part)] if isinstance(face, list) else face[part]
        normal = face['normal']
    except Exception:
        return 'UNKNOWN'
    return 'TOP' if normal[2] > 0.7071 else 'FRONT'


def class_lists(b, key):
    out = {}
    for r in b.get('requests') or []:
        cls = r['segment']+(' [sent audit]' if r['sent_audit'] else '')
        if r.get(key) is not None:
            out.setdefault(cls, []).append(round(float(r[key]), 5))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('labels', nargs='+')
    ap.add_argument('--json', type=Path, required=True)
    args = ap.parse_args()
    rows = []
    for label in args.labels:
        for batch in sorted((args.root/label).glob('*/batch-feasibility.json')):
            frame = batch.parent.name
            if '.' in frame:   # a replay moved aside (input changed while it ran, or killed): not a measurement
                continue
            data = json.loads(batch.read_text())
            folders = {int(p.name.split('-')[1]): p for p in batch.parent.glob('carton-*') if p.is_dir()}
            breakdown_file = args.json.parent/f'.breakdown-{label}-{frame}.json'
            todo = [str(folders[k]) for k in sorted(folders)]
            if todo:
                subprocess.run([sys.executable, str(TOOL), *todo, '--json', str(breakdown_file), '--requests'], check=True,
                               stdout=subprocess.DEVNULL)
                breakdowns = {Path(b['folder']).name: b for b in json.loads(breakdown_file.read_text())}
                breakdown_file.unlink()
            else:
                breakdowns = {}
            for carton in data.get('cartons') or []:
                k = carton['carton']; folder = folders.get(k)
                b = breakdowns.get(f'carton-{k}') or {}
                phases = {}
                for p in b.get('phases') or []:
                    phases[p['phase']] = phases.get(p['phase'], 0.)+p['duration_s']
                g = grip(folder) if folder is not None and carton.get('outcome') == 'PLAN_READY' else None
                group = g if carton.get('outcome') == 'PLAN_READY' else 'FAILED'
                rows.append(dict(label=label, frame=frame, carton=k, outcome=carton.get('outcome'), error=carton.get('error'),
                                 group=group, planning_s=carton.get('planning_s'), phases_s=phases,
                                 wall_share_s=b.get('wall_share_s'), requests=b.get('request_count'),
                                 disk_bytes=(b.get('disk') or {}).get('bytes'), time_source=b.get('time_source'),
                                 screen_decided_after_s=[a.get('screen_decided_after_s') for a in b.get('attempts') or []],
                                 native_segment_totals_s=b.get('native_segment_totals_s'),
                                 # per request class: every request's request_wall_s and elapsed_s (pooled across
                                 # cartons for the before / after distributions of A1)
                                 class_request_wall_s=class_lists(b, 'request_wall_s'), class_elapsed_s=class_lists(b, 'elapsed_s'),
                                 class_sums={c: {k: (v.get(k) or {}).get('sum') if isinstance(v.get(k), dict) else v.get(k)
                                                 for k in ('count', 'elapsed_s', 'request_wall_s', 'fixed_s', 'collision_s', 'solve_s')}
                                             for c, v in (b.get('request_classes') or {}).items()}))
    summary = {}
    for label in args.labels + ['ALL']:
        mine = [r for r in rows if label in ('ALL', r['label'])]
        out = {}
        for group in ('FRONT', 'TOP', 'FAILED'):
            sel = [r for r in mine if r['group'] == group]
            if not sel:
                continue
            entry = dict(n=len(sel), planning_s=dict(p50=quantile([r['planning_s'] for r in sel], .5),
                                                     p95=quantile([r['planning_s'] for r in sel], .95),
                                                     max=max(r['planning_s'] for r in sel)))
            entry['phases_p50_s'] = {p: quantile([r['phases_s'].get(p, 0.) for r in sel], .5) for p in PHASES}
            shares = [r['wall_share_s'] for r in sel if r['wall_share_s']]
            if shares:
                total = {k: sum(s.get(k, 0.) for s in shares) for k in shares[0]}
                whole = sum(total.values()) or 1.
                entry['wall_share_total_s'] = total
                entry['wall_share_fraction'] = {k: v/whole for k, v in total.items()}
            segs = {}
            for r in sel:
                for k, v in (r['native_segment_totals_s'] or {}).items():
                    segs[k] = segs.get(k, 0.)+v
            entry['native_segment_totals_s'] = dict(sorted(segs.items(), key=lambda x: -x[1]))
            out[group] = entry
        summary[label] = out
    args.json.write_text(json.dumps(dict(schema='eco65_plan_overhead_step0_aggregate_v1', rows=rows, summary=summary),
                                    ensure_ascii=False, indent=1))
    for label, out in summary.items():
        for group, e in out.items():
            ph = ' '.join(f"{p[:6]}={e['phases_p50_s'][p]:.2f}" for p in PHASES if e['phases_p50_s'].get(p))
            sh = ' '.join(f"{k}={v*100:.0f}%" for k, v in (e.get('wall_share_fraction') or {}).items())
            print(f"{label:8s} {group:6s} n={e['n']:2d} p50={e['planning_s']['p50']:.2f} p95={e['planning_s']['p95']:.2f} "
                  f"max={e['planning_s']['max']:.2f} | {ph} | {sh}")


if __name__ == '__main__':
    main()
