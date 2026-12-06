#!/usr/bin/env python3
"""Round 3 task 3.1: the merged field variant single_carton.field_obsR_software_gap_20261207.json.

= mainline variant single_carton.field_obsR_software_gap_20261206.json (round 2, D1-D8)
+ batch_preplan_process SEPARATE_PROCESS nice 5 (user 2026-12-05 "改成独立进程规划", D10 2026-12-06 "nice 5")
+ tcp_fk_implementation NATIVE_LIBRARY (D8, bit-identical, 0a 25/25)
  box_recovery_processes 4 is already in the mainline variant (D8).
The three lane slices (candidate_loop_implementation) stay off until task 4.1 measures them.
Writes the variant into outputs/workbench (ignored), a copy under variants/ and the two key-by-key
difference tables (vs the mainline variant, vs the separate-process variant of 12-05).
"""
import json, pathlib, sys
ROOT = pathlib.Path(__file__).resolve().parents[4]
HERE = pathlib.Path(__file__).resolve().parent
MAIN = ROOT / 'outputs/workbench/single_carton.field_obsR_software_gap_20261206.json'
PROC = ROOT / 'docs/evidence/20261205_plan_process/variants/single_carton.field_obsR_software_gap_20261206_plan_process.json'
OUT = ROOT / 'outputs/workbench/single_carton.field_obsR_software_gap_20261207.json'
PREFIX = 'install/moveit-dev18'

def build(extra=None):
    v = json.loads(MAIN.read_text(encoding='utf-8'))
    v['batch_preplan_process'] = dict(mode='SEPARATE_PROCESS', nice=5, basis=(
        'User decision 2026-12-05 "改成独立进程规划" after field job eb2f57f6 (the UI-process cycle check stalled 0.39 s '
        'during an in-process preplan); nice 5: user decision D10 2026-12-06 "独立规划进程的优先级按 nice 5"'))
    v['tcp_fk_implementation'] = 'NATIVE_LIBRARY'
    v.update(extra or {})
    v['field_variant_basis'] = (
        'Round 3 task eco65_software_gap_round3_20261206.md section 3.1: merged variant = the round 2 mainline variant '
        'single_carton.field_obsR_software_gap_20261206.json (D1-D8: ' + v['field_variant_basis'].split('section 2.10 (', 1)[-1]
        .split('. NATIVE PREFIX REQUIRED')[0] + ') plus batch_preplan_process SEPARATE_PROCESS nice 5 (12-05 "改成独立进程规划", '
        'D10) and tcp_fk_implementation NATIVE_LIBRARY (D8, bit-identical); box_recovery_processes 4 (D8). The three candidate '
        'lane slices stay off until task 4.1. NATIVE PREFIX REQUIRED: M710_MOVEIT_INSTALL_PREFIX=<repo>/' + PREFIX +
        ' (libm710_kernels ABI 6, libm710_prepare ABI 1, worker with sc_plan_segment / sc_detach_transfer / sc_validate_chain, '
        'built from 7e190d3); the planner refuses to start without it. Until tasks 3.1 and 3.2 are done, field batch runs use the '
        'separate-process variant field_obsR_batch_plan_process_20261206 (tree 20261205-1cf8fed), not the mainline variant '
        '20261206 whose preplans run in the UI process. Offline only until the user starts it; physical acceptance NOT_RUN.')
    return v

def flat(d, p=''):
    out = {}
    if isinstance(d, dict) and d:
        for k, x in d.items():
            out.update(flat(x, f'{p}.{k}' if p else k))
    else:
        out[p] = d
    return out

def diff_table(a, b, name_a, name_b):
    fa, fb = flat(a), flat(b)
    rows = []
    for k in sorted(set(fa) | set(fb)):
        x, y = fa.get(k, '<absent>'), fb.get(k, '<absent>')
        if x != y:
            rows.append(dict(key=k, **{name_a: x, name_b: y}))
    return rows

def md(rows, a, b):
    s = [f'| key | {a} | {b} |', '|---|---|---|']
    for r in rows:
        f = lambda v: ('`' + json.dumps(v, ensure_ascii=False)[:160] + '`').replace('|', '\\|')
        s.append(f"| `{r['key']}` | {f(r[a])} | {f(r[b])} |")
    return '\n'.join(s) + '\n'

if __name__ == '__main__':
    extra = json.loads(sys.argv[1]) if len(sys.argv) > 1 else None
    v = build(extra)
    text = json.dumps(v, ensure_ascii=False, indent=2) + '\n'
    OUT.write_text(text, encoding='utf-8')
    (HERE / 'variants').mkdir(exist_ok=True)
    (HERE / 'variants' / OUT.name).write_text(text, encoding='utf-8')
    m = json.loads(MAIN.read_text(encoding='utf-8')); p = json.loads(PROC.read_text(encoding='utf-8'))
    t1 = diff_table(m, v, 'mainline_20261206', 'merged_20261207')
    t2 = diff_table(p, v, 'plan_process_20261206', 'merged_20261207')
    (HERE / 'diff_vs_mainline.json').write_text(json.dumps(t1, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
    (HERE / 'diff_vs_plan_process.json').write_text(json.dumps(t2, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
    (HERE / 'diff_tables.md').write_text(
        '# 合并后变体 20261207 的逐键差异\n\n## 对主线变体 20261206\n\n' + md(t1, 'mainline_20261206', 'merged_20261207') +
        '\n## 对独立进程变体 20261206_plan_process（12-05，现场树 20261205-1cf8fed 的同内容，仅外参路径不同）\n\n' +
        md(t2, 'plan_process_20261206', 'merged_20261207'), encoding='utf-8')
    print(OUT, len(t1), len(t2))
