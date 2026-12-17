"""Field variants of 2026-12-17: the start check is taken out (user "去掉“起点检查”").

From DIR (a field tree's outputs/workbench) reads single_carton.field_obsR_20261216_fast_cycle.json (D435i), its Gemini
335L twin and every calibrated Gemini copy <gemini stem>.calib-<session>.json, and writes next to them
single_carton.field_obsR_20261217_no_start_check{,_gemini335l,_gemini335l.calib-<session>}.json: the same file with
start_joint_check DISABLED_BY_USER and its basis; nothing else changes (checked). A calibrated copy keeps its source's
modification time (tools/field_camera.py takes the newest calibration).
Usage: python make_variant.py DIR
"""
import json
import os
import sys
from pathlib import Path

OLD = 'single_carton.field_obsR_20261216_fast_cycle'
NEW = 'single_carton.field_obsR_20261217_no_start_check'
BASIS = ('User decision 2026-12-17 "去掉“起点检查”" (field job 8fc154b3 of tree 20261217-86fb39c: the second-layer carton '
         'was planned; the arm, still settling after the empty return (arrival rule LAST_COMMAND_SENT_TRACKING), drifted from '
         '0.015 deg at the job\'s start check to beyond 0.02 deg at the execution process\'s, which refused '
         'START_CHANGED_REPLAN_REQUIRED and the job ended). The 0.02 deg start tolerance is not applied by the job, the cycle '
         'or the execution process; the 0.5 deg hard cap stays (implementer\'s reading: it is the "non-waivable" cap of '
         '2026-11-19 and keeps the first command within 0.5 deg of the arm); fresh, enabled, alarm-free and stationary '
         '(velocity) live joints are still required. Supersedes AGENTS 11-16 section 6 "start-joint check is ENABLED" for '
         'the continuous job under this setting.')


def variant(c):
    c = json.loads(json.dumps(c))
    c['start_joint_check'] = 'DISABLED_BY_USER'
    c['start_joint_check_basis'] = BASIS
    c['field_variant_basis'] = f'{c.get("field_variant_basis", "")}; then 2026-12-17: start_joint_check DISABLED_BY_USER ({NEW})'
    return c


def build(d):
    d = Path(d)
    sources = [d / f'{OLD}.json', d / f'{OLD}_gemini335l.json'] + sorted(d.glob(f'{OLD}_gemini335l.calib-*.json'))
    written = []
    for src in sources:
        old = json.loads(src.read_text(encoding='utf-8'))
        new = variant(old)
        assert {k for k in set(old) | set(new) if old.get(k) != new.get(k)} <= {'start_joint_check', 'start_joint_check_basis',
                                                                                'field_variant_basis'}
        out = d / src.name.replace(OLD, NEW)
        assert not out.exists(), out
        out.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding='utf-8')
        if '.calib-' in src.name:
            st = src.stat(); os.utime(out, (st.st_atime, st.st_mtime))
        written.append(out.name)
    return written


if __name__ == '__main__':
    for name in build(sys.argv[1]):
        print(name)
