"""Field variants of 2026-12-17 (after job 0869155c): upper-arm gate 45 -> 60 deg (user "按这两条改，大臂门可适当放宽").

From DIR (a field tree's outputs/workbench) reads single_carton.field_obsR_20261217_top_one{,_gemini335l,_gemini335l.calib-*}.json
and writes single_carton.field_obsR_20261217_gate60{...}.json = the same + posture_preference.upper_arm_max_from_vertical_deg 60
(was the code default 45, 2026-11-25 "偏竖直 >45° 不尝试"); nothing else changes (checked). The top placement cap after the
screen and the other-face world / per-target refusal fixes are code (always on). Native dev23 unchanged.
Usage: python make_variant.py DIR
"""
import json
import os
import sys
from pathlib import Path

OLD = 'single_carton.field_obsR_20261217_top_one'
NEW = 'single_carton.field_obsR_20261217_gate60'
GATE = 60.0
NOTE = ('; USER_DECISION_2026_12_17 "按这两条改，大臂门可适当放宽" (job 0869155c: every top-grip placement with 10-12 sealing cups '
        'on the fifth-layer middle carton needed the upper arm 50.3-52.7 deg from vertical at the approach end, all removed by '
        'the 45 deg gate): upper_arm_max_from_vertical_deg 60 (implementer\'s value)')


def build(d):
    d = Path(d)
    sources = [d / f'{OLD}.json', d / f'{OLD}_gemini335l.json'] + sorted(d.glob(f'{OLD}_gemini335l.calib-*.json'))
    out = []
    for src in sources:
        old = json.loads(src.read_text(encoding='utf-8')); new = json.loads(json.dumps(old))
        pp = new['posture_preference']
        assert pp.get('upper_arm_max_from_vertical_deg') in (None, 45.0)
        pp['upper_arm_max_from_vertical_deg'] = GATE; pp['basis'] = pp['basis'] + NOTE
        new['field_variant_basis'] = f'{old.get("field_variant_basis", "")}; then 2026-12-17: upper-arm gate 60 deg ({NEW})'
        assert {k for k in set(old) | set(new) if old.get(k) != new.get(k)} == {'posture_preference', 'field_variant_basis'}
        o = d / src.name.replace(OLD, NEW); assert not o.exists(), o
        o.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding='utf-8')
        if '.calib-' in src.name:
            st = src.stat(); os.utime(o, (st.st_atime, st.st_mtime))
        out.append(o.name)
    return out


if __name__ == '__main__':
    for n in build(sys.argv[1]):
        print(n)
