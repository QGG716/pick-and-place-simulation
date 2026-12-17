"""Field variants of 2026-12-17 (night): cup lips may touch the site layout parts, record only (user "第 2 项选 a").

From DIR (a field tree's outputs/workbench) reads single_carton.field_obsR_20261217_layout_floor{,_gemini335l,_gemini335l.calib-*}.json
and writes single_carton.field_obsR_20261217_layout_lip{...}.json = the same + layout_lip_contact; nothing else changes (checked).
Needs the native worker with layout_lip_contact_record_only_v1 (install/moveit-dev22). The order fix (an unmeasured carton
at the same top height is not "resting on top") is code, always on.
Usage: python make_variant.py DIR
"""
import json
import os
import sys
from pathlib import Path

OLD = 'single_carton.field_obsR_20261217_layout_floor'
NEW = 'single_carton.field_obsR_20261217_layout_lip'
SETTING = dict(mode='CUP_LIPS_MAY_TOUCH_SITE_LAYOUT_RECORD_ONLY',
               basis='User decision 2026-12-17 "第 2 项选 a" (吸盘唇边对固定 layout 零件的间隙要求放宽), after field job 7d6819a1: '
                     'the top-grip approach to the fifth layer left carton passed cup lip part_006_lip 1.496 mm from side panel '
                     'layout_part_072 (1.5 mm required) on all six otherwise complete candidates. The terminal lip of every '
                     'connected cup may touch every site STEP layout part (category site_layout_cad) in every stage; cup bodies, '
                     'connectors, plates, the rest of the tool, the robot and the carried carton keep every rule; each sent path '
                     'is re-checked without it as a record only (*-layout-lip-contact.json). Native capability '
                     'layout_lip_contact_record_only_v1 (install/moveit-dev22).')


def build(d):
    d = Path(d)
    sources = [d / f'{OLD}.json', d / f'{OLD}_gemini335l.json'] + sorted(d.glob(f'{OLD}_gemini335l.calib-*.json'))
    out = []
    for src in sources:
        old = json.loads(src.read_text(encoding='utf-8')); new = json.loads(json.dumps(old))
        assert 'layout_lip_contact' not in old
        new['layout_lip_contact'] = SETTING
        new['field_variant_basis'] = f'{old.get("field_variant_basis", "")}; then 2026-12-17: layout_lip_contact ({NEW}, native dev22)'
        assert {k for k in set(old) | set(new) if old.get(k) != new.get(k)} == {'layout_lip_contact', 'field_variant_basis'}
        o = d / src.name.replace(OLD, NEW); assert not o.exists(), o
        o.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding='utf-8')
        if '.calib-' in src.name:
            st = src.stat(); os.utime(o, (st.st_atime, st.st_mtime))
        out.append(o.name)
    return out


if __name__ == '__main__':
    for n in build(sys.argv[1]):
        print(n)
