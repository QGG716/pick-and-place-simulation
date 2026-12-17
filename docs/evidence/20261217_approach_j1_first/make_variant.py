"""Field variants of 2026-12-17 (after job ec31040a): approach J1 first, the via passed without a stop (user "用a").

From DIR (a field tree's outputs/workbench) reads single_carton.field_obsR_20261217_gate60{,_gemini335l,_gemini335l.calib-*}.json
and writes single_carton.field_obsR_20261217_j1_first{...}.json = the same + approach_via_point J1_AND_WRIST_FIRST +
via_blend BLEND_THROUGH_VIAS with without_blend NOT_USED; nothing else changes (checked).
Usage: python make_variant.py DIR
"""
import json
import os
import sys
from pathlib import Path

OLD = 'single_carton.field_obsR_20261217_gate60'
NEW = 'single_carton.field_obsR_20261217_j1_first'
WHY = ('User decision 2026-12-17 "用a" after field job ec31040a (tree 20261217-6944926, fifth layer): the direct approach from '
       'the observation start (J1 98 deg) to the top grip of the middle / left carton (J1 6 / 22 deg) passed a rigid cup part '
       '1.490-1.498 mm from left side panel layout_part_072 at J1 70-75 deg (1.5 mm required); OMPL found no path in 5 s on '
       'any of the four (also without the 1 mm search reserve). ')
VIA = dict(mode='J1_AND_WRIST_FIRST', via_wrist='AT_START_FIRST',
           basis=WHY + 'A blocked direct approach line is tried through the via "J1 and wrist at the target, upper arm and forearm '
                       'as at the start" (then tilted back in 5 deg steps), each leg screened as before; via_wrist AT_START_FIRST tries '
                       'first the vias with only J1 turned (wrist as at the start: turning the wrist at the start posture brought '
                       'the tool within 5 mm of link_2 in the offline replay); supersedes for this variant '
                       'the 2026-12-02 code default DISABLED ("接近段...搞成两段式也不可取").')
BLEND = dict(mode='BLEND_THROUGH_VIAS', fractions=[0.4, 0.2, 0.1], without_blend='NOT_USED',
             basis=WHY + 'The corner at the via is rounded (Bezier in joint space, screened as one path, time-optimal, the arm '
                         'does not stop); when no rounded corner passes, the via path is not used (2026-12-10 "到后倒点停一下，'
                         '这不可接受") and the direct request and its fallbacks follow. Fractions are the implementer\'s values.')


def build(d):
    d = Path(d)
    sources = [d / f'{OLD}.json', d / f'{OLD}_gemini335l.json'] + sorted(d.glob(f'{OLD}_gemini335l.calib-*.json'))
    out = []
    for src in sources:
        old = json.loads(src.read_text(encoding='utf-8')); new = json.loads(json.dumps(old))
        assert 'approach_via_point' not in old and 'via_blend' not in old
        new['approach_via_point'] = VIA; new['via_blend'] = BLEND
        new['field_variant_basis'] = f'{old.get("field_variant_basis", "")}; then 2026-12-17: approach J1 first, via blended ({NEW})'
        assert {k for k in set(old) | set(new) if old.get(k) != new.get(k)} == {'approach_via_point', 'via_blend', 'field_variant_basis'}
        o = d / src.name.replace(OLD, NEW); assert not o.exists(), o
        o.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding='utf-8')
        if '.calib-' in src.name:
            st = src.stat(); os.utime(o, (st.st_atime, st.st_mtime))
        out.append(o.name)
    return out


if __name__ == '__main__':
    for n in build(sys.argv[1]):
        print(n)
