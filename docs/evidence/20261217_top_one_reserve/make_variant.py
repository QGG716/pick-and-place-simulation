"""Field variants of 2026-12-17 (late night): one top-grip placement, 1 mm more from the layout in the approach search
(user "第 1 项照改，选 a" on job 9803857e).

From DIR (a field tree's outputs/workbench) reads single_carton.field_obsR_20261217_layout_lip{,_gemini335l,_gemini335l.calib-*}.json
and writes single_carton.field_obsR_20261217_top_one{...}.json = the same + contact_search.top_contact.placement.max_placements 1
+ approach_search_layout_reserve 1 mm; nothing else changes (checked). Needs the native worker with search_object_reserve_v1
(install/moveit-dev23).
Usage: python make_variant.py DIR
"""
import json
import os
import sys
from pathlib import Path

OLD = 'single_carton.field_obsR_20261217_layout_lip'
NEW = 'single_carton.field_obsR_20261217_top_one'
PLACEMENTS_BASIS = ('User decision 2026-12-17 "第 1 项照改" on field job 9803857e: the fifth-layer middle carton had 30 top-grip '
                    'candidates (15 sealing counts x 2 J6 orientations) with the same approach, 4 searched before the 90 s '
                    'deadline; as 2026-11-25 "吸盘就只要一种选项", only the placement with the most sealing cups (nearest the '
                    'J1 axis among those), with every long-side direction found there (the two J6 orientations).')
RESERVE = dict(mode='APPROACH_SEARCH_KEEPS_MORE_FROM_SITE_LAYOUT', reserve_m=0.001,
               basis='User decision 2026-12-17 "选 a" on field job 9803857e: every searched top-grip approach passed the rigid '
                     'cup part 1.492-1.498 mm from left side panel layout_part_072 and was refused by the 1.5 mm sent-path audit '
                     '(OMPL keeps its states just above the limit, its coarser path then dips below). In the approach stage the '
                     'native search keeps 1.5 + 1.0 = 2.5 mm from every site STEP layout part; the sent-path audit keeps 1.5 mm. '
                     'Native capability search_object_reserve_v1 (install/moveit-dev23).')


def build(d):
    d = Path(d)
    sources = [d / f'{OLD}.json', d / f'{OLD}_gemini335l.json'] + sorted(d.glob(f'{OLD}_gemini335l.calib-*.json'))
    out = []
    for src in sources:
        old = json.loads(src.read_text(encoding='utf-8')); new = json.loads(json.dumps(old))
        place = new['contact_search']['top_contact']['placement']
        assert 'max_placements' not in place and 'approach_search_layout_reserve' not in old
        place.update(max_placements=1, max_placements_basis=PLACEMENTS_BASIS)
        new['approach_search_layout_reserve'] = RESERVE
        new['field_variant_basis'] = f'{old.get("field_variant_basis", "")}; then 2026-12-17: one top placement + approach search reserve ({NEW}, native dev23)'
        assert {k for k in set(old) | set(new) if old.get(k) != new.get(k)} == {'contact_search', 'approach_search_layout_reserve', 'field_variant_basis'}
        o = d / src.name.replace(OLD, NEW); assert not o.exists(), o
        o.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding='utf-8')
        if '.calib-' in src.name:
            st = src.stat(); os.utime(o, (st.st_atime, st.st_mtime))
        out.append(o.name)
    return out


if __name__ == '__main__':
    for n in build(sys.argv[1]):
        print(n)
