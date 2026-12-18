"""Field variants of 2026-12-17 (night): the scissor lift merged into the latest field line (user "合到最新建新树").

From DIR (a field tree's outputs/workbench) reads single_carton.field_obsR_20261217_layout_lip{,_gemini335l,_gemini335l.calib-*}.json
(tree 20261217-af5a089) and writes single_carton.field_obsR_20261217_lift_latest{...}.json = the same
+ the scissor-lift settings of 2026-12-16 (docs/evidence/20261216_lift_field/make_variant.py: lift_control, site_layout.lift
  from the board's draw-wire height, site_layout.roles 20261216)
+ the third-layer settings of 2026-12-16 evening (docs/evidence/20261216_third_layer/make_variant.py: top-grip pull 12 cm then
  6 cm, transfer line coarse check, time share per carton).
Nothing else changes (checked). Usage: python make_variant.py DIR
"""
import importlib.util
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OLD = 'single_carton.field_obsR_20261217_layout_lip'
NEW = 'single_carton.field_obsR_20261217_lift_latest'
USER = 'User 2026-12-17 "合到最新建新树" (scissor lift + third layer merged into the field line of tree 20261217-af5a089)'


def _module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m


LIFT = _module(HERE.parent / '20261216_lift_field' / 'make_variant.py', 'lift_variant')
THIRD = _module(HERE.parent / '20261216_third_layer' / 'make_variant.py', 'third_layer_variant')


def variant(old):
    assert 'lift_control' not in old and old['site_layout']['lift'].get('source') is None, 'source already has the lift'
    new = THIRD.third_layer(LIFT.lift(old))
    changed = {k for k in set(old) | set(new) if old.get(k) != new.get(k)}
    assert changed == {'lift_control', 'site_layout', 'contact_search', 'transfer_line_coarse_check', 'target_time_share',
                       'field_variant_basis'}, changed
    sub = {k for k in set(old['site_layout']) | set(new['site_layout']) if old['site_layout'].get(k) != new['site_layout'].get(k)}
    assert sub == {'lift', 'roles'}, sub
    a, b = old['contact_search'], new['contact_search']
    assert {k for k in set(a) | set(b) if a.get(k) != b.get(k)} == {'top_contact'}
    a, b = a['top_contact'], b['top_contact']
    assert {k for k in set(a) | set(b) if a.get(k) != b.get(k)} == {'detach'}
    assert set(b['detach']) - set(a['detach']) == {'outward_clearance_m', 'outward_clearance_basis'}
    new['field_variant_basis'] = f'{old.get("field_variant_basis", "")}; then 2026-12-17: {USER} ({NEW})'
    return new


def build(d):
    d = Path(d)
    sources = [d / f'{OLD}.json', d / f'{OLD}_gemini335l.json'] + sorted(d.glob(f'{OLD}_gemini335l.calib-*.json'))
    out = []
    for src in sources:
        old = json.loads(src.read_text(encoding='utf-8'))
        o = d / src.name.replace(OLD, NEW); assert not o.exists(), o
        o.write_text(json.dumps(variant(old), ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
        if '.calib-' in src.name:   # the camera choice picks the calibration by this file's time
            st = src.stat(); os.utime(o, (st.st_atime, st.st_mtime))
        out.append(o.name)
    return out


if __name__ == '__main__':
    for n in build(sys.argv[1]):
        print(n)
