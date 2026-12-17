"""Field variants of 2026-12-17 (night): collision permission pairs derived once, natively (user "按此方案做").

From DIR (a field tree's outputs/workbench) reads single_carton.field_obsR_20261217_clipped_right{,_gemini335l,
_gemini335l.calib-*}.json and writes single_carton.field_obsR_20261217_native_pairs{...}.json = the same +
allowed_pairs_derivation NATIVE_FROM_SPEC; nothing else changes (checked). Needs install/moveit-dev24
(native capability allowed_pairs_native_v1); the planner refuses an older worker at its start.
Usage: python make_variant.py DIR
"""
import json
import os
import sys
from pathlib import Path

OLD = 'single_carton.field_obsR_20261217_clipped_right'
NEW = 'single_carton.field_obsR_20261217_native_pairs'
DERIVATION = dict(mode='NATIVE_FROM_SPEC', basis=(
    'User decision 2026-12-17 "按此方案做", on the proposal (asked "“Python、C++ 两边各自推导、必须一致”这条有必要吗，能否只推导一次"): '
    'requests carry no allowed_pairs; the native worker derives them once from single_carton_contact, world and attachment '
    'by its unchanged rules (the same code that compared a carried list). Every collision permission, clearance and check '
    'is unchanged; the Python / C++ list comparison is dropped (evidence docs/evidence/20261217_native_pairs).'))


def build(d):
    d = Path(d)
    sources = [d / f'{OLD}.json', d / f'{OLD}_gemini335l.json'] + sorted(d.glob(f'{OLD}_gemini335l.calib-*.json'))
    out = []
    for src in sources:
        old = json.loads(src.read_text(encoding='utf-8')); new = json.loads(json.dumps(old))
        assert 'allowed_pairs_derivation' not in old
        new['allowed_pairs_derivation'] = DERIVATION
        new['field_variant_basis'] = f'{old.get("field_variant_basis", "")}; then 2026-12-17: pairs derived natively ({NEW})'
        assert {k for k in set(old) | set(new) if old.get(k) != new.get(k)} == {'allowed_pairs_derivation', 'field_variant_basis'}
        o = d / src.name.replace(OLD, NEW); assert not o.exists(), o
        o.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding='utf-8')
        if '.calib-' in src.name:
            st = src.stat(); os.utime(o, (st.st_atime, st.st_mtime))
        out.append(o.name)
    return out


if __name__ == '__main__':
    for n in build(sys.argv[1]):
        print(n)
