"""Field variants of 2026-12-17 (later): a mask over two stacked cartons is cut at their seam (user "方案 1：按接缝切开").

From DIR (a field tree's outputs/workbench) reads single_carton.field_obsR_20261217_no_start_check.json (D435i), its Gemini
335L twin and every calibrated Gemini copy, and writes next to them single_carton.field_obsR_20261217_stack_split{,_gemini335l,
_gemini335l.calib-<session>}.json: the same file with geometry.stacked_mask_split; nothing else changes (checked). A
calibrated copy keeps its source's modification time (tools/field_camera.py takes the newest calibration).
Usage: python make_variant.py DIR
"""
import json
import os
import sys
from pathlib import Path

OLD = 'single_carton.field_obsR_20261217_no_start_check'
NEW = 'single_carton.field_obsR_20261217_stack_split'
SPLIT = dict(mode='SPLIT_AT_HORIZONTAL_SEAM_WHEN_FRONT_TALLER_THAN_A_CARTON',
             basis='User decision 2026-12-17 "方案 1：按接缝切开" (field job 6c9672cc, frame d409d628: the fourth layer\'s middle '
                   'carton shared one mask with the carton below, front 0.291 m high, refused MASK_MIXED_NEIGHBOR_OR_NONCUBOID; '
                   'the layer stopped). A front toward the robot higher than max_carton_extent_m + 12 mm with a horizontal '
                   'RGB seam (>= 3 x the median gradient, 0.10 m below its top or lower) is cut there: the upper part keeps '
                   'the detection, the lower part is appended as a new one. Constants are the implementer\'s '
                   '(stacked_mask_split.py; 13 cuts on 77 saved frames of 12-12..12-17, all two stacked fronts).')


def variant(c):
    c = json.loads(json.dumps(c))
    c['geometry']['stacked_mask_split'] = SPLIT
    c['field_variant_basis'] = f'{c.get("field_variant_basis", "")}; then 2026-12-17: geometry.stacked_mask_split ({NEW})'
    return c


def build(d):
    d = Path(d)
    sources = [d / f'{OLD}.json', d / f'{OLD}_gemini335l.json'] + sorted(d.glob(f'{OLD}_gemini335l.calib-*.json'))
    written = []
    for src in sources:
        old = json.loads(src.read_text(encoding='utf-8'))
        new = variant(old)
        assert {k for k in set(old) | set(new) if old.get(k) != new.get(k)} <= {'geometry', 'field_variant_basis'}
        assert {k for k in set(old['geometry']) | set(new['geometry']) if old['geometry'].get(k) != new['geometry'].get(k)} == {'stacked_mask_split'}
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
