"""Add the three 2026-12-18 switches (items 2, 3, 5 of the 2026-12-17 review) to the _top_lazy_nogate field variants.

User 2026-12-17 "明天凌晨0点30分，开始改'回顾中发现、还没有任何会话做的事'，去改这里面的2、3、5这3条":
- item 2: continuous_job.target_order.unresolved_top_face (docs/evidence/20261218_unresolved_top_face)
- item 3: continuous_job.batch.preplan_early_end (docs/evidence/20261218_preplan_early_end)
- item 5: release_region_point_dispatch (this folder)
Each is an explicit switch, default off; this script only writes new dated variants next to the old ones.

    python make_variant.py <tree>/outputs/workbench                    # the _order_preplan_window variants next to _top_lazy_nogate
    python make_variant.py --one SOURCE.json TARGET.json [KEY,KEY]     # one config, optionally only the named switches
"""
import json
import os
import sys
from pathlib import Path

OLD = 'single_carton.field_obsR_20261217_top_lazy_nogate'
NEW = 'single_carton.field_obsR_20261218_order_preplan_window'
BASIS = 'User 2026-12-17 "明天凌晨0点30分，开始改\'回顾中发现、还没有任何会话做的事\'，去改这里面的2、3、5这3条"'
SWITCHES = {
    'unresolved_top_face': {
        'mode': 'TOP_FACE_FOOTPRINT_NOT_EXTRUDED_HORIZONTALLY',
        'basis': BASIS + ' item 2: an unmeasured carton seen by its top face (normal within 45 deg of vertical) takes its face '
                 'footprint in the target order instead of a 0.40 m horizontal extrusion along the fit noise of its normal'},
    'preplan_early_end': {
        'mode': 'NO_NEW_WORK_ONCE_THE_OMPL_FALLBACK_CANNOT_START',
        'basis': BASIS + ' item 3 (job ccd5557e batch 2: the arm waited 9.5 s at the release pose for a preplan that ended '
                 'OMPL_FALLBACK_NOT_STARTED): no new target, screening or candidate chain once the native time left is below '
                 'the OMPL fallback budget'},
    'release_region_point_dispatch': {
        'mode': 'IN_ORDER_WINDOW',
        'batches_first': 4,
        'basis': BASIS + ' item 5 (job ec31040a layer-5 left carton: 188 release points, 26.7 s): after the first 4 batches '
                 '(points 1-12 as before) points screened as workers free up and used in point order; the same rows, chosen '
                 'point, plan and failure reasons (offline: 0.1-0.5 s less on 19-176-point screens, unchanged up to 12)'},
}


def with_switches(old, only=None):
    keys = [k for k in SWITCHES if only is None or k in only]
    assert keys
    new = json.loads(json.dumps(old))
    job = new.setdefault('continuous_job', {})
    if 'unresolved_top_face' in keys:
        order = job.get('target_order')
        assert isinstance(order, dict) and 'unresolved_top_face' not in order
        order['unresolved_top_face'] = dict(SWITCHES['unresolved_top_face'])
    if 'preplan_early_end' in keys:
        batch = job.get('batch')
        assert isinstance(batch, dict) and 'preplan_early_end' not in batch
        assert new.get('deadline_ompl_fallback', 'NOT_STARTED_WHEN_SHORT') == 'NOT_STARTED_WHEN_SHORT'
        batch['preplan_early_end'] = dict(SWITCHES['preplan_early_end'])
    if 'release_region_point_dispatch' in keys:
        assert 'release_region_point_dispatch' not in new
        new['release_region_point_dispatch'] = dict(SWITCHES['release_region_point_dispatch'])
    if 'field_variant_basis' in new:
        new['field_variant_basis'] += '; 2026-12-18 ' + ', '.join(keys)
    changed = {key for key in set(old) | set(new) if old.get(key) != new.get(key)}
    assert changed <= {'continuous_job', 'release_region_point_dispatch', 'field_variant_basis'}
    for key in ('target_order', 'batch'):
        a, b = (old.get('continuous_job') or {}).get(key) or {}, (new.get('continuous_job') or {}).get(key) or {}
        assert {k for k in set(a) | set(b) if a.get(k) != b.get(k)} <= {'unresolved_top_face', 'preplan_early_end'}
    return new


def write(source, target, only=None):
    source, target = Path(source), Path(target)
    if target.exists():
        raise FileExistsError(target)
    target.write_text(json.dumps(with_switches(json.loads(source.read_text(encoding='utf-8')), only), ensure_ascii=False, indent=1),
                      encoding='utf-8')
    if '.calib-' in source.name:
        stat = source.stat()
        os.utime(target, (stat.st_atime, stat.st_mtime))
    return target


def build(directory):
    directory = Path(directory)
    sources = [directory / f'{OLD}.json', directory / f'{OLD}_gemini335l.json']
    sources += sorted(directory.glob(f'{OLD}_gemini335l.calib-*.json'))
    return [write(source, directory / source.name.replace(OLD, NEW)) for source in sources if source.is_file()]


if __name__ == '__main__':
    if sys.argv[1] == '--one':
        print(write(sys.argv[2], sys.argv[3], sys.argv[4].split(',') if len(sys.argv) > 4 else None))
    else:
        for path in build(sys.argv[1]):
            print(path)
