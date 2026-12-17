"""Add top_grip_screening, configured_release_point_screen and top_grip_upper_arm_gate to the 2026-12-17 clipped-right
field variants.

User 2026-12-17 "开始改" on the proposal "候选按需生成、便宜的先做，再加上跳过配置释放点的带载检查" (field planning-latency
review of jobs 89134528 / 75f00297 / ccd5557e): the first two leave every decision unchanged. User 2026-12-17 "顶吸时，
关闭大臂门": the third removes the upper-arm gate for top-grip candidates (a criterion change). See README.md.

    python make_variant.py <tree>/outputs/workbench                    # the _top_lazy_nogate variants next to clipped_right
    python make_variant.py --one SOURCE.json TARGET.json [KEY,KEY]     # one config, optionally only the named switches
"""
import json
import os
import sys
from pathlib import Path

OLD = 'single_carton.field_obsR_20261217_clipped_right'
NEW = 'single_carton.field_obsR_20261217_top_lazy_nogate'
BASIS = ('User 2026-12-17 "开始改" on the field planning-latency review (jobs 89134528 / 75f00297 / ccd5557e: top grip '
         'spent 44 % of its planning in the endpoint screen; 158 candidates screened, the placement cap kept 10)')
SWITCHES = {
    'top_grip_screening': {
        'mode': 'PLACEMENT_BY_PLACEMENT_UNTIL_THE_CAP_IS_DECIDED',
        'basis': BASIS + ': top-grip candidates screened in generation order until the first max_placements clear TCP '
                 'positions are known; the cap keeps the same rows as after a full screen'},
    'configured_release_point_screen': {
        'mode': 'NOT_RUN_RELEASE_POINT_SEARCHED_PER_CANDIDATE',
        'basis': BASIS + ': under OBSERVATION_RELEASE_SEPARATE the screen\'s loaded check at the configured release '
                 'point only wrote a record; each candidate\'s release point is checked in the region later'},
    'top_grip_upper_arm_gate': {
        'mode': 'NOT_APPLIED_TO_TOP_GRIP_CANDIDATES',
        'basis': 'User 2026-12-17 "顶吸时，关闭大臂门": posture_preference.upper_arm_max_from_vertical_deg removes no approach '
                 'IK branch of a top-grip candidate and does not reject its pose-goal approach (recorded only); the posture '
                 'order, the arm-facing and wrist-cluster gates and every front-grip candidate unchanged'},
}


def with_switches(old, only=None):
    switches = {key: value for key, value in SWITCHES.items() if only is None or key in only}
    assert switches and not set(switches) & set(old)
    new = json.loads(json.dumps(old))
    new.update(json.loads(json.dumps(switches)))
    if 'field_variant_basis' in new:
        new['field_variant_basis'] += '; 2026-12-17 ' + ', '.join(sorted(switches))
    assert {key for key in set(old) | set(new) if old.get(key) != new.get(key)} <= set(switches) | {'field_variant_basis'}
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
    return [write(source, directory / source.name.replace(OLD, NEW)) for source in sources]


if __name__ == '__main__':
    if sys.argv[1] == '--one':
        print(write(sys.argv[2], sys.argv[3], sys.argv[4].split(',') if len(sys.argv) > 4 else None))
    else:
        for path in build(sys.argv[1]):
            print(path)
