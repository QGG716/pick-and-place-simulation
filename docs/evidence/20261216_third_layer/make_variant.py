"""Field variants of 2026-12-16 evening, third layer (user "真机跑了一次…二是第三层没规划出来", then "先只修第三层"):

each scissor-lift variant (…_eight_lift.json, …_eight_lift_gemini335l.json and its calibrated copies .calib-<session>.json)
+ three settings, nothing else (checked below):
- contact_search.top_contact.detach.outward_clearance_m [0.12, 0.06]: a top-gripped carton is pulled out 12 cm beyond its
  extent first, then the 6 cm of before;
- transfer_line_coarse_check: 24 samples of a transfer line before its full check (same verdict);
- target_time_share: each carton but the last gets at most its equal share of the 90 s.
Usage: python make_variant.py SOURCE_DIR OUTPUT_DIR (the source files are only read).
"""
import json
import sys
from pathlib import Path

USER = '用户 2026-12-16 "真机跑了一次，一是每箱规划时间长，二是第三层没规划出来" -> "先只修第三层" (job 587bd756 round 4, task 06e49d08)'
OLD, NEW = 'single_carton.field_obsR_20261216_eight_lift', 'single_carton.field_obsR_20261216_third_layer'


def third_layer(c):
    c = json.loads(json.dumps(c))
    c['contact_search']['top_contact']['detach'].update(
        outward_clearance_m=[0.12, 0.06],
        outward_clearance_basis=f'{USER}: turned after a 6 cm pull, the left carton\'s back corner swung back behind the fourth '
                                'layer\'s front (x -0.50) below its top. Kinematics of the 21 tried transverse-belt points: 1 clear with '
                                '6 cm, 12 with 12-14 cm, 14-18 with 16-21 cm; 12 cm first is the implementer\'s value, the 6 cm of before second.')
    c['transfer_line_coarse_check'] = dict(
        mode='DENSE_SAMPLES_SUBSET_FIRST', states=24,
        basis=f'{USER}: lines failing late on the path cost 3.5-9.8 s each before their rejection (about 2.3 ms per checked state). '
              'The samples are among those of the full check, so the verdict is the same; 24 is the implementer\'s value.')
    c['target_time_share'] = dict(
        mode='EQUAL_SHARE_PER_CARTON',
        basis=f'{USER}: the left carton used the whole 90 s and the right one was never started. The last carton keeps all that is left.')
    c['field_variant_basis'] = f'{USER}: longer top-grip pull, coarse transfer line check, time share per carton. Source: ' + str(c.get('field_variant_basis', ''))
    return c


def check(a, b):
    b = json.loads(json.dumps(b))
    assert [b.pop(k) for k in ('transfer_line_coarse_check', 'target_time_share')]
    for k in ('outward_clearance_m', 'outward_clearance_basis'):
        del b['contact_search']['top_contact']['detach'][k]
    b['field_variant_basis'] = a.get('field_variant_basis')
    assert {k: v for k, v in b.items() if v is not None or k in a} == a, 'the variant differs in more than the three settings'


def main(source, out):
    files = sorted(Path(source).glob(OLD + '*.json'))
    assert files, f'no {OLD}*.json in {source}'
    for f in files:
        a = json.loads(f.read_text(encoding='utf-8')); b = third_layer(a); check(a, b)
        target = Path(out) / f.name.replace(OLD, NEW, 1)
        target.write_text(json.dumps(b, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
        print(target)


if __name__ == '__main__':
    main(*sys.argv[1:3])
