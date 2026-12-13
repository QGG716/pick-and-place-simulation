#!/usr/bin/env python3
"""Offline analysis variants (2026-12-13), never field configurations.

User 2026-12-13 "尝试缩短外拉、提前转身这两个办法" (the two options left open by docs/evidence/20261213_base_shift_y for the
top-layer right carton, whose 0.251 m straight pull breaks at 0.225 m / TCP x -0.284 m with the robot base 0.15 m along -X):

1. single_carton.field_obsR_20261213_box233_pull_short_analysis.json = _box233 + detach_outward_clearance_m [0.06, 0.02, 0.005]:
   the 6 cm straight pull stays the first profile; when its chain fails, the same straight pull with 2 cm, then 0.5 cm
   (the smallest the schema allows) beyond the carton's extent along the pull (the turn of the merged segment still not
   before that extent).
2. single_carton.field_obsR_20261213_box233_early_turn_analysis.json = _box233 + detach_transfer_early_turn
   TURN_AT_THE_PULL_EXTENT: after the OUTWARD profile, a profile OUTWARD_EARLY_TURN whose straight LIN ends at the extent and
   whose turn starts there (corner extrapolated in joint space by 6 / 3 / 1.5 cm of further pull).
"""
import copy
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
W = ROOT / 'outputs/workbench'
BASE = W / 'single_carton.field_obsR_20261211_box233.json'
USER = '用户 2026-12-13 "尝试缩短外拉、提前转身这两个办法"'


def main():
    base = json.loads(BASE.read_text())
    a = copy.deepcopy(base)
    a['detach_outward_clearance_m'] = [0.06, 0.02, 0.005]
    a['detach_outward_clearance_basis'] = (
        f'Offline analysis only ({USER}): the 6 cm clearance of the user decision 2026-12-07 "矮箱的余量定 6 cm" stays the '
        'first straight profile; when its chain fails, 2 cm, then 0.5 cm (the schema minimum, about "only the extent along '
        'the pull") beyond the carton\'s extent along the pull (implementer\'s values). Never a field configuration.')
    b = copy.deepcopy(base)
    b['detach_transfer_early_turn'] = dict(mode='TURN_AT_THE_PULL_EXTENT', basis=(
        f'Offline analysis only ({USER}): after the straight OUTWARD profile, a profile whose LIN pulls the carton out by its '
        'extent along the pull only and whose turn into the transfer starts at that point (the corner extrapolated in joint '
        'space by 6 / 3 / 1.5 cm of further pull; implementer\'s construction). Supersedes there the 12-02 rule "the turn '
        '2 / 1 / 0.5 cm before the end of the pull". Never a field configuration.'))
    for name, c in (('pull_short', a), ('early_turn', b)):
        out = W / f'single_carton.field_obsR_20261213_box233_{name}_analysis.json'
        out.write_text(json.dumps(c, ensure_ascii=False, indent=2) + '\n')
        print(out.relative_to(ROOT))


if __name__ == '__main__':
    main()
