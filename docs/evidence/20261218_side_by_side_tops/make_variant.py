"""Add geometry.resting_lower_policy.side_by_side_top_difference_m 0.03 to field variants, in place
(user 2026-12-18 "按这个改"; field job d2897573 round 9, tree 20261218-f09c4b1, stop frame a7aece1c: three bottom cartons
seen by their top faces only, tops -0.151 / -0.152 / -0.151 m, chained as resting on each other, the layer stopped
LAYER_STOPPED_AT_UNMEASURED_CARTON). Usage: python make_variant.py CONFIG.json [...]"""
import json
import sys

BASIS = ('User 2026-12-18 "按这个改" on the proposal "两个箱子顶面高度差小于 3 cm 时，算并排，不算叠放" (field job d2897573 '
         'round 9, tree 20261218-f09c4b1: bottom cartons seen by their top faces only were chained as resting on each other; '
         'the smallest carton type is 113 mm tall, a carton really resting on another has its top >= 11 cm higher)')

for path in sys.argv[1:]:
    c = json.load(open(path))
    policy = c['geometry']['resting_lower_policy']
    policy.update(side_by_side_top_difference_m=0.03, side_by_side_basis=BASIS)
    c['variant_basis_20261218_side_by_side_tops'] = BASIS
    json.dump(c, open(path, 'w'), ensure_ascii=False, indent=2)
    print(path)
