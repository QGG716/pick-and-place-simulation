#!/usr/bin/env python3
"""single_carton.field_obsR_20261209_rest_seam.json = direct_edge_nolock + geometry.resting_lower_policy +
geometry.measured_neighbour_seam_policy (user decision 2026-12-09 "修这两处包络（下层顶边、并排侧边）"). Nothing else (checked).
Usage: make_variant.py <direct_edge_nolock variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
assert 'variant_basis_20261209_nolock' in c and 'resting_lower_policy' not in c['geometry']
DECISION = ('User decision 2026-12-09 "修这两处包络（下层顶边、并排侧边）" after field job 9bfd2c65 (tree 20261209-a1fb97b): ')
c['geometry']['resting_lower_policy'] = dict(mode='LONE_FACE_ENVELOPE_FOOTPRINT_HEIGHTS_AT_UPPER_CENTRE', basis=DECISION + (
    'a lower carton seen only by its front face (1 mm placeholder depth) under a measured carton standing a few cm behind '
    'its front, and lower/upper faces leaning 2-5 deg, were not recognised as resting lowers: the lower stayed a measured '
    'obstacle whose hidden top edge, completed at the carton type, reached 15-34 mm into the carton on it. The lone face\'s '
    'resting footprint is its collision envelope\'s, the faces are compared at the upper\'s centre; tolerances unchanged. '
    'Also the continuous job\'s "carton resting on top" test (bottom row searched under the middle layer, job 86949658)'))
c['geometry']['measured_neighbour_seam_policy'] = dict(mode='MISSING_EDGE_AT_SEAM_BETWEEN_MEASURED_FACES', max_gap_m=0.02,
    basis=DECISION + ('side-by-side measured cartons 1-8 mm apart, the sides toward each other without a depth boundary '
                      '(missing boundary at the type, or only the neighbour-return cut with its pad) overlapped 6-16 mm at '
                      'rest; such a side ends at the middle of the gap between the two measured faces, never inside its '
                      'measured box; a side with a depth boundary is kept. max_gap_m 0.02 m is the implementer\'s value'))
c['variant_basis_20261209_rest_seam'] = ('single_carton.field_obsR_20261209_direct_edge_nolock.json + geometry.resting_lower_policy '
                                         '+ geometry.measured_neighbour_seam_policy (user decision 2026-12-09)')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['geometry', 'variant_basis_20261209_rest_seam'], changed
gchanged = sorted(k for k in set(c['geometry']) | set(old['geometry']) if c['geometry'].get(k) != old['geometry'].get(k))
assert gchanged == ['measured_neighbour_seam_policy', 'resting_lower_policy'], gchanged
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
print('changed keys:', changed, gchanged)
