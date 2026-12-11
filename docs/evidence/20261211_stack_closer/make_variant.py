#!/usr/bin/env python3
"""single_carton.field_obsR_20261211_box233.json = belt_release + a third carton type 233 x 160 x 133 mm (user 2026-12-11:
"一是加入233×160×133mm 的箱"; the middle-layer cartons of job 51dcb764 round 4 measured 156 x 229 x 124 / 155 x 228 x 120 mm
and matched no type, so their pull took the largest extent).

geometry.missing_boundary_policy.carton_types gets LARGE_233 [0.233, 0.160, 0.133] after the two existing types (same face
match, tolerance and tie rules); geometry.max_carton_extent_m 0.23 -> 0.25 (233 mm + the 12 mm thickness check tolerance,
rounded up, as 0.23 was for 213 mm; implementer's value). Nothing else changes (checked).
Usage: make_variant.py <belt_release variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
assert 'variant_basis_20261211_belt_release' in c
g = c['geometry']; types = g['missing_boundary_policy']['carton_types']
assert [t['name'] for t in types['types']] == ['SMALL_175', 'LARGE_213'] and g['max_carton_extent_m'] == 0.23
types['types'].append(dict(name='LARGE_233', size_m=[0.233, 0.16, 0.133]))
types['basis'] += ('; user 2026-12-11 "一是加入233×160×133mm 的箱" (job 51dcb764 round 4, frame e0db8266: the middle-layer cartons '
                   'measured 156 x 229 x 124 and 155 x 228 x 120 mm, no type matched): LARGE_233 [0.233, 0.160, 0.133], same '
                   'face match and tolerances')
g['max_carton_extent_m'] = 0.25
g['max_carton_extent_basis'] = ('0.25 m = the largest type 233 mm + the thickness check tolerance 12 mm, rounded up '
                                '(implementer\'s value, user 2026-12-11 "一是加入233×160×133mm 的箱"); was 0.23 m for 213 mm (2026-12-08)')
c['variant_basis_20261211_box233'] = ('single_carton.field_obsR_20261211_belt_release.json + carton type LARGE_233 '
                                      '(user 2026-12-11 "一是加入233×160×133mm 的箱"); native install/moveit-dev21')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['geometry', 'variant_basis_20261211_box233'], changed
assert {k for k in g if g[k] != old['geometry'].get(k)} == {'missing_boundary_policy', 'max_carton_extent_m', 'max_carton_extent_basis'}
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
