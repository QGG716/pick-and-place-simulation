#!/usr/bin/env python3
"""single_carton.field_obsR_20261210_neighbour_detach.json = rest_seam + payload_neighbour_contact (user decision 2026-12-10
"脱垛段允许被抓箱与其临箱接触，这可以解决重叠、相交的问题。现实中的箱子，是不可能出现重叠、相交的"). Nothing else (checked).
Needs the native capability payload_neighbour_record_only_v1 (install/moveit-dev21).
Usage: make_variant.py <rest_seam variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
assert 'variant_basis_20261209_rest_seam' in c and 'payload_neighbour_contact' not in c
c['payload_neighbour_contact'] = dict(mode='PAYLOAD_NEIGHBOUR_CONTACT_DETACH_RECORD_ONLY', reach_m=0.02, basis=(
    'User decision 2026-12-10 "脱垛段允许被抓箱与其临箱接触，这可以解决重叠、相交的问题。现实中的箱子，是不可能出现重叠、相交的" '
    '(offline replays of the 2026-12-09 field frames: 4 of 16 unplanned cartons refused at rest by an overlap / intersection '
    'with another measured carton - the lower carton behind 13-18 mm into the back corner, a side-by-side neighbour 25 mm '
    'from a mask leak - and one in the detach by a seam piece of the neighbour\'s returns): in the detach stage only, the '
    'carried carton vs measured cartons, clipped adjacent-contact pieces, unresolved carton volumes and neighbour shadows '
    'within reach_m of its envelope at rest is allowed and recorded (detach sent path re-checked without it); robot, tool '
    'and cups keep every rule; other stages unchanged. reach_m 0.02 m is the implementer\'s value'))
c['variant_basis_20261210_neighbour_detach'] = ('single_carton.field_obsR_20261209_rest_seam.json + payload_neighbour_contact '
                                                '(user decision 2026-12-10); native install/moveit-dev21')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['payload_neighbour_contact', 'variant_basis_20261210_neighbour_detach'], changed
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
print('changed keys:', changed)
