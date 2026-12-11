#!/usr/bin/env python3
"""single_carton.field_obsR_20261211_box233_top_front.json = box233_top + contact_search.top_contact.detach (offline what-if,
implementer's proposal pending the user, 2026-12-11): a top-gripped carton is first pulled out horizontally along its
measured front (the side facing the robot, open in front of the stack) by its envelope extent along it + the first
outward clearance (0.06 m, user 2026-12-07 "矮箱的余量定 6 cm"), rising 1 cm (the outward rise of a front pull, D5 5.7);
the other detach profiles follow unchanged. Reason (sweep of 2026-12-11): after a top grip the lifts of 5-8 cm leave the
16 cm carton beside its untaken neighbour, and a lift of its full height puts the vertical tool beyond reach.
Usage: make_top_front_variant.py <box233_top variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
top = c['contact_search']['top_contact']
assert 'variant_basis_20261211_box233_top' in c and 'detach' not in top
top['detach'] = dict(mode='HORIZONTAL_ALONG_THE_MEASURED_FRONT_FIRST', rise_m=0.01,
                     basis=('Implementer\'s proposal 2026-12-11, offline only, pending the user: the second-layer cartons of job '
                            '51dcb764 face the robot with an open front; a top grip then slides the carton out along that front '
                            '(extent along it + 0.06 m, rise 1 cm, as a front pull) before the unchanged profiles'))
c['variant_basis_20261211_box233_top_front'] = ('single_carton.field_obsR_20261211_box233_top.json + contact_search.top_contact.detach '
                                                '(offline what-if, implementer\'s proposal pending the user); native install/moveit-dev21')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['contact_search', 'variant_basis_20261211_box233_top_front'], changed
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
