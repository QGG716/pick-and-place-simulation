#!/usr/bin/env python3
"""single_carton.field_obsR_20261211_box233_top.json = box233 + contact_search.top_contact (offline what-if, user 2026-12-11
"二是尝试把箱堆拉近后，再测试第二层的顶吸和第一层的正吸"; earlier the same day "0号和1号可以尝试顶吸，吸具的长边平行于x轴或y轴都行").

top_contact (ported from the transverse branch a2137ed, user 2026-12-09 "加入顶吸"): a carton bound to its measured top face
(replay tool --top-grip, top_grip.rebind_to_top_face) is gripped with the connected cup array centred on that face, its
long side along the face's longer side, pointing +Y or -Y (then +X / -X, used when the face's longer side is along X);
top normal within 20 deg of +Z (implementer's value). Cartons not rebound keep the front-face rules unchanged. Not a
field variant: the top face binding is an offline step of the replay tool.
Usage: make_top_variant.py <box233 variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
assert 'variant_basis_20261211_box233' in c and 'top_contact' not in c['contact_search']
c['contact_search']['top_contact'] = dict(
    mode='TOP_FACE_CENTER_LONG_SIDE_ALONG_FACE_LENGTH', long_side_toward=['+Y', '-Y', '+X', '-X'], max_normal_from_z_deg=20,
    basis=('User 2026-12-11 on job 51dcb764 round 4: "0号和1号可以尝试顶吸，吸具的长边平行于x轴或y轴都行", then "尝试把箱堆拉近后，'
           '再测试第二层的顶吸" (第二层 = "顶层下面的那一层", the 0/1 layer): the cup array centred on the measured top face, '
           'its long side along the face\'s longer side; offline what-if, the carton bound to its top by the replay tool'))
c['variant_basis_20261211_box233_top'] = ('single_carton.field_obsR_20261211_box233.json + contact_search.top_contact, offline '
                                          'what-if only (user 2026-12-11 "再测试第二层的顶吸"); native install/moveit-dev21')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['contact_search', 'variant_basis_20261211_box233_top'], changed
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
