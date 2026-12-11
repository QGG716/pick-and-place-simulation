#!/usr/bin/env python3
"""single_carton.field_obsR_20261211_belt_release.json = speed_half + release_pose.transverse_belts (user 2026-12-11 on
round 4 of job 51dcb764: "二是0号和1号可以放横带，两条短的，平行于y轴的传送带，都是横带").

The two belts are the STEP bodies of the site layout (layout 20261127.stp, CAD design transform of the field configuration):
layout_part_356 (BAS01-B200-L300 belt) and layout_part_387 (BAS01-B200-L250 belt), their base_link bounds from the
derived manifest; both sit on the lift top plate, so their surface is at the CAD bound plus the configured site lift
h_m (-0.046 m, "用行程最高 300 mm"). Nothing else changes (checked).
Usage: make_variant.py <speed_half variant> <output>
"""
import json
import sys
from pathlib import Path

import numpy as np

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
assert 'variant_basis_20261211_speed_half' in c and 'transverse_belts' not in c['release_pose']
layout = c['site_layout']; h = float(layout['lift']['h_m'])
manifest = json.load(open(layout['manifest'], encoding='utf-8'))
# T_base_layout of the CAD design transform (the same as layout-registration.json of every field record of this layout)
from unloading_sim.workbench.single_carton import site_layout as SL  # noqa: E402
lay = SL.load_layout(c, '.')
reg_T = np.asarray(lay['identity']['T_base_layout'], float)


def base_bounds(part):
    lo, hi = np.asarray(part['bounds_m'][0], float), np.asarray(part['bounds_m'][1], float)
    pts = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    w = (reg_T[:3, :3] @ pts.T).T + reg_T[:3, 3]
    return w.min(0), w.max(0)


parts = {p['id']: p for p in manifest['parts']}
belts = []
for pid, kind in (('layout_part_356', 'BAS01-B200-L300'), ('layout_part_387', 'BAS01-B200-L250')):
    p = parts[pid]; assert kind in (p.get('body_name') or ''), (pid, p.get('body_name'))
    lo, hi = base_bounds(p)
    belts.append(dict(id=pid, x_m=[round(float(lo[0]), 4), round(float(hi[0]), 4)], y_m=[round(float(lo[1]), 4), round(float(hi[1]), 4)],
                      top_z_m=round(float(hi[2]) + h, 4),
                      geometry_basis=(f'STEP body {kind} ({pid}) of {Path(layout["manifest"]).parent.name}, base_link bounds of the CAD '
                                      f'design transform; surface = CAD top {hi[2]:.4f} m + site lift h_m {h} m (on the lift top plate)')))
rp = c['release_pose']
rp['transverse_belts'] = dict(
    mode='AFTER_THE_LONGITUDINAL_REGION', belts=belts, step_m=0.02, reserve_m=0.01,
    basis=('User 2026-12-11 on round 4 of job 51dcb764 (tree 20261211-06a8427, cartons 0 and 1 without a plan): "二是0号和1号可以'
           '放横带，两条短的，平行于y轴的传送带，都是横带". After every point of position_region (the longitudinal belt) the release '
           'may be over layout_part_356 or layout_part_387: grid 2 cm, belt centre first, the carried carton\'s footprint inside '
           'the belt shrunk by 1 cm on every side (implementer\'s values); release height, lowering, edge alignment and every '
           'check unchanged (start_height_m 0.20 m, user 2026-12-01). In the planning world both belts lie below the workspace '
           'floor (z -0.15 m) and are not objects: the released carton is modelled on that floor, above the real belt'))
c['variant_basis_20261211_belt_release'] = ('single_carton.field_obsR_20261211_speed_half.json + release_pose.transverse_belts '
                                            '(user 2026-12-11 "0号和1号可以放横带"); native install/moveit-dev21')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['release_pose', 'variant_basis_20261211_belt_release'], changed
assert {k for k in c['release_pose'] if c['release_pose'][k] != old['release_pose'].get(k)} == {'transverse_belts'}
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
print('changed keys:', changed); print(json.dumps(belts, ensure_ascii=False, indent=1))
