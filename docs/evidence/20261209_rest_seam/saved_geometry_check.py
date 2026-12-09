#!/usr/bin/env python3
"""Light check of the two envelope fixes on saved field geometry (no planner, no scene rebuild): for every task record
with geometry.json, the measured cartons whose collision envelope overlaps another measured carton's by more than the
1 mm at-rest depth, and the continuous job's target order, before and after measured_neighbour_seam_policy and
resting_lower_policy (applied to the saved boxes as the perception pipeline would after non-interpenetration).
Usage: PYTHONPATH=src python saved_geometry_check.py CONFIG OUT.json RECORD_DIR...
"""
import copy, json, sys
from pathlib import Path
import numpy as np
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.geometry import obb_overlap_depth
from unloading_sim.workbench.single_carton.neighbour_seam import bound_at_seams, policy as seam_policy
from unloading_sim.workbench.single_carton.stack_support import demote_resting_lowers
from unloading_sim.workbench.continuous import job as J

cfg = load(sys.argv[1]); out_path = Path(sys.argv[2])
geo_on = cfg['geometry']; geo_off = {k: v for k, v in geo_on.items() if k not in ('resting_lower_policy', 'measured_neighbour_seam_policy')}


def overlapping(boxes):
    res = {}
    for t in boxes:
        hits = [(o['detection_index'], round(1000 * d, 1)) for o in boxes if o is not t
                for d in [obb_overlap_depth(t['pose'], np.asarray(t['size_m']) / 2, o['pose'], np.asarray(o['size_m']) / 2)] if d > .001]
        if hits:
            res[t['detection_index']] = hits
    return res


rows = []
for d in map(Path, sys.argv[3:]):
    g = json.loads((d / 'geometry.json').read_text()); obs = json.loads((d / 'observation.json').read_text())
    camera = np.asarray(obs['T_world_camera'])[:3, 3]
    row = dict(task=d.name, tree=d.parent.parent.parent.name)
    for name, geo in (('off', geo_off), ('on', geo_on)):
        boxes = copy.deepcopy(g['boxes']); rej = list(g['rejected'])
        if name == 'on':
            bound_at_seams(boxes, seam_policy(geo))
        boxes, rej = demote_resting_lowers(boxes, rej, geo)
        c = json.loads(json.dumps(cfg)); c['geometry'] = geo
        order = J.target_order(boxes, rej, J.settings(c)['target_order'], camera)
        row[name] = dict(measured=[b['detection_index'] for b in boxes], overlaps=overlapping(boxes), order=order['order'],
                         first_layer=order['layers'][0]['order'] if order['layers'] else [],
                         demoted=sorted(r['detection_index'] for r in rej if r['reason'] == 'RESTING_UNDER_RESOLVED_UPPER'))
    rows.append(row)
    off, on = row['off'], row['on']
    fl = lambda r: [i for i in r['first_layer'] if i in r['overlaps']]
    print(f"{row['tree'][9:]} {d.name[:8]} first layer {off['first_layer']} -> {on['first_layer']} | "
          f"first-layer cartons with overlap: {fl(off)} -> {fl(on)} | order {off['order']} -> {on['order']} | demoted {off['demoted']} -> {on['demoted']}")
out_path.write_text(json.dumps(rows, ensure_ascii=False, indent=1))
