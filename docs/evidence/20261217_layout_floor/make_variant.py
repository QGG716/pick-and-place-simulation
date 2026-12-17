"""Field variants of 2026-12-17 (evening): the workspace floor at the site layout's floor (user "地面按layout来改，铝型材就是放在地面上的").

Job 44b6060f (tree 20261217-497c9df) stopped at the fifth layer: the site workspace's lower bound z -0.15 m (a configured region
bound since 2026-11) cut through the stack, every carton's envelope reached 5.5-6.0 cm below it and was refused at rest
(workspace_boundary site_boundary_2_0). The floor is now the lowest point of the site layout STEP parts in the base frame (the
aluminium-profile frame feet, -0.790 m): computed here with the planner's own layout loader (CAD design transform, no pruning).

From DIR (a field tree's root) writes outputs/workbench/real_site.field_layout_floor_20261217.json (= the site scene the
stack_split variants name, workspace_bounds_m[0][2] = that floor) and single_carton.field_obsR_20261217_layout_floor{,_gemini335l,
_gemini335l.calib-<session>}.json (= stack_split with site_scene pointing to it; nothing else changes, checked).
Usage: python make_variant.py TREE_ROOT
"""
import copy
import json
import os
import sys
from pathlib import Path

import numpy as np

OLD = 'single_carton.field_obsR_20261217_stack_split'
NEW = 'single_carton.field_obsR_20261217_layout_floor'
SITE = 'outputs/workbench/real_site.field_layout_floor_20261217.json'
BASIS = ('User decision 2026-12-17 "地面按layout来改，铝型材就是放在地面上的" (job 44b6060f: the fifth layer lay below the '
         'configured lower bound z -0.15 m, every carton refused at rest by the workspace boundary). Lower bound = lowest '
         'point of the site layout STEP parts in base_link (aluminium-profile frame feet, layout_part_051 / 173 / 405 / 300, '
         'CAD design transform): {floor:.4f} m; the frame and lift parts between it and -0.15 m now enter the scene as layout '
         'obstacles (they were pruned as wholly outside the bounds). RGB-D floor in frame of job 44b6060f: about -0.82 m. '
         'Other bounds unchanged.')


def layout_floor(root, config_path):
    sys.path.insert(0, str(Path(root) / 'src'))
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.site_layout import _load_layout_uncached
    c = copy.deepcopy(load(str(config_path)))
    c['site'] = dict(c['site']); c['site'].pop('workspace_bounds_m')
    lows = []
    for o in _load_layout_uncached(c, Path(root))['world']:
        P = np.asarray(o['pose'], float)
        lows.append(P[2, 3] - (abs(P[:3, :3]) @ np.asarray(o['size'], float) / 2)[2])
    return float(np.round(min(lows), 4))


def build(root):
    root = Path(root); d = root / 'outputs/workbench'
    sources = [d / f'{OLD}.json', d / f'{OLD}_gemini335l.json'] + sorted(d.glob(f'{OLD}_gemini335l.calib-*.json'))
    names = {json.loads(s.read_text(encoding='utf-8'))['site_scene'] for s in sources}
    assert len(names) == 1, names
    os.chdir(root)
    floor = layout_floor(root, sources[0])
    assert -1.0 < floor < -0.15, floor
    site = json.loads((root / names.pop()).read_text(encoding='utf-8'))
    old_bounds = site['workspace_bounds_m']
    site['workspace_bounds_m'] = [[old_bounds[0][0], old_bounds[0][1], floor], old_bounds[1]]
    site['workspace_bounds_basis'] = BASIS.format(floor=floor) + ' | previous: ' + site.get('workspace_bounds_basis', '')
    out = root / SITE; assert not out.exists(), out
    out.write_text(json.dumps(site, ensure_ascii=False, indent=1), encoding='utf-8')
    written = [out.name]
    for src in sources:
        old = json.loads(src.read_text(encoding='utf-8')); new = json.loads(json.dumps(old))
        new['site_scene'] = SITE
        new['site_scene_basis'] = BASIS.format(floor=floor) + ' | previous: ' + old.get('site_scene_basis', '')
        new['field_variant_basis'] = f'{old.get("field_variant_basis", "")}; then 2026-12-17: workspace floor at the layout floor ({NEW})'
        assert {k for k in set(old) | set(new) if old.get(k) != new.get(k)} == {'site_scene', 'site_scene_basis', 'field_variant_basis'}
        o = d / src.name.replace(OLD, NEW); assert not o.exists(), o
        o.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding='utf-8')
        if '.calib-' in src.name:
            st = src.stat(); os.utime(o, (st.st_atime, st.st_mtime))
        written.append(o.name)
    return floor, written


if __name__ == '__main__':
    floor, names = build(sys.argv[1])
    print('layout floor', floor)
    for n in names:
        print(n)
