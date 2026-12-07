"""Criterion e (task 2026-12-07 support_front_pull): per V3 record, the target's support bodies: original overhang
vs the task's table (+-3 mm), shift, top-front edge vs P_upper (<= 2 mm), parts above the support plane (none),
LOWER_FRONT_NOT_ALIGNED; plus the section 1.2 cuts (observed supports, rest-overlap pieces) of the task world.
Usage: check_e.py V3_ROOT OUT.json"""
import json, sys
from pathlib import Path
import numpy as np
TABLE = {'0289b141': [23], '16729295': [34], '21610fb9': [29, 33], '351f1175': [31], '3709759c': [28], '3ce03836': [17],
         '3d6ec7b8': [44], '420ff275': [20], '4503c9b9': [34], '605c05c3': [34], '8e3bee4a': [16], '98dc1d9d': [15],
         'a4fd78b6': [24, 27], 'bf0ab8b6': [24, 27], 'c2d4e64c': [18], 'c3752a7c': [32], 'ca7a7716': [27], 'ca7aee32': [34, 34],
         'cbf75e19': [19], 'cd9da9ce': [32], 'ee697260': [44], 'f11ee239': [33], 'f2482243': [25, 30], 'f3af28e1': [47], 'ffbc8032': [34]}
def corners(o):
    T = np.asarray(o['pose'], float)
    if 'size' in o:
        h = np.asarray(o['size'], float)/2
        return np.array([T[:3, 3]+T[:3, :3]@(np.array([i, j, k])*h) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)])
    return np.asarray(o['convex_mesh']['vertices'], float)@T[:3, :3].T+T[:3, 3]
root = Path(sys.argv[1]); rows = []
folders = sorted(p for p in (root/'rep1').iterdir() if p.is_dir())+[root/'be8-left/be8ad081', root/'be8-right/be8ad081']
for f in folders:
    plan = f/'complete-plan-NOT-EXECUTABLE.json'
    if not plan.exists():rows.append(dict(record=f.name, status='NO_PLAN'));continue
    tid = json.loads(plan.read_text())['plan']['binding']['physical_cycle']['target']['id']
    scene = json.loads((f/'site-scene.json').read_text())
    wf = f/f'native-scene-{tid}.json'; world = json.loads((wf if wf.exists() else f/'native-scene.json').read_text())['world']
    by_id = {o['id']: o for o in world}
    bodies = []
    for r in scene['confirmed_stack_support']:
        if r.get('status') != 'APPLIED' or r['upper_id'] != tid:continue
        sf = r.get('support_front') or {}
        n = np.asarray(r['plane']['normal_world'], float); d = r['plane']['offset_m']
        parts = [by_id.get(i) for i in sf.get('parts', [])]
        above = max((float((corners(p)@n).max()-d) for p in parts if p is not None), default=None)
        fw = np.asarray(sf['front_normal_world']) if sf.get('applied') else None
        beyond_front = max((float((corners(p)@fw).max()-sf['front_plane_offset_m']) for p in parts if p is not None), default=None) if fw is not None else None
        bodies.append(dict(object=r['object_id'][-50:], applied=sf.get('applied'), aligned=sf.get('aligned'), status=sf.get('status'),
                           original_overhang_mm=round(sf.get('original_top_front_overhang_m', np.nan)*1e3, 1),
                           shift_mm=round(sf.get('applied_shift_m', np.nan)*1e3, 1),
                           top_front_minus_upper_mm=round(sf.get('top_front_edge_minus_upper_m', np.nan)*1e3, 2),
                           residual_mm=round(sf.get('top_front_edge_residual_m', np.nan)*1e3, 2),
                           lower_minus_upper_mm=round(sf.get('lower_front_bound_minus_upper_m', np.nan)*1e3, 1),
                           parts_in_world=sum(p is not None for p in parts), max_above_plane_mm=None if above is None else round(above*1e3, 4),
                           max_beyond_front_plane_mm=None if beyond_front is None else round(beyond_front*1e3, 4),
                           beyond_original_mm={k: round(v['max_m']*1e3, 1) for k, v in sf.get('parts_beyond_original_cuboid_m', {}).items()},
                           lean=sf.get('lower_returns_in_removed_front_lean')))
    table = TABLE.get(f.name if f.name != 'be8ad081' else '', [])
    got = sorted(b['original_overhang_mm'] for b in bodies)
    match = None if not table else (len(got) == len(table) and all(abs(a-b) <= 3 for a, b in zip(got, sorted(table))))
    others = [dict(object=o['id'][-50:], kind='observed_support' if o.get('category') == 'observed_support' else 'rest_overlap',
                   **{k: o['support_front'][k] for k in ('aligned', 'applied', 'original_front_beyond_upper_m') if k in o['support_front']},
                   cut_m=o['support_front'].get('cut_m')) for o in world if o.get('support_front') and not o.get('support_front_part')]
    obs_front = [e.get('observed_support_front') for e in scene.get('target_local_scene', []) if e.get('target_id') == tid and e.get('observed_support_front')]
    rows.append(dict(record=f.name if f.name != 'be8ad081' else f.parent.name, target=tid[-10:], bodies=bodies, table_mm=table,
                     overhang_matches_table=match, section_1_2_world_objects=others, observed_support_front=obs_front))
Path(sys.argv[2]).write_text(json.dumps(rows, ensure_ascii=False, indent=1))
nb = [b for r in rows for b in r.get('bodies', [])]
print('support bodies', len(nb), 'applied', sum(bool(b['applied']) for b in nb), 'aligned', sum(bool(b['aligned']) for b in nb),
      'LOWER_FRONT_NOT_ALIGNED', sum(b['status'] == 'LOWER_FRONT_NOT_ALIGNED' for b in nb))
print('max |top front - P_upper| mm', max(abs(b['top_front_minus_upper_mm']) for b in nb), 'max residual', max(b['residual_mm'] for b in nb),
      'max above plane mm', max(b['max_above_plane_mm'] for b in nb), 'max beyond front plane mm', max(b['max_beyond_front_plane_mm'] for b in nb))
print('table matches', sum(r.get('overhang_matches_table') is True for r in rows), 'mismatch', [ (r['record'], [b['original_overhang_mm'] for b in r['bodies']], r['table_mm']) for r in rows if r.get('overhang_matches_table') is False])
print('original overhang range mm', min(b['original_overhang_mm'] for b in nb), max(b['original_overhang_mm'] for b in nb), 'median', float(np.median([b['original_overhang_mm'] for b in nb])))
print('beyond original cuboid max mm', max(max(b['beyond_original_mm'].values()) for b in nb))
print('1.2 objects', [(r['record'], o['kind'], round(o.get('original_front_beyond_upper_m', 0)*1e3, 1), o.get('applied')) for r in rows for o in r.get('section_1_2_world_objects', [])])
print('observed support fronts', [(r['record'], round(o['original_front_beyond_upper_m']*1e3, 1), o.get('applied'), o.get('aligned')) for r in rows for o in r.get('observed_support_front', [])])
