"""Criterion h (task 2026-12-07 support_front_pull): with every switch off, the boxes and the scene of the code
after the task equal those of the code before (scene-only replays of the same records).
Usage: compare_h.py BASE_ROOT NEW_ROOT OUT.json   (roots hold <record>/geometry.json and site-scene.json)"""
import hashlib, json, sys
from pathlib import Path

def h(o):return hashlib.sha256(json.dumps(o, sort_keys=True, default=str).encode()).hexdigest()

base, new, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]); rows = []
for d in sorted(p for p in base.iterdir() if p.is_dir()):
    n = new/d.name
    if not (d/'site-scene.json').exists() or not (n/'site-scene.json').exists():
        rows.append(dict(record=d.name, status='MISSING'));continue
    gb, gn = json.loads((d/'geometry.json').read_text()), json.loads((n/'geometry.json').read_text())
    sb, sn = json.loads((d/'site-scene.json').read_text()), json.loads((n/'site-scene.json').read_text())
    keys = sorted(set(sb)|set(sn)); differing = [k for k in keys if h(sb.get(k)) != h(sn.get(k))]
    row = dict(record=d.name, boxes_identical=h(gb.get('boxes')) == h(gn.get('boxes')),
               rejected_identical=h(gb.get('rejected')) == h(gn.get('rejected')),
               world_identical=h(sb.get('world')) == h(sn.get('world')), world_objects=len(sn.get('world', [])),
               scene_keys_differing=differing,
               geometry_bytes_identical=(d/'geometry.json').read_bytes() == (n/'geometry.json').read_bytes(),
               scene_bytes_identical=(d/'site-scene.json').read_bytes() == (n/'site-scene.json').read_bytes())
    rows.append(row)
out.write_text(json.dumps(rows, indent=1))
ok = [r for r in rows if r.get('boxes_identical') and r.get('rejected_identical') and r.get('world_identical')]
print(f'{len(ok)}/{len(rows)} records with identical boxes, rejected and world')
for r in rows:
    if r not in ok or r.get('scene_keys_differing'):print(r)
