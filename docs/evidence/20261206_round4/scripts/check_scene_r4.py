#!/usr/bin/env python3
"""Round 4 2.3 (copy of round 3 check_scene_r3.py): the same-frame site scene with scene_build_implementation PYTHON vs PYTHON_VECTORIZED vs PYTHON_FAST on saved field
frames (saved boxes and rejected detections of the record, so only the scene build differs): the scene world (every
object: id, category, geometry, in order), voxel counts, supports and evidence byte for byte (canonical float bits, timing
fields excluded); wall time of build_scene per variant. Usage: PYTHONPATH=<tree>/src check_scene_r3.py --config CFG
--output OUT.json RECORD..."""
import argparse, json, statistics, sys, time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / '20261206_round3' / 'scripts'))
from check_box_recovery_r3 import canonical  # noqa: E402

DROP = {'timing', 'wall_s', 'duration_s', 'build_s'}


def clean(x):
    if isinstance(x, dict):
        return {k: clean(v) for k, v in x.items() if k not in DROP}
    if isinstance(x, list):
        return [clean(v) for v in x]
    return x


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('records', nargs='+'); ap.add_argument('--config', required=True)
    ap.add_argument('--output', required=True); ap.add_argument('--repeat', type=int, default=1); a = ap.parse_args()
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.site_scene import build_scene
    from unloading_sim.workbench.single_carton.size_policy import neighbor_depth_bound, size_policy, NO_PRIOR_POLICIES
    from unloading_sim.workbench.single_carton.self_filter import RobotSelfFilter
    from unloading_sim.workbench.ui import ROOT
    config = load(Path(a.config))
    planner_desc = None
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    inst = Installation.load(config['execution']['installation']); model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    planner.build(); self_filter = RobotSelfFilter(planner.init['parameters']['robot_description'], model)
    site = config['site']
    if config.get('site_layout') is not None:
        from unloading_sim.workbench.single_carton.site_layout import load_layout, replaced_volumes
        volumes = replaced_volumes(load_layout(config, ROOT), config['site_layout'])
        if volumes: site = dict(site, layout_replaced_volumes=volumes)
    rows = []
    for r in map(Path, a.records):
        obs = json.loads((r / 'observation.json').read_text())
        with np.load(r / 'observation.npz') as s:
            rgb, depth = s['rgb'], s['depth']
        with np.load(r / 'segmentation.npz') as s:
            masks = tuple(s[f'mask_{i}'].astype(bool) for i in range(len(s.files)))
        g = json.loads((r / 'geometry.json').read_text())
        frame = SimpleNamespace(observation_id=obs['observation_id'], rgb=rgb, depth=depth, intrinsics=obs['intrinsics'],
                                depth_scale_m=obs['depth_scale_m'])
        observation = SimpleNamespace(frame=frame, world_camera=obs['T_world_camera'], q_capture=obs['q_capture'])
        result = SimpleNamespace(observation_id=obs['observation_id'], masks=masks)
        geo = config.get('geometry')
        row = dict(record=r.name); ref = None
        for impl in ('PYTHON', 'PYTHON_VECTORIZED', 'PYTHON_FAST'):
            walls = []
            for _ in range(a.repeat):
                t = time.perf_counter()
                try:
                    scene = build_scene(observation, result, g['boxes'], dict(site, scene_build_implementation=impl), self_filter,
                                        neighbor_depth_m=neighbor_depth_bound(geo),
                                        unresolved_cartons=g.get('rejected', []) if size_policy(geo) in NO_PRIOR_POLICIES else (), geometry=geo)
                    c = canonical(clean(scene))
                except Exception as e:
                    c = 'ERROR:' + type(e).__name__ + ':' + str(e)[:200]
                walls.append(time.perf_counter() - t)
            row[impl + '_s'] = statistics.median(walls)
            if ref is None:
                ref = c; row['error'] = c if c.startswith('ERROR') else None
            else:
                row[impl + '_identical'] = c == ref
        rows.append(row); print(json.dumps(row), flush=True)
    summary = dict(records=len(rows), errors=sum(1 for x in rows if x.get('error')),
                   **{f'{n}_identical': sum(1 for x in rows if x.get(f'{n}_identical')) for n in ('PYTHON_VECTORIZED', 'PYTHON_FAST')},
                   **{f'{n}_median_s': statistics.median(x[f'{n}_s'] for x in rows) for n in ('PYTHON', 'PYTHON_VECTORIZED', 'PYTHON_FAST')},
                   **{f'{n}_total_s': sum(x[f'{n}_s'] for x in rows) for n in ('PYTHON', 'PYTHON_VECTORIZED', 'PYTHON_FAST')})
    Path(a.output).write_text(json.dumps(dict(summary=summary, rows=rows), indent=1)); print(json.dumps(summary))


if __name__ == '__main__':
    main()
