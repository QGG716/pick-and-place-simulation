"""Rebound gripped-face envelope with and without grip_face_policy.rebound_face_envelope, per rebound field frame.
Usage: PYTHONPATH=<worktree>/src python compare.py <variant config> <field record dir>..."""
import json, sys, numpy as np
from pathlib import Path
from types import SimpleNamespace
from unloading_sim.workbench.single_carton.perception import recover_boxes
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.box_recovery_options import options as box_options
from unloading_sim.workbench.single_carton.site_scene import _valid_world_points
from unloading_sim.workbench.single_carton.geometry import rigid
from unloading_sim.workbench.single_carton import top_grip as tg
cfg = load(sys.argv[1]); setting = dict(mode=tg.ENVELOPE_MODE, edge_band_px=7, coherent_pixels=30, basis='x')
rows = []
for rec in map(Path, sys.argv[2:]):
    if not (rec/"observation.npz").is_file(): print(rec.name[:8], "no frame (batch preplan)"); continue
    obs = json.loads((rec/"observation.json").read_text())
    with np.load(rec/'observation.npz') as s: rgb, depth = s['rgb'], s['depth']
    with np.load(rec/'segmentation.npz') as s: masks = tuple(s[f'mask_{i}'].astype(bool) for i in range(len(s.files)))
    old = json.loads((rec/'geometry.json').read_text())
    frame = SimpleNamespace(observation_id=obs['observation_id'], rgb=rgb, depth=depth, intrinsics=obs['intrinsics'],
                            depth_scale_m=obs['depth_scale_m'], stamp=SimpleNamespace(source='X'))
    boxes, _ = recover_boxes(frame, obs['T_world_camera'], old['detections'], masks, cfg.get('geometry'),
                             cfg['site'].get('workspace_bounds_m'), options=box_options(cfg))
    _, _, valid, world = _valid_world_points(frame, rigid(obs['T_world_camera']))
    a, ra = tg.apply_grip_face_policy(boxes, cfg['grip_face_policy'], world, valid, masks)
    b, rb = tg.apply_grip_face_policy(boxes, dict(cfg['grip_face_policy'], rebound_face_envelope=setting), world, valid, masks)
    for x, y in zip(ra, rb):
        if not x['result'].startswith('REBOUND'): continue
        e = y['rebinding']['rebound_face_envelope']
        print(rec.name[:8], obs['observation_id'][:8], x['box_id'][-8:], 'top z %.3f' % x['measured_top_z_m'],
              'old %.2f mm -> new %.2f mm' % (1e3*x['rebinding']['envelope_top_above_face_m'], 1e3*y['rebinding']['envelope_top_above_face_m']),
              '| above allowance: %d (edge band %d, max %s mm; isolated %d in %d groups, max %s mm; coherent %d)' % (
                  e['samples_above_plane_plus_allowance'], e['edge_band_samples_above'],
                  None if e['edge_band_max_above_allowance_m'] is None else round(1e3*e['edge_band_max_above_allowance_m'], 2),
                  e['isolated_samples'], e['isolated_groups'],
                  None if e['isolated_max_above_allowance_m'] is None else round(1e3*e['isolated_max_above_allowance_m'], 2),
                  e['coherent_samples']), flush=True)
