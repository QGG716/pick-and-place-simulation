# Box recovery of one saved frame with and without geometry.missing_boundary_policy DEFAULT_SIZE (serial, no pool).
import json, sys, copy
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton import perception as P
from unloading_sim.workbench.single_carton.measured_envelope import edge_summary
r = Path(sys.argv[1]); config = load(Path(sys.argv[2])); geometry = config.get('geometry'); ws = (config.get('site') or {}).get('workspace_bounds_m')
obs = json.loads((r/'observation.json').read_text())
with np.load(r/'observation.npz') as s: rgb, depth = s['rgb'], s['depth']
with np.load(r/'segmentation.npz') as s: masks = tuple(s[f'mask_{i}'].astype(bool) for i in range(len(s.files)))
dets = json.loads((r/'geometry.json').read_text()).get('detections')
f = SimpleNamespace(observation_id=obs['observation_id'], rgb=rgb, depth=depth, intrinsics=obs['intrinsics'], depth_scale_m=obs['depth_scale_m'], stamp=None)
g2 = copy.deepcopy(geometry); g2['missing_boundary_policy'] = dict(mode='DEFAULT_SIZE', size_m=[0.17, 0.128, 0.101], basis='test')
for name, g in (('maximum', geometry), ('default', g2)):
    boxes, rejected = P.recover_boxes(f, obs['T_world_camera'], dets, masks, g, ws)
    print('==', name, 'boxes', [b['detection_index'] for b in boxes], 'rejected', [(x['detection_index'], x['reason']) for x in rejected])
    for b in boxes:
        c = np.asarray(b['corners_m']); print('  det', b['detection_index'], 'y %.3f..%.3f x %.3f..%.3f' % (c[:,1].min(), c[:,1].max(), c[:,0].min(), c[:,0].max()), edge_summary(b))
