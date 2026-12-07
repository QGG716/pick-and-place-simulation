"""Phase 0 item 7 (task 2026-12-07): next-layer fronts (supports under the target) seen from the observation camera
with the lift at the home h (current field h -0.046) and at the target's H_sync. Read-only."""
import json, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
import phase0_geometry as P0  # noqa: E402
from unloading_sim.workbench import plan_record  # noqa: E402
base = json.loads(Path(sys.argv[1]).read_text())
manifest = json.loads(P0.MANIFEST.read_text()); roles = P0.load_roles(P0.ROLES); cls = P0.classify(manifest, roles)
T = P0.cad_robot_base(roles); mech = P0.LiftMechanism(manifest, roles, cls)
home = P0.box_rows(mech, T, P0.H_FIELD); out = []
for r in base['records']:
    d = P0.REPLAYS / r['task']; plan = plan_record.load(d / 'complete-plan-NOT-EXECUTABLE.json')
    seg = {s['stage']: s for s in plan['segments']}
    obs = json.loads((Path(json.loads((d / 'replay-report.json').read_text())['record']) / 'observation.json').read_text())
    T_wc = np.asarray(obs['T_world_camera'], float); cam = T_wc[:3, 3]; intr = obs['intrinsics']
    sync = P0.box_rows(mech, T, r['h_sync_m']); rows = []
    for o in seg['contact']['package']['evidence']['context']['world']:
        if o.get('category') not in ('confirmed_stack_support', 'observed_support') or 'size' not in o:
            continue
        S = P0.face_samples(o['pose'], o['size'], np.array([1., 0., 0.])); seen = P0.project(S, T_wc, intr)
        def hits(boxes):
            h = np.zeros(len(S), bool)
            for b in boxes: h |= P0.ray_box_hits(cam, S, b['pose'], b['size'])
            return int((h & seen).sum())
        rows.append(dict(id=o['id'], in_image=int(seen.sum()), occluded_home=hits(home), occluded_h_sync=hits(sync),
                         top_z_m=float(P0.corners(o['pose'], o['size'])[:, 2].max())))
    out.append(dict(task=r['task'], supports=rows))
    print(r['task'], [(x['in_image'], x['occluded_home'], x['occluded_h_sync']) for x in rows if x['in_image']], flush=True)
Path(sys.argv[2]).write_text(json.dumps(dict(schema='eco65_transverse_sync_phase0_home_occlusion_v1', home_h_m=P0.H_FIELD, records=out), indent=1))
