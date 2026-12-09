"""Kinematic reach of front and top grips per layer / column of the 2026-12-09 face (no collision check).

For each carton: the planner's own contact candidate (sim box framed on the gripped face), its contact and
precontact TCP; numeric IK (many seeds, official joint limits); kept solutions pass the 45 deg upper-arm gate.
"""
import json, sys
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(sys.argv[1]); OUT = Path(sys.argv[2])
sys.path.insert(0, str(ROOT / 'src')); sys.path.insert(0, str(ROOT / 'tools'))
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.geometry import contact_candidates
from unloading_sim.workbench.single_carton import posture
from unloading_sim.workbench.ui import URDF, URDF_SHA
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
import simulate_eco65_face_unloading as face

conf = load(ROOT / 'outputs/sim-face-layers-20261209/full-gap20/sim-config.json')
inst = Installation.load(conf['execution']['installation'])
model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
pol = posture.bind(conf, model)
lim = model.robot.joint_limits
tool = None
import importlib
from unloading_sim.workbench.single_carton.planner import SinglePlanner  # noqa: F401  (source tool loader below)
src = json.loads((ROOT / 'configs/local/eco65_desktop/tool.json').read_text())
search = conf['contact_search']; topo = conf['topology']
rep = json.loads((ROOT / 'outputs/sim-face-layers-20261209/full-gap20/simulation-report.json').read_text())
specs = rep['stack']
rng = np.random.default_rng(0)


def fk(q):
    return model.world_from_base @ model.robot.named_link_frames(q)['link_6'] @ model.tool.matrix


def ik(T, seeds=40):
    sols = []
    def res(q):
        F = fk(q); dr = Rotation.from_matrix(F[:3, :3].T @ T[:3, :3]).as_rotvec()
        return np.r_[(F[:3, 3] - T[:3, 3]), 0.1 * dr]
    for _ in range(seeds):
        q0 = rng.uniform(lim[:, 0], lim[:, 1])
        r = least_squares(res, q0, bounds=(lim[:, 0], lim[:, 1]), xtol=1e-12, ftol=1e-12, max_nfev=300)
        if np.linalg.norm(r.fun[:3]) < 1e-4 and np.linalg.norm(r.fun[3:]) < 1e-4:
            if not any(np.allclose(r.x, s, atol=1e-3) for s in sols): sols.append(r.x)
    return sols


rows = []
for s in specs:
    row = dict(id=s['id'], layer=s['layer'], column=s['column'], bottom_above_ground_mm=round((s['centre'][2] - s['extent_m'][2] / 2 - face.FLOOR_Z) * 1000))
    for grip in ('FRONT', 'TOP'):
        box = face.sim_box(s, grip, 0)
        try:
            cands = contact_candidates(box, src, topo, search)
        except ValueError as e:
            row[grip] = dict(error=str(e)[:120]); continue
        best = None
        for c in cands:
            out = {}
            for key in ('precontact_pose', 'tcp_pose'):
                sols = ik(np.asarray(c[key], float))
                ups = [posture.metrics(pol, q, q)['upper_from_up_deg'] for q in sols]
                out[key] = dict(solutions=len(sols), gate_kept=int(sum(u <= 45. for u in ups)),
                                upper_deg=sorted(round(u, 1) for u in ups))
            ok = out['precontact_pose']['gate_kept'] > 0 and out['tcp_pose']['gate_kept'] > 0
            if best is None or ok: best = dict(out, reachable=ok)
            if ok: break
        row[grip] = best
    rows.append(row); OUT.write_text(json.dumps(rows, indent=1))
    print(row['id'], row['bottom_above_ground_mm'], {g: (row[g].get('reachable'), row[g].get('precontact_pose', {}).get('upper_deg'), row[g].get('error')) for g in ('FRONT', 'TOP')}, flush=True)
OUT.write_text(json.dumps(rows, indent=1))
