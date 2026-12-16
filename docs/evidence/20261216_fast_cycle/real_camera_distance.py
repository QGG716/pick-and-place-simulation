"""How near the planned paths pass to the Gemini 335L where the calibration puts it (2026-12-16, read only).

The collision model keeps the camera body at the old place (user 2026-12-14 "相机碰撞盒照旧"), 12 cm above the
calibrated optical centre. This measures, for saved plans, the smallest distance between everything that moves
relative to link_1 (links 2-6, the tool, the carried carton) and the real housing, taken as a box around the
calibrated optical frame: 124 x 29 x 27 mm, the lens anywhere within +/-47.5 mm of the middle of its width (not measured), 5 mm in
front, 5.5 mm above / below and 5 mm behind added. Surfaces are sampled (about 4 mm), so a distance is good to a few mm.

Usage: PYTHONPATH=src python real_camera_distance.py EXTRINSICS.json PLAN_FOLDER...
"""
import json, sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

from unloading_sim.workbench import plan_record
from unloading_sim.workbench.coordinates import CoordinateModel, Installation
from unloading_sim.workbench.single_carton.scene_motion import PlanTimeline
from unloading_sim.workbench.ui import URDF, URDF_SHA

ROOT = Path(__file__).resolve().parents[3]
EX = json.loads((ROOT / 'configs/workbench/controlled.gemini335l_body_20261214.json').read_text())
SNAP = json.loads((ROOT / EX['snapshot']).read_text())
LO, HI = np.array([-.1095, -.020, -.032]), np.array([.1095, .020, .005])


def rpy(v):
    r, p, y = v; c, s = np.cos, np.sin
    return (np.array([[c(y), -s(y), 0], [s(y), c(y), 0], [0, 0, 1]]) @ np.array([[c(p), 0, s(p)], [0, 1, 0], [-s(p), 0, c(p)]])
            @ np.array([[1, 0, 0], [0, c(r), -s(r)], [0, s(r), c(r)]]))


def origin(e):
    T = np.eye(4); o = None if e is None else e.find('origin')
    if o is not None:
        T[:3, :3] = rpy([float(x) for x in (o.get('rpy') or '0 0 0').split()]); T[:3, 3] = [float(x) for x in (o.get('xyz') or '0 0 0').split()]
    return T


def mesh_file(name):
    """The mesh on this machine (the model names the build server's folder: keep what follows its root)."""
    name = name.replace('file://', ''); parts = Path(name).parts
    for k in range(len(parts)):
        p = ROOT.joinpath(*[x for x in parts[k:] if x != '/'])
        if p.is_file(): return p
    raise FileNotFoundError(name)


robot = ET.fromstring(SNAP['native_model']['init']['parameters']['robot_description'])
child = {j.find('child').get('link'): (j.find('parent').get('link'), j.get('name'), j.get('type'), origin(j), j.find('axis')) for j in robot.findall('joint')}
REVOLUTE = [f'joint_{k}' for k in range(1, 7)]


def chain(link):
    out = []
    while link in child:
        parent, name, kind, T, axis = child[link]; out.append((name, kind, T, axis)); link = parent
    return out[::-1]


def movers():
    """{link_k: surface points in link_k's frame} of every collision body carried by links 2-6."""
    out = {f'link_{k}': [] for k in range(2, 7)}; names = {k: [] for k in out}
    for link in robot.findall('link'):
        path = chain(link.get('name')); moving = [i for i, s in enumerate(path) if s[0] in REVOLUTE]
        if not moving or path[moving[-1]][0] == 'joint_1': continue
        T = np.eye(4)
        for s in path[moving[-1] + 1:]: T = T @ s[2]
        carrier = 'link_' + path[moving[-1]][0][-1]
        for c in link.findall('collision'):
            g = c.find('geometry'); m = g.find('mesh'); b = g.find('box')
            mesh = trimesh.load(mesh_file(m.get('filename')), force='mesh') if m is not None else trimesh.creation.box([float(x) for x in b.get('size').split()])
            if m is not None and m.get('scale'): mesh.apply_scale([float(x) for x in m.get('scale').split()])
            n = int(np.clip(mesh.area / .004 ** 2, 60, 4000))
            P = np.vstack([mesh.vertices, trimesh.sample.sample_surface(mesh, n, seed=1)[0]]); A = T @ origin(c)
            out[carrier].append(P @ A[:3, :3].T + A[:3, 3]); names[carrier] += [link.get('name')] * len(P)
    return {k: np.vstack(v) for k, v in out.items()}, {k: np.array(v) for k, v in names.items()}


def box_distance(P):
    return np.linalg.norm(np.maximum(np.maximum(LO - P, P - HI), 0), axis=1)


def carton_points(size):
    b = trimesh.creation.box(size); return np.vstack([b.vertices, trimesh.sample.sample_surface(b, 5000, seed=1)[0]])


def main():
    ext = json.loads(Path(sys.argv[1]).read_text()); C = np.linalg.inv(np.array(ext['matrix']))   # camera_optical <- link_1
    inst = Installation.load(EX['installation']); model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
    body, names = movers()
    for folder in sys.argv[2:]:
        plan = plan_record.load(Path(folder) / 'complete-plan.json'); tl = PlanTimeline(plan, model); best = {}
        K = carton_points(tl.carton['size']); grip = False
        for e in tl.entries:
            if e['kind'] == 'vacuum': grip = True
            if e['kind'] == 'release': grip = False
            if e['kind'] != 'move': continue
            for q in e['q'][np.unique(np.linspace(0, len(e['q']) - 1, max(2, int(np.abs(np.diff(e['q'], axis=0)).sum(0).max() / np.radians(.5)))).astype(int))]:
                F = model.frames(q); base = C @ np.linalg.inv(F['link_1'])
                for k, P in body.items():
                    A = base @ F[k]; d = box_distance(P @ A[:3, :3].T + A[:3, 3]); i = int(d.argmin())
                    kind = 'arm' if names[k][i].startswith('link') else 'tool'
                    if d[i] < best.get((e['stage'], kind), (9,))[0]: best[(e['stage'], kind)] = (float(d[i]), names[k][i], np.degrees(q).round(0).tolist())
                if grip:
                    A = base @ F['link_6'] @ tl.carton['attachment']; d = float(box_distance(K @ A[:3, :3].T + A[:3, 3]).min())
                    if d < best.get((e['stage'], 'carton'), (9,))[0]: best[(e['stage'], 'carton')] = (d, 'carried carton', np.degrees(q).round(0).tolist())
        (stage, kind), (d, name, q) = min(best.items(), key=lambda t: t[1][0])
        print(json.dumps(dict(plan='/'.join(Path(folder).parts[-2:]), nearest_mm=round(d * 1e3), what=name, stage=stage, q_deg=q,
                              by={k: round(min(v[0] for (s, kk), v in best.items() if kk == k) * 1e3) for k in ('arm', 'tool', 'carton') if any(kk == k for _, kk in best)})))


if __name__ == '__main__':
    main()
