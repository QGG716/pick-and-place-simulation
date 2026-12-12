#!/usr/bin/env python3
"""Offline what-if frame: the bottom layer of job 51dcb764 after the second layer (round 4 cartons 0 / 1) is taken.

User 2026-12-12: "最底层的3箱，其尺寸和第二层的2箱一致，只是其长边沿着x轴，试试这3箱的顶吸和正吸能否成功".

In round 4's frame (observation e0db8266) the three bottom cartons (detections 2 / 3 / 4) are pressed under the second layer:
only their front faces are seen, and their masks run into the bottom image row (rows 389-478 of 480), so the
measured face height (0.132-0.137 m) is cut by the image border. No field frame shows them with the second layer gone.

This script writes a record folder that the unchanged replay tool can rebuild (detections / masks / RGB-D of that frame):
- the second layer's pixels (masks 0 / 1, dilated by DILATE_PX, never over masks 2-4) are removed. Where a bottom
  carton's newly exposed surface lies on the ray, depth and colour are rendered; elsewhere there is no return (unknown
  space, cleared by the 11-12 field confirmation).
- each bottom carton is rendered as a cuboid (an "assumed carton") in its measured front-face frame (u along the face
  width, v up, n out of the face towards the robot). Width = its own measured face width; height = the second
  layer's measured height; length (into the stack along -n) = the second layer's measured long side. The user says
  "same size, long side along X". Top = the measured top edge of its front face (the seam under the second layer). The
  front faces keep their real depth.
- colour of the rendered surface = the median colour of that carton's own front-face pixels.
- the detections become [2, 3, 4, 5] -> carton-0..3 of the new record (mapping recorded). The masks are the old masks
  plus the rendered pixels of the same carton.
Not modelled: depth noise and flying pixels on the rendered tops; what is really behind the second layer; the camera
seeing the stack differently once it is nearer (the replay's --stack-closer-m shifts the camera pose only).

Usage: python make_bottom_frame.py <field record ae234be9...> <replay geometry.json of that frame at D=0> <output folder>
"""
import hashlib
import json
import shutil
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_dilation

BOTTOM = (2, 3, 4)            # pressed bottom cartons of round 4 (middle, right +Y, left -Y)
KEEP = (2, 3, 4, 5)           # new detection order: carton-0..3
SECOND_LAYER = (0, 1)
DILATE_PX = 3
LENGTH_M = (0.2293 + 0.2275) / 2    # second layer measured long side (carton 0 / 1 of round 4)
HEIGHT_M = (0.1562 + 0.1550) / 2    # second layer measured height
record, geometry_path, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
out.mkdir(parents=True, exist_ok=False)
obs = json.loads((record / 'observation.json').read_text())
I = obs['intrinsics']; scale = float(obs['depth_scale_m']); T = np.asarray(obs['T_world_camera'], float)
with np.load(record / 'observation.npz') as a:
    rgb = a['rgb'].copy(); depth = a['depth'].copy()
with np.load(record / 'segmentation.npz') as s:
    masks = [s[f'mask_{i}'].astype(bool) for i in range(len(s.files))]
detections = json.loads((record / 'detections.json').read_text())
geometry = json.loads(geometry_path.read_text())
faces = {r['detection_index']: r['evidence']['observed_face'] for r in geometry['rejected'] if r['detection_index'] in BOTTOM}
assert set(faces) == set(BOTTOM), faces.keys()

# Cuboids (world = base).
boxes = {}
for i in BOTTOM:
    f = faces[i]; c = np.asarray(f['center_m'], float); n = np.asarray(f['normal'], float)
    u = np.asarray(f['u'], float); u -= n * (n @ u); u /= np.linalg.norm(u); v = np.cross(n, u)
    if v @ np.asarray(f['v'], float) < 0: u, v = -u, -v
    width, seen_height = map(float, f['size_m'])
    top = seen_height / 2                                       # measured top edge (face frame v)
    centre = c + v * (top - HEIGHT_M / 2) - n * (LENGTH_M / 2)
    B = np.column_stack((u, v, n))
    boxes[i] = dict(R=B, c=centre, half=np.array([width, HEIGHT_M, LENGTH_M]) / 2, face=f)

# Rays of every pixel, camera depth = ray parameter (camera z of the direction is 1).
h, w = depth.shape
xs, ys = np.meshgrid(np.arange(w), np.arange(h))
d_cam = np.stack([(xs - I['ppx']) / I['fx'], (ys - I['ppy']) / I['fy'], np.ones_like(xs, float)], -1).reshape(-1, 3)
d_world = d_cam @ T[:3, :3].T; o_world = T[:3, 3]
best_t = np.full(len(d_world), np.inf); best_i = np.full(len(d_world), -1); best_axis = np.full(len(d_world), -1)
for i, b in boxes.items():
    o = (o_world - b['c']) @ b['R']; d = d_world @ b['R']
    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (-b['half'] - o) / d; t2 = (b['half'] - o) / d
    lo = np.minimum(t1, t2); hi = np.maximum(t1, t2)
    tmin = lo.max(1); tmax = hi.min(1); axis = lo.argmax(1)
    hit = (tmax >= np.maximum(tmin, 0)) & (tmin > 0) & (tmin < best_t)
    best_t[hit] = tmin[hit]; best_i[hit] = i; best_axis[hit] = axis[hit]
best_t = best_t.reshape(h, w); best_i = best_i.reshape(h, w); best_axis = best_axis.reshape(h, w)

old_bottom = np.zeros((h, w), bool)
for i in BOTTOM: old_bottom |= masks[i]
removed = binary_dilation(masks[SECOND_LAYER[0]] | masks[SECOND_LAYER[1]], iterations=DILATE_PX) & ~old_bottom
colour = {i: np.median(rgb[masks[i]], axis=0).astype(np.uint8) for i in BOTTOM}
new_masks = {i: masks[i].copy() for i in KEEP}
stats = dict(removed_px=int(removed.sum()), rendered_px={}, no_return_px=0)
hit = removed & (best_i >= 0)
depth[removed] = 0; rgb[removed] = (50, 50, 50)
for i in BOTTOM:
    px = hit & (best_i == i)
    depth[px] = np.round(best_t[px] / scale).astype(depth.dtype); rgb[px] = colour[i]; new_masks[i] |= px
    faces_hit = {['width', 'height', 'front/back'][a]: int((px & (best_axis == a)).sum()) for a in range(3)}
    stats['rendered_px'][f'detection_{i}'] = dict(total=int(px.sum()), by_axis=faces_hit)
stats['no_return_px'] = int((removed & (best_i < 0)).sum())
# Real returns outside the removed band that lie behind a rendered cuboid (would contradict the assumed cartons).
real = depth.astype(float) * scale
behind = ~removed & ~old_bottom & (best_i >= 0) & (real > 0) & (real > best_t + 0.02)
stats['real_returns_behind_an_assumed_carton_px'] = int(behind.sum())

np.savez_compressed(out / 'observation.npz', rgb=rgb, depth=depth)
np.savez_compressed(out / 'segmentation.npz', **{f'mask_{k}': new_masks[i] for k, i in enumerate(KEEP)})
mapping = {f'carton-{k}': f'round 4 detection {i}' for k, i in enumerate(KEEP)}
note = dict(rule='OFFLINE_SYNTHETIC_FRAME_BOTTOM_LAYER_AFTER_THE_SECOND_LAYER_IS_TAKEN',
            basis='user 2026-12-12 "最底层的3箱，其尺寸和第二层的2箱一致，只是其长边沿着x轴，试试这3箱的顶吸和正吸能否成功"; '
                  'offline what-if, never a field frame',
            source_record=str(record), source_geometry=str(geometry_path),
            source_sha256={n: hashlib.sha256((record / n).read_bytes()).hexdigest() for n in
                           ('observation.npz', 'segmentation.npz', 'detections.json', 'observation.json')},
            removed=f'second layer detections {list(SECOND_LAYER)} (masks dilated {DILATE_PX} px, never over the bottom masks)',
            assumed_cartons={f'detection_{i}': dict(width_m=float(2 * b['half'][0]), height_m=HEIGHT_M, length_m=LENGTH_M,
                                                    centre_m=b['c'].tolist(), axes_u_v_n=b['R'].T.tolist(),
                                                    top_z_at_front_m=float((np.asarray(b['face']['center_m']) +
                                                                            b['R'][:, 1] * float(b['face']['size_m'][1]) / 2)[2]),
                                                    colour_rgb=colour[i].tolist())
                            for i, b in boxes.items()},
            size_basis='width = own measured front face width; height and length = the second layer measured height / long side '
                       '(round 4 cartons 0 / 1: 0.156 / 0.155 m and 0.229 / 0.228 m); long side into the stack (base -X)',
            mapping=mapping, stats=stats,
            not_modelled='depth noise / flying pixels on the rendered surfaces; what is behind the second layer (no return = '
                         'unknown space); the view of a nearer stack')
obs['offline_synthetic_frame'] = note
(out / 'observation.json').write_text(json.dumps(obs, indent=2, ensure_ascii=False))
dets = []
for k, i in enumerate(KEEP):
    d = dict(detections['detections'][i]); ys_, xs_ = np.nonzero(new_masks[i])
    d['bbox_xyxy'] = [float(xs_.min()), float(ys_.min()), float(xs_.max() + 1), float(ys_.max() + 1)]
    d['offline_synthetic'] = dict(source_detection_index=i, bbox_from='mask after rendering')
    dets.append(d)
(out / 'detections.json').write_text(json.dumps(dict(detections, detections=dets, offline_synthetic_frame=note),
                                                indent=1, ensure_ascii=False))
(out / 'synthetic-frame.json').write_text(json.dumps(note, indent=1, ensure_ascii=False))
print(json.dumps(dict(mapping=mapping, stats=stats), ensure_ascii=False))
