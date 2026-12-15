"""Offline: why the rebound top envelope of a carton rises; where the high samples are.
Usage: PYTHONPATH=<worktree>/src python analyse.py <field record dir> <variant config> [box id suffix] [npz output dir]"""
import json, sys, numpy as np
from pathlib import Path
from types import SimpleNamespace
from scipy import ndimage
from unloading_sim.workbench.single_carton.perception import recover_boxes
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.box_recovery_options import options as box_options
from unloading_sim.workbench.single_carton.site_scene import _valid_world_points
from unloading_sim.workbench.single_carton.geometry import rigid
from unloading_sim.workbench.single_carton import top_grip as tg
rec = Path(sys.argv[1]); cfg = load(sys.argv[2]); want = sys.argv[3] if len(sys.argv) > 3 else None
obs = json.loads((rec/'observation.json').read_text())
with np.load(rec/'observation.npz') as s: rgb, depth = s['rgb'], s['depth']
with np.load(rec/'segmentation.npz') as s: masks = tuple(s[f'mask_{i}'].astype(bool) for i in range(len(s.files)))
old = json.loads((rec/'geometry.json').read_text())
frame = SimpleNamespace(observation_id=obs['observation_id'], rgb=rgb, depth=depth, intrinsics=obs['intrinsics'],
                        depth_scale_m=obs['depth_scale_m'], stamp=SimpleNamespace(source='X'))
boxes, rej = recover_boxes(frame, obs['T_world_camera'], old['detections'], masks, cfg.get('geometry'),
                           cfg['site'].get('workspace_bounds_m'), options=box_options(cfg))
_, _, valid, world = _valid_world_points(frame, rigid(obs['T_world_camera']))
setting = tg.grip_face_settings(cfg['grip_face_policy'])
for box in boxes:
    if tg.bound_face_kind(box) != 'front': continue
    z = tg.measured_top_z(box)
    if z is None or z > setting['max_top_z_m']: continue
    if want and not box['id'].endswith(want): continue
    m = box['measured_box']; top = tg.measured_plane(box, tg.FACE_DIRECTION['top'])
    T = rigid(m['pose']); h = np.asarray(m['size_m'])/2
    mask = masks[box['detection_index']]; sel = mask & valid
    p = world[sel]; local = (p-T[:3, 3])@T[:3, :3]
    near = abs((p-top['center'])@top['normal']) <= tg.TOP_BAND_M
    inside = (abs(local[:, 1]) <= h[1]+tg.FOOTPRINT_MARGIN_M) & (abs(local[:, 2]) <= h[2]+tg.FOOTPRINT_MARGIN_M)
    k = near & inside; s = p[k]
    R = tg._pose(T)[:3, :3]; c = T[:3, 3]; hn = np.asarray(tg._size(m['size_m']))/2
    t = float(top['normal']@(top['center']-c)/(top['normal']@R[:, 2]))
    hts = (s-c)@R[:, 2]-t
    # own plane fit
    A = np.c_[s[:, :2], np.ones(len(s))]; coef, *_ = np.linalg.lstsq(A, s[:, 2], rcond=None)
    n_fit = np.array([-coef[0], -coef[1], 1.]); n_fit /= np.linalg.norm(n_fit)
    res = (s-s.mean(0))@n_fit
    ang = lambda a, b: float(np.degrees(np.arccos(np.clip(abs(a@b), -1, 1))))
    print(box['id'], 'samples', len(s), 'z', round(z, 4))
    print(' angle(top plane normal, box Z) deg', round(ang(top['normal'], R[:, 2]), 3), ' angle(own fit, box Z)', round(ang(n_fit, R[:, 2]), 3),
          ' angle(own fit, base Z)', round(ang(n_fit, np.array([0, 0, 1.])), 3))
    print(' heights along box Z above t (mm): max %.2f p99.9 %.2f p99.5 %.2f p99 %.2f p95 %.2f median %.2f' % tuple(
        1e3*np.quantile(hts, q) for q in (1, .999, .995, .99, .95, .5)))
    print(' residual to own fit (mm): max %.2f p99.9 %.2f p99 %.2f min %.2f std %.2f' % (1e3*res.max(), 1e3*np.quantile(res, .999),
          1e3*np.quantile(res, .99), 1e3*res.min(), 1e3*res.std()))
    # where along the face (box X, Y) are the high samples
    u = (s-c)@R[:, 0]; v = (s-c)@R[:, 1]
    print(' face u range', round(u.min(), 3), round(u.max(), 3), ' v range', round(v.min(), 3), round(v.max(), 3), '(box X = old Z (front normal, toward robot?) )')
    print(' box X in base', np.round(R[:, 0], 3), ' box Y', np.round(R[:, 1], 3))
    for thr in (.003, .0035, .004, .0045):
        hi = hts > thr
        print('  > %.1f mm: %d samples, u %s v %s' % (thr*1e3, hi.sum(), np.round([u[hi].min(), u[hi].max()], 3) if hi.any() else '-',
              np.round([v[hi].min(), v[hi].max()], 3) if hi.any() else '-'))
    # tilt-only explanation: height predicted by the own-fit plane at each sample, along box Z
    pred = hts - res/ max(1e-9, abs(n_fit@R[:, 2]))
    print(' own-fit plane height along box Z over the face (mm): min %.2f max %.2f' % (1e3*pred.min(), 1e3*pred.max()))
    # pixel position of high samples: distance to mask border
    dist = ndimage.distance_transform_edt(mask)
    rows, cols = np.nonzero(sel); kk = np.nonzero(k)[0]
    d = dist[rows[kk], cols[kk]]
    for thr in (.004,):
        hi = hts > thr
        print('  high (>4 mm) samples: px distance to mask border min %.1f median %.1f max %.1f; all samples median %.1f' % (
              d[hi].min(), np.median(d[hi]), d[hi].max(), np.median(d)) if hi.any() else '  none')
    hi = hts > .004
    np.savez(Path(sys.argv[4] if len(sys.argv) > 4 else '.')/f"{box['id'][:8]}.npz",
             rows=rows[kk], cols=cols[kk], hts=hts, u=u, v=v, res=res)
    # interior-only (>= band px from the mask border): plane, tilt vs box Z, heights along box Z
    for band in (0, 4, 6, 8):
        ki = d >= band if band else np.ones(len(d), bool)
        si = s[ki]; Ai = np.c_[si[:, :2], np.ones(len(si))]; ci, *_ = np.linalg.lstsq(Ai, si[:, 2], rcond=None)
        ni = np.array([-ci[0], -ci[1], 1.]); ni /= np.linalg.norm(ni); ri = (si-si.mean(0))@ni
        hi_ = hts[ki]
        print('  band %d px: n %d, fit vs box Z %.3f deg, resid std %.2f max %.2f mm; height along box Z max %.2f p99.9 %.2f mm; u-range %.3f..%.3f' % (
            band, ki.sum(), ang(ni, R[:, 2]), 1e3*ri.std(), 1e3*ri.max(), 1e3*hi_.max(), 1e3*np.quantile(hi_, .999), u[ki].min(), u[ki].max()))
    print(' pixel footprint at the face ~', 'camera height z', np.round(np.asarray(obs['T_world_camera'])[2][3], 3) if np.asarray(obs['T_world_camera']).shape == (4, 4) else obs['T_world_camera'])
