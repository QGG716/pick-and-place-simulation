"""Offline check of far_edge_length on saved field frames: read-only, no robot, no planning.
usage: python tools/replay_far_edge_length.py --module far_edge_length.py FRAME_DIR..."""
import argparse
import importlib.util
import json
from pathlib import Path

import numpy as np

TYPES = {'SMALL_175': (.175, .133, .113), 'LARGE_213': (.213, .140, .113), 'LARGE_233': (.233, .160, .133), 'LARGE_233_168': (.233, .168, .133)}
TOLERANCE = .012


def matches(span):
    """Types whose two edges both lie within the tolerance: {(name, height)}."""
    out = set()
    for name, e in TYPES.items():
        for i, j, k in ((0, 1, 2), (0, 2, 1), (1, 2, 0)):
            if abs(max(span) - max(e[i], e[j])) <= TOLERANCE and abs(min(span) - min(e[i], e[j])) <= TOLERANCE:
                out.add((name, e[k]))
    return sorted(out)


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--module', required=True); parser.add_argument('frames', nargs='+', type=Path)
    args = parser.parse_args()
    spec = importlib.util.spec_from_file_location('far_edge_length', args.module); F = importlib.util.module_from_spec(spec); spec.loader.exec_module(F)
    for d in args.frames:
        geometry = json.loads((d / 'geometry.json').read_text()); o = json.loads((d / 'observation.json').read_text())
        z = np.load(d / 'observation.npz'); seg = np.load(d / 'segmentation.npz'); K = o['intrinsics']; T = np.array(o['T_world_camera'], float)
        depth = z['depth'] * float(o.get('depth_scale_m') or .001); v, u = np.indices(depth.shape)
        rays = np.stack([(u - K['ppx']) / K['fx'], (v - K['ppy']) / K['fy'], np.ones(depth.shape)], -1) @ T[:3, :3].T
        points = np.where((depth > 0)[..., None], rays * depth[..., None] + T[:3, 3], np.nan)
        found = [(b['detection_index'], b['faces'][0], b['quality']['measured_face_size_m'], 'MEASURED') for b in geometry['boxes']]
        for r in geometry['rejected']:
            e = r.get('evidence') or {}
            if e.get('observed_face') and e.get('measured_face_size_m'):
                found.append((r['detection_index'], e['observed_face'], e['measured_face_size_m'], e.get('measurement_failure') or r['reason']))
        for k, f, size, state in sorted(found, key=lambda x: x[0]):
            n = np.array(f['normal'], float); mask = seg[f'mask_{k}'] > 0
            if n[2] < .9 or state == 'VISIBLE_FACE_INSUFFICIENT_BOUNDARY_COVERAGE':
                continue
            axes = np.array([f['u'], f['v']], float); c = np.array(f['center_m'], float)
            with np.errstate(all='ignore'):
                off = np.abs((points - c) @ n)
            # The field keeps only the returns on its fitted plane; use the band that gives the field's own length again.
            tries = []
            for band in np.arange(.0015, .0081, .0005):
                q = (points[mask & (off < band)] - c) @ axes.T; b = np.quantile(q, [.002, .998], axis=0)
                tries.append((abs(max(b[1] - b[0]) - max(size)), band, b[0], b[1]))
            _, band, lo, hi = min(tries, key=lambda x: x[0])
            axis, _, bound, rec = F.far_edge(mask, points, rays, T[:3, 3], c, n, axes, lo, hi)
            before = sorted(size); after = list(before)
            if bound is not None:
                after[1] = rec['outline_length_m']
            heights = sorted({h for _, h in matches(after)})
            chosen, seam = F.seam_height(mask, points, rays, T[:3, 3], z['rgb'], c, n, heights)
            mm = lambda x: [round(1000 * a) for a in x]
            print(d.name[:8], 'det', k, state, '| field', mm(before), 'reproduced', mm(sorted(hi - lo)), 'band', round(1000 * band, 1), '| length', rec['status'],
                  'gain', round(1000 * rec.get('gain_m', 0), 1), '->', mm(after), '| types before', matches(before), 'after', matches(after),
                  '| seam', seam['status'], round(1000 * seam.get('seam_m', 0)), 'ratio', round(seam.get('peak_ratio', 0), 1), 'height', chosen, flush=True)


if __name__ == '__main__':
    main()
