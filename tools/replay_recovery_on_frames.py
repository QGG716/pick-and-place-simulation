"""The real box recovery on saved field frames: the settings recorded in the frame, then with the 2026-12-23 options added.
Read-only, no robot, no planning. usage: PYTHONPATH=src python tools/replay_recovery_on_frames.py FRAME_DIR..."""
import copy
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from unloading_sim.workbench.single_carton import far_edge_length as F, layered
from unloading_sim.workbench.single_carton.measured_envelope import image_border_policy, missing_boundary_policy
from unloading_sim.workbench.single_carton.perception import recover_boxes

KEYS = {'DEFAULT_SIZE': 'missing_boundary_policy', 'ACCEPT_CONNECTED_SIDE_SUPPORT_BEFORE_UNION': 'clipped_side_consistency',
        'BOUND_BY_MAX_CARTON_EXTENT': 'single_face_depth_policy', 'CLIPPED_EDGE_AT_CARTON_TYPE': 'image_border_policy',
        'SAMPLES_BEYOND_ADJACENT_FACE_NOT_THIS_CARTON': 'face_common_edge_policy', 'MASK_RGB_EDGE_COINCIDENT': 'coplanar_seam_policy',
        'CARTON_COLOUR_DIFFERS_FROM_SURROUNDINGS': 'rgb_color_boundary_policy',
        'INVALID_BAND_BEFORE_FARTHER_RETURN_IS_BACKGROUND': 'stereo_shadow_boundary_policy',
        'CARTON_BEHIND_BEYOND_THE_TYPE_THICKNESS': 'side_beyond_type_thickness_policy',
        'CUBOID_FITTED_TO_BOTH_FACES': 'nonperpendicular_faces_policy', 'ROUNDED_EDGE_WIDER_BAND': 'adjacent_face_edge_policy'}
# Field options that leave no record in a frame where they changed nothing (docs/evidence/20261216_fast_cycle, 20261222_nonperpendicular,
# 20261223_front_over_lower_carton, 20261223_surface_growth_and_late_plan). Whether they were on shows in SAME / DIFFERS below.
SITE = dict(side_beyond_type_thickness_policy=dict(mode='CARTON_BEHIND_BEYOND_THE_TYPE_THICKNESS', basis='site options 2026-12-23',
                                                   clipped_by_image='CUT_AT_THE_TYPE_THICKNESS_TOO'),
            nonperpendicular_faces_policy=dict(mode='CUBOID_FITTED_TO_BOTH_FACES', max_error_deg=3, basis='site options 2026-12-22'),
            adjacent_face_edge_policy=dict(mode='ROUNDED_EDGE_WIDER_BAND', band_m=.008, min_plane_pixels=900, basis='site options 2026-12-16'))
NEW = dict(far_edge_length_policy=dict(mode=F.LENGTH_MODE, basis='replay'), type_height_from_seam_policy=dict(mode=F.SEAM_MODE, basis='replay'),
           lone_top_type_height_policy=dict(mode=F.LONE_TOP_MODE, basis='replay'))


def recorded(node, out):
    if isinstance(node, dict):
        for value in node.values():
            if isinstance(value, dict) and value.get('mode') in KEYS:
                out.setdefault(KEYS[value['mode']], value)
            recorded(value, out)
    elif isinstance(node, list):
        for value in node[:40]:
            recorded(value, out)
    return out


def geometry_of(saved):
    """The recorded policies this tree knows; what it had to leave out is returned too."""
    out = copy.deepcopy(recorded(saved, {})); dropped = []
    border = out.get('image_border_policy')
    if border:
        for key in set(border) - {'mode', 'basis', 'partly_seen_carton'}:
            dropped.append('image_border_policy.' + key); border.pop(key)
    missing = out.get('missing_boundary_policy')
    if missing:
        for key in set(missing) - {'mode', 'size_m', 'basis', 'facing', 'thickness_check', 'carton_types'}:
            dropped.append('missing_boundary_policy.' + key); missing.pop(key)
        for key in set(missing.get('carton_types') or {}) - {'types', 'basis', 'face_match', 'support_bound_match', 'own_surface_growth'}:
            dropped.append('carton_types.' + key); missing['carton_types'].pop(key)
        missing_boundary_policy(out)
    image_border_policy(out)
    from unloading_sim.workbench.single_carton.optimization_defaults import GEOMETRY
    for key, value in {**SITE, **GEOMETRY}.items():
        out.setdefault(key, copy.deepcopy(value))
    out.update(size_policy='MEASURED_PER_INSTANCE', size_policy_basis='replay', max_carton_extent_m=.25, max_carton_extent_basis='replay')
    return out, dropped


def show(tag, boxes, rejected):
    for b in boxes:
        q = b['quality']; mm = lambda v: [round(1000 * x) for x in v]
        try:
            height = layered.measure(b, 0.)
            bottom = f"top {1000 * height['top_m']:.0f} bottom {'None' if height['bottom_rest_m'] is None else round(1000 * height['bottom_rest_m'])} {height['bottom_source']}"
        except ValueError as error:
            bottom = str(error)
        types = ((b.get('uncertainty') or {}).get('thickness_check') or {}).get('carton_type') or {}
        print(' ', tag, 'BOX', b['detection_index'], 'face', mm(q['measured_face_size_m']), 'thickness', None if q['measured_thickness_m'] is None else round(1000 * q['measured_thickness_m']),
              'consistency', round(q['surface_consistency'], 3), 'envelope', mm(b['size_m']), types.get('name'), '|', bottom, '| length', (q.get('far_edge_length') or {}).get('status'),
              '| seam', (q.get('type_height_from_seam') or {}).get('status'), '| lone', (q.get('lone_top_type_height') or {}).get('status'))
    for r in rejected:
        e = r.get('evidence') or {}
        print(' ', tag, 'REJ', r['detection_index'], r['reason'], e.get('measurement_failure'), e.get('surface_consistency'),
              (e.get('far_edge_length') or {}).get('status'), json.dumps(e.get('type_height_from_seam')))


def compare(saved, boxes, rejected, tolerance_m=.0005):
    """Per detection: accepted or refused alike, and the measured face, thickness, consistency, envelope and pose."""
    out = []; now = {b['detection_index']: b for b in boxes}; then = {b['detection_index']: b for b in saved['boxes']}
    for i in sorted(set(now) | set(then)):
        if i not in now or i not in then:
            out.append(f"det {i} {'only in the field' if i in then else 'only here'}"); continue
        a, b = then[i], now[i]
        for name, value in (('face', lambda x: x['quality']['measured_face_size_m']), ('thickness', lambda x: x['quality']['measured_thickness_m'] or 0.),
                            ('consistency', lambda x: x['quality']['surface_consistency']), ('envelope', lambda x: x['size_m']), ('pose', lambda x: x['pose'])):
            d = float(np.max(np.abs(np.asarray(value(a), float) - np.asarray(value(b), float))))
            if d > (.002 if name in ('consistency', 'pose') else tolerance_m):
                out.append(f'det {i} {name} {d:.4f}')
    why = lambda rows: {r['detection_index']: (r['reason'], (r.get('evidence') or {}).get('measurement_failure')) for r in rows}
    a, b = why(saved['rejected']), why(rejected)
    return out + [f'det {i} refusal {a.get(i)} -> {b.get(i)}' for i in sorted(set(a) | set(b)) if a.get(i) != b.get(i)]


def main():
    for d in map(Path, sys.argv[1:]):
        saved = json.loads((d / 'geometry.json').read_text()); o = json.loads((d / 'observation.json').read_text())
        z = np.load(d / 'observation.npz'); seg = np.load(d / 'segmentation.npz')
        n = len(saved['detections']); masks = [seg[f'mask_{i}'] > 0 for i in range(n)]
        frame = SimpleNamespace(observation_id=o['observation_id'], intrinsics=o['intrinsics'], depth_scale_m=o['depth_scale_m'], rgb=z['rgb'],
                                depth=z['depth'], device_id=o.get('serial'), frame_id='camera_optical', aligned_to='color', stream=o.get('stream'))
        geometry, dropped = geometry_of(saved)
        bounds = next((r['evidence']['workspace_bounds_m'] for r in saved['rejected'] if (r.get('evidence') or {}).get('workspace_bounds_m')), None)
        print('==', d.name[:8], 'not known to this tree:', dropped, 'coeffs', o['intrinsics'].get('coeffs'))
        for b in saved['boxes']:
            q = b['quality']; print('  FIELD BOX', b['detection_index'], [round(1000 * x) for x in q['measured_face_size_m']], q['measured_thickness_m'], round(q['surface_consistency'], 3), 'envelope', [round(1000 * x) for x in b['size_m']])
        for r in saved['rejected']:
            print('  FIELD REJ', r['detection_index'], r['reason'], (r.get('evidence') or {}).get('measurement_failure'), (r.get('evidence') or {}).get('surface_consistency'))
        for tag, extra in (('OFF', {}), ('ON ', NEW)):
            boxes, rejected = recover_boxes(frame, np.array(o['T_world_camera'], float), copy.deepcopy(saved['detections']), masks, dict(geometry, **extra), bounds)
            show(tag, boxes, rejected)
            if tag == 'OFF':
                differs = compare(saved, boxes, rejected)
                print('  OFF against the field record:', 'SAME' if not differs else 'DIFFERS ' + '; '.join(differs))


if __name__ == '__main__':
    main()
