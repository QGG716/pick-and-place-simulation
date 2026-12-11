"""Batch pick from one observation (task 2026-12-03 step 6, user decisions B1-B8).

Pure helpers used by the continuous job's batch mode: the predicted scene after
some cartons of the batch-head frame were taken (6c), the local depth recheck
between cartons (6d) and the batch validity (6e). Nothing here moves anything,
talks to a device or changes a threshold; every check reuses the existing
criteria. Physical acceptance stays NOT_RUN.
"""
from __future__ import annotations

from copy import deepcopy

import numpy as np

# Hidden extent behind a face the frame could not see through (AGENTS 11-19: the
# configured maximum carton extent, 0.40 m; the unresolved-neighbour extrusion).
HIDDEN_EXTENT_M = 0.40
HIDDEN_BASIS = ('TASK_2026_12_03_6C_SPACE_BEHIND_A_TAKEN_CARTON_WAS_NOT_SEEN_IN_THE_BATCH_FRAME: '
                'kept as an obstacle like the existing unresolved-neighbour extrusion (max carton extent along the '
                'horizontal direction away from the camera); never free space')
GEOMETRY_ONLY = ('observed', 'neighbor_shadow')

# User decision 2026-12-06 (relayed by the session "连续作业1和2的改动展示", scope chosen by the user in
# this session: "整块不加，且箱间复核先不做"): the space behind a taken carton that the batch-head frame did
# not see may be left out of the predicted scene entirely, because it cannot be estimated and a wrong
# estimate (the 0.40 m extrusion with the taken envelope's padded width) rejects the next cartons
# (0f variant: 22 of 25 second cartons had it within 10 mm of their envelope, 15 below the 2.4 mm pair
# clearance). Explicit switch continuous_job.batch.hidden_behind_taken, absent = OBSTACLE (unchanged).
# The between-carton recheck is unchanged (not extended to that space, by the same decision).
HIDDEN_BEHIND_MODES = ('OBSTACLE', 'NOT_ADDED')
HIDDEN_NOT_ADDED_BASIS = ('USER_DECISION_2026_12_06_UNSEEN_SPACE_BEHIND_A_TAKEN_CARTON_NOT_ADDED: the batch-head frame did '
                          'not see it, so it cannot be estimated and a wrong estimate would decide the remaining cartons\' '
                          'plans; not sensor-proven free space; the between-carton recheck is unchanged (user: "整块不加，'
                          '且箱间复核先不做")')


# User decision 2026-12-10 "删掉已取箱的残块" (offline replays of the 12-09 field frames: the transfer of the last carton of
# 466f306f / 5303a106 was rejected at 6 % of every direct line by a 6 x 2 x 7 mm piece of observed returns in the seam with
# the middle carton taken earlier in the batch, bound to the target as its adjacent contact; the carton those returns
# belonged to was gone). Explicit switch continuous_job.batch.taken_carton_pieces {mode: REMOVED_WITH_TAKEN_CARTON | KEPT,
# max_distance_m, basis}, absent = KEPT (unchanged). In the batch predicted scene an adjacent-contact piece made from
# observed returns, bound to a carton that is still on the stack, is removed when the nearest measured carton of the
# batch-head frame to it (other than the carton it is bound to) is a taken one, within max_distance_m of that carton's
# envelope: the piece is that touching neighbour's returns at the contact plane (adjacent_contact.tag_neighbours), and
# the neighbour is gone. Pieces bound to a taken carton, pieces cut from neighbour shadows or measured cartons, and every
# other object are unchanged. 0.01 m is the implementer's value pending user review.
TAKEN_PIECE_MODES = ('KEPT', 'REMOVED_WITH_TAKEN_CARTON')
TAKEN_PIECE_DISTANCE_M = .01
TAKEN_PIECE_DISTANCE_LIMITS_M = (0., .02)


def taken_pieces_settings(value):
    """Validated ``continuous_job.batch.taken_carton_pieces`` -> {mode, max_distance_m, basis} or None (KEPT, unchanged)."""
    if value is None:
        return None
    if not isinstance(value, dict) or value.get('mode') not in TAKEN_PIECE_MODES or set(value) - {'mode', 'max_distance_m', 'basis'}:
        raise ValueError('CONTINUOUS_BATCH_TAKEN_CARTON_PIECES_INVALID: {mode: REMOVED_WITH_TAKEN_CARTON|KEPT, max_distance_m 0-0.02, basis}')
    if value['mode'] == 'KEPT':
        return None
    distance = value.get('max_distance_m', TAKEN_PIECE_DISTANCE_M)
    if (type(distance) not in (int, float) or not TAKEN_PIECE_DISTANCE_LIMITS_M[0] <= distance <= TAKEN_PIECE_DISTANCE_LIMITS_M[1]
            or not str(value.get('basis', '')).strip()):
        raise ValueError('CONTINUOUS_BATCH_TAKEN_CARTON_PIECES_INVALID: {mode: REMOVED_WITH_TAKEN_CARTON|KEPT, max_distance_m 0-0.02, basis}')
    return dict(mode=value['mode'], max_distance_m=float(distance), basis=str(value['basis']))


def _vertices(o):
    if 'convex_mesh' in o:
        T = np.asarray(o.get('pose', np.eye(4)), float)
        return np.asarray(o['convex_mesh']['vertices'], float) @ T[:3, :3].T + T[:3, 3]
    if 'size' in o and 'pose' in o:
        return _obb_corners(o['pose'], o['size'])
    return None


def _distance_to_box(points, box):
    """Smallest distance of ``points`` to ``box``'s envelope (0 inside). Over vertices only: never smaller than the
    true distance of their hull, so a piece is never attributed to a carton it does not reach."""
    T = np.asarray(box['pose'], float); h = np.asarray(box['size_m'], float) / 2
    local = (np.asarray(points, float) - T[:3, 3]) @ T[:3, :3]
    return float(np.min(np.linalg.norm(np.maximum(np.abs(local) - h, 0.), axis=1)))


def taken_carton_piece(o, boxes, taken, max_distance_m):
    """None, or the record of an adjacent-contact piece of observed returns that belongs to a taken carton."""
    if o.get('category') != 'adjacent_contact' or o.get('original_category') != 'observed':
        return None
    bound = o.get('supports_target_id')
    if bound is None or bound in taken:
        return None
    points = _vertices(o)
    if points is None:
        return None
    distances = sorted((_distance_to_box(points, b), b['id']) for b in boxes if b['id'] != bound)
    if not distances:
        return None
    nearest, owner = distances[0]
    if owner not in taken or nearest > max_distance_m + 1e-12:
        return None
    if len(distances) > 1 and distances[1][1] not in taken and distances[1][0] <= nearest + 1e-9:
        return None                       # as near to a carton still on the stack: not attributed
    return dict(id=o['id'], bound_to=bound, taken_carton=owner, distance_m=nearest, original_id=o.get('original_id'))


def hidden_behind_settings(value):
    """Validated ``continuous_job.batch.hidden_behind_taken`` -> {mode, basis}; absent -> OBSTACLE (unchanged)."""
    if value is None:
        return dict(mode='OBSTACLE', basis=HIDDEN_BASIS)
    if not isinstance(value, dict) or value.get('mode') not in HIDDEN_BEHIND_MODES:
        raise ValueError('CONTINUOUS_BATCH_HIDDEN_BEHIND_TAKEN_INVALID: {mode: OBSTACLE|NOT_ADDED, basis}')
    if value['mode'] == 'NOT_ADDED' and not str(value.get('basis', '')).strip():
        raise ValueError('CONTINUOUS_BATCH_HIDDEN_BEHIND_TAKEN_BASIS_REQUIRED')
    return dict(mode=value['mode'], basis=str(value.get('basis') or HIDDEN_BASIS))


def _obb_corners(pose, size):
    T = np.asarray(pose, float); h = np.asarray(size, float) / 2
    signs = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    return (T[:3, :3] @ (signs * h).T).T + T[:3, 3]


def _inside(points, pose, size, tol=1e-9):
    T = np.asarray(pose, float); h = np.asarray(size, float) / 2
    local = (np.asarray(points, float) - T[:3, 3]) @ T[:3, :3]
    return bool(np.all(np.abs(local) <= h + tol))


def hidden_volume(box, camera_position, extent_m=HIDDEN_EXTENT_M):
    """OBB behind ``box``'s envelope, away from the camera (horizontal), ``extent_m`` deep.

    The envelope axis most aligned with that direction is extended from the
    envelope's far face; the other two axes keep the envelope's full size.
    """
    T = np.asarray(box['pose'], float); size = np.asarray(box['size_m'], float)
    away = T[:3, 3] - np.asarray(camera_position, float); away[2] = 0.
    if np.linalg.norm(away) < 1e-9:
        away = np.array([1., 0., 0.])
    away /= np.linalg.norm(away)
    dots = T[:3, :3].T @ away
    axis = int(np.argmax(np.abs(dots))); sign = 1. if dots[axis] >= 0 else -1.
    out_size = size.copy(); out_size[axis] = extent_m
    pose = T.copy(); pose[:3, 3] = T[:3, 3] + T[:3, axis] * sign * (size[axis] / 2 + extent_m / 2)
    return dict(id='batch_hidden_behind_' + str(box['id']), category='neighbor_shadow', pose=pose.tolist(), size=out_size.tolist(),
                basis=HIDDEN_BASIS, behind_taken_carton=box['id'], axis=axis, direction=sign)


SUPPORT_CLIP_BASIS = ('User decision 2026-12-04 "可以，按建议裁" (0f: 14/25 second cartons rejected by the taken '
                      "carton's resting support body): a support body bound to a taken carton is clipped laterally to "
                      "that carton's envelope footprint (envelope incl. its pad) and kept; depth and height unchanged; "
                      'measured beside/interface pieces unchanged; the rest of the lower is represented by the remaining '
                      "cartons' own supports")


TAKEN_SHARED_LOWER_BASIS = ('User decision 2026-12-05 "可以，按共用下层箱裁" (0f with the footprint clip: 7/25 second '
                            "cartons still rejected by the 7 mm strip of the taken carton's clipped support body, carrying "
                            "the taken carton's support plane): inside a batch a taken carton stays an other upper of the "
                            'same lower for the 11-26 shared-lower rule (stack_support.shared_lower_world): its support body '
                            "is kept only on its own side of the next target's adjacent contact plane facing it (else the "
                            "target envelope's lateral side) and is the target's adjacent contact there (payload only, "
                            'detach only, 0.4 mm)')


def _support_body(o):
    """A complete support body (not a measured beside/interface piece, not a rest-overlap piece)."""
    return (o.get('category') == 'confirmed_stack_support' and 'pose' in o and 'size' in o and o.get('supports_target_id')
            and not o.get('beside_piece_of') and not o.get('interface_piece_of') and not o.get('rule'))


def clip_support_to_footprint(o, box):
    """(object or None, record): ``o`` cut along its own lateral axis (pose column 1) to ``box``'s envelope.

    The body frame is (front, lateral, plane normal); only the lateral extent
    changes, to its intersection with the envelope corners' lateral range.
    None when the intersection is empty.
    """
    T = np.asarray(o['pose'], float); size = np.asarray(o['size'], float); y = T[:3, 1]
    lo, hi = -size[1] / 2, size[1] / 2
    e = (_obb_corners(box['pose'], box['size_m']) - T[:3, 3]) @ y
    new_lo, new_hi = max(lo, float(e.min())), min(hi, float(e.max()))
    record = dict(object_id=o['id'], bound_to=o['supports_target_id'], lateral_axis_world=y.tolist(),
                  original_lateral_m=[lo, hi], envelope_lateral_m=[float(e.min()), float(e.max())], basis=SUPPORT_CLIP_BASIS)
    if new_hi <= new_lo:
        return None, dict(record, result='REMOVED_NO_LATERAL_OVERLAP_WITH_TAKEN_ENVELOPE')
    if new_lo <= lo and new_hi >= hi:
        return o, dict(record, result='UNCHANGED_WITHIN_TAKEN_ENVELOPE')
    out = deepcopy(o); pose = T.copy(); pose[:3, 3] = T[:3, 3] + y * (new_lo + new_hi) / 2
    out['pose'] = pose.tolist(); out['size'] = [float(size[0]), new_hi - new_lo, float(size[2])]
    record = dict(record, result='CLIPPED_TO_TAKEN_ENVELOPE_FOOTPRINT', lateral_m=[new_lo, new_hi])
    out['batch_footprint_clip'] = record
    return out, record


def predicted_scene(scene, boxes, taken_ids, camera_position, extent_m=HIDDEN_EXTENT_M, hidden_behind=None, taken_pieces=None):
    """(scene, boxes, evidence) of the batch-head frame after ``taken_ids`` were picked.

    - the taken measured boxes leave ``boxes`` (their envelopes, uncertainty
      and the returns they claimed go with them);
    - geometry-only RGB-D objects lying entirely inside a taken envelope are
      removed (normally none: the scene claimed those returns for the box);
    - the space behind each taken envelope, which this frame did not see, is
      added as a ``neighbor_shadow`` obstacle (``hidden_volume``); with
      ``hidden_behind={'mode': 'NOT_ADDED', ...}`` (user decision 2026-12-06)
      it is not added, only recorded (``unseen_behind_taken``);
    - a support body bound to a taken carton is clipped laterally to that
      carton's envelope footprint and kept (``clip_support_to_footprint``;
      user decision 2026-12-04);
    - the taken boxes' geometry is carried as ``batch_taken_boxes`` so that the
      planner keeps applying the 11-26 shared-lower rule to their support
      bodies (user decision 2026-12-05; planner.target_world);
    - with ``taken_pieces={'mode': 'REMOVED_WITH_TAKEN_CARTON', ...}`` (user
      decision 2026-12-10 "删掉已取箱的残块") an adjacent-contact piece of
      observed returns whose nearest other measured carton is a taken one is
      removed with it (``taken_carton_piece``);
    - every other object (measured support pieces, adjacent pieces, layout,
      boundaries, shadows, unknown policy) is kept unchanged.
    """
    pieces = taken_pieces_settings(taken_pieces)
    taken = set(taken_ids)
    gone = [b for b in boxes if b['id'] in taken]
    if len(gone) != len(taken):
        raise ValueError('PREDICTED_SCENE_UNKNOWN_TAKEN_BOX:' + ','.join(sorted(taken - {b['id'] for b in gone})))
    left = [b for b in boxes if b['id'] not in taken]
    by_id = {b['id']: b for b in gone}
    world = []
    removed = []
    clipped = []
    residues = []
    for o in scene['world']:
        if pieces is not None:
            residue = taken_carton_piece(o, boxes, taken, pieces['max_distance_m'])
            if residue is not None:
                residues.append(residue)
                continue
        if _support_body(o) and o['supports_target_id'] in by_id:
            o, record = clip_support_to_footprint(o, by_id[o['supports_target_id']])
            clipped.append(record)
            if o is None:
                continue
        if o.get('category') in GEOMETRY_ONLY and 'size' in o and 'pose' in o:
            corners = _obb_corners(o['pose'], o['size'])
            if any(_inside(corners, b['pose'], b['size_m']) for b in gone):
                removed.append(o['id'])
                continue
        world.append(o)
    behind = hidden_behind_settings(hidden_behind)
    unseen = [hidden_volume(b, camera_position, extent_m) for b in gone]
    hidden = unseen if behind['mode'] == 'OBSTACLE' else []
    out = deepcopy({k: v for k, v in scene.items() if k != 'world'})
    out['world'] = world + hidden
    if behind['mode'] == 'OBSTACLE':
        rule = dict(basis=HIDDEN_BASIS, rule='TAKEN_ENVELOPES_REMOVED_HIDDEN_SPACE_KEPT_AS_OBSTACLE')
    else:
        # Recorded only (geometry of the space the obstacle would have had), never a world object.
        rule = dict(basis=behind['basis'], rule='TAKEN_ENVELOPES_REMOVED_UNSEEN_SPACE_BEHIND_NOT_ADDED',
                    hidden_behind_taken='NOT_ADDED', recheck='UNCHANGED_NOT_EXTENDED_TO_THE_UNSEEN_SPACE',
                    unseen_behind_taken=[dict(id=h['id'], behind_taken_carton=h['behind_taken_carton'], pose=h['pose'],
                                              size=h['size'], status='NOT_ADDED_NOT_SENSOR_FREE_SPACE') for h in unseen])
    out['batch_prediction'] = dict(taken=sorted(taken), removed_geometry_only=removed, hidden_volumes=[h['id'] for h in hidden],
                                   **rule,
                                   taken_support_bodies=clipped, taken_support_rule='CLIPPED_LATERALLY_TO_TAKEN_ENVELOPE_FOOTPRINT',
                                   taken_shared_lower_rule='SHARED_LOWER_WORLD_WITH_TAKEN_CARTONS_AS_OTHER_UPPERS',
                                   taken_shared_lower_basis=TAKEN_SHARED_LOWER_BASIS)
    if pieces is not None:
        out['batch_prediction'].update(taken_carton_pieces=dict(pieces, rule='OBSERVED_ADJACENT_PIECES_NEAREST_A_TAKEN_CARTON_REMOVED',
                                                                removed=residues))
    # User decision 2026-12-05: the planner keeps applying the 11-26
    # shared-lower rule to a taken carton's support body
    # (planner.target_world); only the geometry that rule reads is carried.
    out['batch_taken_boxes'] = [dict(id=b['id'], pose=deepcopy(b['pose']), size_m=deepcopy(b['size_m']),
                                     corners_m=deepcopy(b['corners_m']) if 'corners_m' in b else
                                     _obb_corners(b['pose'], b['size_m']).tolist()) for b in gone]
    return out, left, out['batch_prediction']


# -- 6d: local depth recheck between cartons --------------------------------------------

SAME_VIEW_J1_RAD = np.deg2rad(.02)          # the existing stationary range: same view, compare pixel by pixel
# Round 2 (task 2026-12-05 section 2.1, user decision D6): a current point counts as
# "inside the taken space" only inside the taken carton's NOMINAL measured box shrunk
# inwards by 10 mm and outside every remaining carton's envelope. The padded collision
# envelope (pad, interval bounds, conservative hidden depth) contains the neighbour's
# side face that the pick has just exposed, so the envelope rule rejected the most
# common case (same row, adjacent carton). A neighbour sliding into the slot or a
# carton dropping into it still lies inside the nominal volume.
TAKEN_INNER_SHRINK_M = .010
TAKEN_RULE = 'NOMINAL_MEASURED_BOX_SHRUNK_10MM_OUTSIDE_REMAINING_ENVELOPES'
TAKEN_RULE_LEGACY = 'COLLISION_ENVELOPE'     # 12-03 rule; kept only to evaluate old against new on saved frames
NEW_POINT_DEPTH_M = .004                    # target_unchanged depth criterion, reused for "in front of what was seen"
COHERENT_PIXELS = 9                         # unchanged(): isolated speckles ignored, >= 9 connected pixels rejected
SWEEP_VOXEL_M = .01

# User question 2026-12-11 "抓取失败是正常的，'箱间深度复核'是不是太严格了" (field job 5d1d12cc, batch 1: the
# next carton had not moved - median depth difference 0.0 mm - but 7.5 % of its mask pixels differed by more
# than 4 mm, almost all along the mask border (2.7 % inside a 7 px border), against the 5 % limit; and 12
# connected pixels 4 mm in front of the head frame at its lower corner failed the free-space item at >= 9 px).
# ``continuous_job.batch.recheck_tolerance {mode: MASK_EDGE_BAND_AND_SPECKLE, target_edge_band_px,
# coherent_pixels, basis}`` (absent = unchanged): target_unchanged judges the next carton's mask without a
# band of target_edge_band_px pixels along its border (depth jumps there are stereo noise at the carton's
# outline; coverage, 4 mm, 5 % and colour unchanged), and the free-space item fails only on a coherent new
# region of at least coherent_pixels pixels (4 mm in front of what was seen, taken space, sweep unchanged).
# Values 7 px / 30 px are the implementer's (30 px is about 5 x 5 mm at the stack's 0.6 m).
RECHECK_TOLERANCE_MODES = ('MASK_EDGE_BAND_AND_SPECKLE',)
RECHECK_EDGE_BAND_PX = 7
RECHECK_COHERENT_PIXELS = 30


def recheck_tolerance_settings(value):
    """Validated ``continuous_job.batch.recheck_tolerance`` -> {mode, target_edge_band_px, coherent_pixels, basis} or None."""
    if value is None:
        return None
    message = ('CONTINUOUS_BATCH_RECHECK_TOLERANCE_INVALID: {mode: MASK_EDGE_BAND_AND_SPECKLE, target_edge_band_px 0-20, '
               'coherent_pixels 9-200, basis}')
    if not isinstance(value, dict) or value.get('mode') not in RECHECK_TOLERANCE_MODES or set(value) - {
            'mode', 'target_edge_band_px', 'coherent_pixels', 'basis'}:
        raise ValueError(message)
    band = value.get('target_edge_band_px', RECHECK_EDGE_BAND_PX)
    pixels = value.get('coherent_pixels', RECHECK_COHERENT_PIXELS)
    if (type(band) is not int or not 0 <= band <= 20 or type(pixels) is not int or not COHERENT_PIXELS <= pixels <= 200
            or not str(value.get('basis', '')).strip()):
        raise ValueError(message)
    return dict(mode=value['mode'], target_edge_band_px=band, coherent_pixels=pixels, basis=str(value['basis']))


def mask_without_edge_band(mask, band_px):
    """``mask`` without the pixels within ``band_px`` of its border (0 = unchanged)."""
    mask = np.asarray(mask, bool)
    if band_px <= 0 or not mask.any():
        return mask
    import cv2
    kernel = np.ones((2 * band_px + 1, 2 * band_px + 1), np.uint8)
    return cv2.erode(mask.astype(np.uint8), kernel, borderValue=0).astype(bool)


def backproject(frame, T_world_camera, mask=None):
    """(points_world (N,3), pixel rows (N,), cols (N,)) of the valid depth pixels."""
    d = np.asarray(frame.depth); valid = d > 0
    if mask is not None:
        valid &= mask
    v, u = np.nonzero(valid)
    z = d[v, u].astype(float) * frame.depth_scale_m
    i = frame.intrinsics
    x = (u - i['ppx']) / i['fx'] * z; y = (v - i['ppy']) / i['fy'] * z
    T = np.asarray(T_world_camera, float)
    pts = (T[:3, :3] @ np.vstack([x, y, z])).T + T[:3, 3]
    return pts, v, u


def project(points, T_world_camera, intrinsics, shape):
    """(u, v, z, inside) of world points in a camera."""
    T = np.linalg.inv(np.asarray(T_world_camera, float))
    P = (T[:3, :3] @ np.asarray(points, float).T).T + T[:3, 3]
    z = P[:, 2]; front = z > 1e-3
    u = np.where(front, intrinsics['fx'] * P[:, 0] / np.where(front, z, 1) + intrinsics['ppx'], -1.)
    v = np.where(front, intrinsics['fy'] * P[:, 1] / np.where(front, z, 1) + intrinsics['ppy'], -1.)
    ui, vi = np.round(u).astype(int), np.round(v).astype(int)
    inside = front & (ui >= 0) & (ui < shape[1]) & (vi >= 0) & (vi < shape[0])
    return ui, vi, z, inside


def reproject_frame(head, T_head, T_current, extra=None):
    """The batch-head depth/rgb (and optional same-size masks) as seen from the current camera pose (z-buffer)."""
    f = head.frame; shape = f.depth.shape
    pts, v, u = backproject(f, T_head)
    ui, vi, z, inside = project(pts, T_current, f.intrinsics, shape)
    order = np.argsort(-z[inside])                       # far first, near overwrites
    ui, vi, z, src_v, src_u = ui[inside][order], vi[inside][order], z[inside][order], v[inside][order], u[inside][order]
    depth = np.zeros(shape, f.depth.dtype); rgb = np.zeros_like(f.rgb)
    depth[vi, ui] = np.round(z / f.depth_scale_m).astype(f.depth.dtype); rgb[vi, ui] = f.rgb[src_v, src_u]
    masks = []
    for m in extra or ():
        out = np.zeros(shape, bool); out[vi, ui] = np.asarray(m)[src_v, src_u]; masks.append(out)
    return depth, rgb, masks


def swept_voxels(states, solids_at, attachment=None, payload_size=None, loaded_from=None, tcp_at=None, inflate_m=.005, voxel_m=SWEEP_VOXEL_M):
    """Conservative voxel set of the robot/tool (and carried carton) AABBs over ``states``, inflated.

    ``solids_at(q)`` -> list of dicts with world ``lower``/``upper`` (RobotSelfFilter.world_solids).
    From state index ``loaded_from`` on, the carried carton (``tcp_at(q) @ attachment``, ``payload_size``) joins.
    Returns (origin, voxel_m, occupied bool grid).
    """
    boxes = []
    for k, q in enumerate(states):
        for s in solids_at(q):
            boxes.append((np.asarray(s['lower'], float), np.asarray(s['upper'], float)))
        if attachment is not None and loaded_from is not None and k >= loaded_from:
            T = np.asarray(tcp_at(q), float) @ np.asarray(attachment, float)
            h = abs(T[:3, :3]) @ (np.asarray(payload_size, float) / 2)
            boxes.append((T[:3, 3] - h, T[:3, 3] + h))
    lo = np.min([b[0] for b in boxes], axis=0) - inflate_m - voxel_m
    hi = np.max([b[1] for b in boxes], axis=0) + inflate_m + voxel_m
    n = np.ceil((hi - lo) / voxel_m).astype(int) + 1
    grid = np.zeros(n, bool)
    for a, b in boxes:
        i0 = np.floor((a - inflate_m - lo) / voxel_m).astype(int); i1 = np.ceil((b + inflate_m - lo) / voxel_m).astype(int) + 1
        grid[i0[0]:i1[0], i0[1]:i1[1], i0[2]:i1[2]] = True
    return lo, voxel_m, grid


def plan_sweep(plan, self_filter, model, stride=40):
    """The swept voxels of ``plan`` up to its release (the robot/tool at about ``stride``
    states per segment plus each segment's end, the carried carton from the first loaded
    segment on), as the job's recheck uses them."""
    from . import cycle_structure as cs
    stages = [s['stage'] for s in plan['segments']]
    policy = cs.from_plan(plan.get('cycle_structure'))
    release = cs.release_index(stages) if policy is not None else len(stages) - 1
    states, loaded_from = [], None
    for s in plan['segments'][:release + 1]:
        pts = [p['q'] for p in s['package']['prepared']['points']]
        step = max(1, len(pts) // stride)
        if s['stage'] in ('detach', 'detach_transfer') and loaded_from is None:
            loaded_from = len(states)
        states += pts[::step] + [pts[-1]]
    attachment = ((plan.get('binding') or {}).get('physical_cycle') or {}).get('attachment')
    return swept_voxels(states, self_filter.world_solids, attachment=attachment, payload_size=plan['target']['size_m'],
                        loaded_from=loaded_from, tcp_at=lambda q: model.world_from_base @ model.frames(q)['link_6'])


def in_voxels(points, origin, voxel_m, grid):
    idx = np.floor((np.asarray(points, float) - origin) / voxel_m).astype(int)
    ok = np.all((idx >= 0) & (idx < np.asarray(grid.shape)), axis=1)
    out = np.zeros(len(points), bool)
    out[ok] = grid[idx[ok, 0], idx[ok, 1], idx[ok, 2]]
    return out


def inside_objects(points, objects):
    """Points inside any OBB (pose/size) or convex mesh object (exact; never an enlarged proxy)."""
    pts = np.asarray(points, float); hit = np.zeros(len(pts), bool)
    for o in objects:
        if 'convex_mesh' in o:
            from scipy.spatial import ConvexHull
            T = np.asarray(o.get('pose', np.eye(4).tolist()), float)
            verts = (T[:3, :3] @ np.asarray(o['convex_mesh']['vertices'], float).T).T + T[:3, 3]
            eq = ConvexHull(verts).equations
            hit |= np.all(pts @ eq[:, :3].T + eq[:, 3] <= 1e-9, axis=1)
        elif 'size' in o and 'pose' in o:
            T = np.asarray(o['pose'], float); h = np.asarray(o['size'], float) / 2
            local = (pts - T[:3, 3]) @ T[:3, :3]
            hit |= np.all(np.abs(local) <= h, axis=1)
    return hit


def coherent(mask):
    import cv2
    if not mask.any():
        return 0
    _, _, stats, _ = cv2.connectedComponentsWithStats(mask.astype('uint8'), connectivity=8)
    return int(stats[1:, cv2.CC_STAT_AREA].max()) if len(stats) > 1 else 0


def taken_volumes(removed, shrink_m=TAKEN_INNER_SHRINK_M):
    """[(pose, size)] of the taken cartons' nominal measured boxes shrunk by ``shrink_m`` on every face
    (an axis that becomes <= 0 leaves no volume). A box without a measured box falls back to its envelope,
    shrunk the same way (recorded by the caller)."""
    out = []
    for b in removed:
        nominal = b.get('measured_box') if isinstance(b.get('measured_box'), dict) else None
        source = nominal if nominal is not None and 'pose' in nominal and 'size_m' in nominal else b
        size = np.asarray(source['size_m'], float) - 2 * shrink_m
        if np.all(size > 0):
            out.append(dict(pose=source['pose'], size=size.tolist(), id=b.get('id'),
                            source='MEASURED_BOX' if source is nominal else 'ENVELOPE_NO_MEASURED_BOX'))
    return out


def taken_points(points, removed, remaining, rule=TAKEN_RULE):
    """Points of ``points`` counted as inside the taken space (see TAKEN_RULE)."""
    if rule == TAKEN_RULE_LEGACY:
        return inside_objects(points, [dict(pose=b['pose'], size=b['size_m']) for b in removed])
    if rule != TAKEN_RULE:
        raise ValueError('BATCH_TAKEN_RULE_UNKNOWN:' + str(rule))
    inside = inside_objects(points, taken_volumes(removed))
    if inside.any() and remaining:
        idx = np.flatnonzero(inside)
        inside[idx[inside_objects(np.asarray(points, float)[idx], [dict(pose=b['pose'], size=b['size_m']) for b in remaining])]] = False
    return inside


def free_space_check(head, current, T_head, T_current, sweep, predicted_world, removed, self_filter=None, q_current=None,
                     remaining=(), taken_rule=TAKEN_RULE, coherent_pixels=COHERENT_PIXELS):
    """6d item 4: no new depth point inside the planned sweep where the predicted scene had free space.

    A current point inside the sweep voxels (and not the robot itself at q_current) is NEW when it lies
    inside the taken space (round 2, D6: a taken carton's nominal measured box shrunk 10 mm, outside every
    remaining carton's envelope ``remaining``), or - outside every predicted obstacle - lies more than 4 mm
    in front of the surface the batch-head frame saw along the same ray (space seen free there). Points
    behind/at that surface or without a head return were unknown in the head frame and are not counted.
    Coherent new regions (>= 9 connected pixels) fail.
    """
    f = current.frame
    pts, v, u = backproject(f, T_current)
    origin, voxel_m, grid = sweep
    cand = in_voxels(pts, origin, voxel_m, grid)
    if self_filter is not None and q_current is not None and cand.any():
        own = self_filter.contains(pts[cand], q_current)
        idx = np.flatnonzero(cand); cand[idx[own]] = False
    new = np.zeros(f.depth.shape, bool)
    parts = dict(taken=np.zeros(f.depth.shape, bool), seen_free=np.zeros(f.depth.shape, bool))
    if cand.any():
        p = pts[cand]; pv, pu = v[cand], u[cand]
        taken = taken_points(p, removed, list(remaining), taken_rule)
        explained = inside_objects(p, predicted_world)
        hu, hv, hz, hin = project(p, T_head, head.frame.intrinsics, head.frame.depth.shape)
        hd = np.zeros(len(p))
        hd[hin] = head.frame.depth[hv[hin], hu[hin]].astype(float) * head.frame.depth_scale_m
        seen_free = hin & (hd > 0) & (hz < hd - NEW_POINT_DEPTH_M)
        flag = taken | (~explained & seen_free)
        new[pv[flag], pu[flag]] = True
        parts['taken'][pv[taken], pu[taken]] = True
        free = ~explained & seen_free; parts['seen_free'][pv[free], pu[free]] = True
    largest = coherent(new)
    return dict(status='FAIL' if largest >= coherent_pixels else 'PASS', sweep_points=int(cand.sum()), new_pixels=int(new.sum()),
                largest_new_region_px=largest, rule=f'NEW_DEPTH_IN_SWEEP_WHERE_PREDICTED_FREE_COHERENT_GE_{int(coherent_pixels)}_PX',
                taken_space_pixels=int(parts['taken'].sum()), taken_space_largest_px=coherent(parts['taken']),
                seen_free_pixels=int(parts['seen_free'].sum()), seen_free_largest_px=coherent(parts['seen_free']),
                taken_rule=taken_rule, taken_volumes=[dict(id=v['id'], source=v['source']) for v in taken_volumes(removed)]
                if taken_rule == TAKEN_RULE else None), new


# 6d item 7 "taken_gone" (user decision 2026-12-07: "第 1 箱没真被拿走，第 2 箱照样执行" must not happen).
# The release pressure gate cannot prove a carton left (12-01 bf0ab8b6: -80 kPa held, the carton was pushed
# about 2 mm and never lifted), and free_space_check counts a point as new only inside the taken box shrunk
# 10 mm or more than 4 mm in front of the head surface, so an unmoved or pushed-back carton passes it.
# This item looks at each taken carton's own pixels: where the batch-head frame saw its face, the recheck
# frame must no longer return depth at (or near) that face.
TAKEN_PRESENCE_MODES = ('REQUIRE_GONE', 'OFF')
TAKEN_PRESENCE_BASIS = ('User decision 2026-12-07 "第 1 箱没真被拿走，第 2 箱照样执行" (implement the check): the '
                        'release pressure gate does not prove the carton left (12-01 bf0ab8b6) and the free-space '
                        'item does not see an unmoved or pushed-back carton')
TAKEN_GONE_BEHIND_M = .030      # implementer's value: a return within 30 mm behind the head face is the face itself
TAKEN_GONE_MAX_PRESENT = .20    # implementer's value: more than 20 % of the checked pixels still showing it -> FAIL
TAKEN_GONE_ERODE_PX = 3         # implementer's value: mask edges (segmentation / mixed depth) are not judged
TAKEN_GONE_MIN_PIXELS = 50      # implementer's value: fewer checked pixels -> the carton cannot be verified -> FAIL
TAKEN_GONE_RULE = ('EACH_TAKEN_MASK_ERODED_3PX: FAIL if > 20 % of its pixels with head depth still return depth less '
                   'than 30 mm behind the head face (robot pixels at q_current excluded), or < 50 pixels can be checked')


def taken_gone(ref_depth_m, current, T_current, masks, ids, self_filter=None, q_current=None):
    """6d item 7: every taken carton's face is gone from the recheck frame.

    ``ref_depth_m`` is the batch-head depth in metres on the current pixel grid (the head itself when
    the view is the same, else reprojected), ``masks`` the taken cartons' head masks on that grid (an
    all-False mask = no mask), ``ids`` their ids. A checked pixel is a pixel of the mask eroded by
    TAKEN_GONE_ERODE_PX where the head saw depth and the current return is not the robot itself; it
    still shows the carton when the current frame returns depth less than TAKEN_GONE_BEHIND_M behind
    (or anywhere in front of) the head face. No return counts as not showing it (recorded).
    Returns (item, still_present_mask).
    """
    import cv2
    f = current.frame
    cur = np.asarray(f.depth).astype(float) * f.depth_scale_m
    ref = np.asarray(ref_depth_m, float)
    kernel = np.ones((2 * TAKEN_GONE_ERODE_PX + 1,) * 2, 'uint8')
    robot = np.zeros(cur.shape, bool)
    union = np.zeros(cur.shape, bool)
    for m in masks:
        union |= np.asarray(m, bool)
    if self_filter is not None and q_current is not None and union.any():
        pts, v, u = backproject(f, T_current, union)
        if len(pts):
            own = np.asarray(self_filter.contains(pts, q_current), bool)
            robot[v[own], u[own]] = True
    still_all = np.zeros(cur.shape, bool)
    cartons = []
    for ident, m in zip(ids, masks):
        m = np.asarray(m, bool)
        eroded = cv2.erode(m.astype('uint8'), kernel) > 0 if m.any() else m
        base = eroded & (ref > 0) & ~robot
        n = int(base.sum())
        returned = base & (cur > 0)
        still = returned & (cur - ref < TAKEN_GONE_BEHIND_M)
        row = dict(id=ident, mask_pixels=int(m.sum()), checked_pixels=n, robot_pixels=int((eroded & robot).sum()),
                   still_pixels=int(still.sum()), no_return_pixels=int((base & (cur == 0)).sum()),
                   still_fraction=float(still.sum() / n) if n else None)
        if n < TAKEN_GONE_MIN_PIXELS:
            row.update(status='FAIL', reason='TAKEN_CARTON_UNVERIFIABLE')
        elif row['still_fraction'] > TAKEN_GONE_MAX_PRESENT:
            row.update(status='FAIL', reason='TAKEN_CARTON_STILL_PRESENT')
            still_all |= still
        else:
            row.update(status='PASS')
        cartons.append(row)
    failed = [r for r in cartons if r['status'] != 'PASS']
    item = dict(status='FAIL' if failed or not cartons else 'PASS', rule=TAKEN_GONE_RULE, cartons=cartons,
                still_present=[r['id'] for r in failed if r['reason'] == 'TAKEN_CARTON_STILL_PRESENT'],
                unverifiable=[r['id'] for r in failed if r['reason'] == 'TAKEN_CARTON_UNVERIFIABLE'])
    if not cartons:
        item['reason'] = 'NO_TAKEN_CARTON_MASK'
    return item, still_all


def recheck(head, current, *, T_head, T_current, cycle_ok, mask_next, taken_masks, sweep, predicted_world, removed,
            q_plan_start, q_current, start_tolerance_rad, start_hard_cap_rad, self_filter=None, remaining=(),
            taken_ids=None, taken_presence=None, tolerance=None):
    """6d: every item; PASS only when all pass. Returns (record, images) - images saved by the caller on failure.

    ``taken_presence='REQUIRE_GONE'`` adds item 7 ``taken_gone`` (see taken_gone) over ``taken_masks``
    with ``taken_ids`` (same order); None / 'OFF' leaves it out (the pure helper's callers before 12-07).
    ``tolerance`` (recheck_tolerance_settings, user question 2026-12-11) leaves a border band out of
    target_unchanged and raises the free-space region size; None = unchanged.
    """
    import time
    from .perception import target_unchanged
    started = time.monotonic(); items = {}; images = {}
    items['cycle'] = dict(status='PASS' if cycle_ok['ok'] else 'FAIL', **{k: v for k, v in cycle_ok.items() if k != 'ok'})
    j1 = abs(float(np.asarray(current.q_start)[0] - np.asarray(head.q_start)[0]))
    same_view = j1 <= SAME_VIEW_J1_RAD
    items['camera_pose'] = dict(status='PASS', j1_difference_deg=float(np.rad2deg(j1)),
                                comparison='PIXEL_BY_PIXEL' if same_view else 'HEAD_DEPTH_REPROJECTED_TO_CURRENT_CAMERA')
    if same_view:
        ref = head; mask = mask_next; taken = taken_masks
    else:
        depth, rgb, masks = reproject_frame(head, T_head, T_current, [mask_next] + list(taken_masks))
        from types import SimpleNamespace
        ref = SimpleNamespace(frame=SimpleNamespace(depth=depth, rgb=rgb, depth_scale_m=head.frame.depth_scale_m))
        mask, taken = masks[0], masks[1:]
    band = 0 if tolerance is None else int(tolerance['target_edge_band_px'])
    judged = mask_without_edge_band(mask, band)
    extra = {} if tolerance is None else dict(edge_band_px=band, judged_pixels=int(judged.sum()), mask_pixels=int(np.asarray(mask).sum()),
                                              tolerance=tolerance['mode'])
    try:
        target_unchanged(ref, current, judged)
        items['target_unchanged'] = dict(status='PASS', rule='perception.target_unchanged (4 mm / 5 %, colour, coverage 95 %)', **extra)
    except ValueError as e:
        items['target_unchanged'] = dict(status='FAIL', reason=str(e), **extra)
        images['target_mask'] = judged
    fs, new = free_space_check(head, current, T_head, T_current, sweep, predicted_world, removed, self_filter, q_current,
                               remaining=remaining, **({} if tolerance is None else
                                                       dict(coherent_pixels=int(tolerance['coherent_pixels']))))
    items['free_space'] = fs
    if fs['status'] == 'FAIL':
        images['new_points'] = new
    # 5: depth coverage over the checked region (target mask and the sweep's image), taken cartons' pixels excluded.
    a, b = ref.frame.depth, current.frame.depth
    region = mask.copy()
    pts, v, u = backproject(current.frame, T_current)
    swept = in_voxels(pts, *sweep)
    region[v[swept], u[swept]] = True
    for t in taken:
        region &= ~t
    lost = region & (a > 0) & (b == 0)
    base = int((region & (a > 0)).sum())
    fraction = float(lost.sum() / max(1, base))
    items['depth_coverage'] = dict(status='FAIL' if fraction > .01 else 'PASS', lost_fraction=fraction, region_pixels=base,
                                   rule='unchanged(): lost depth <= 1 % of the region')
    if fraction > .01:
        images['coverage_lost'] = lost
    if taken_presence not in (None,) + TAKEN_PRESENCE_MODES:
        raise ValueError('BATCH_TAKEN_PRESENCE_UNKNOWN:' + str(taken_presence))
    if taken_presence == 'REQUIRE_GONE':
        ids = list(taken_ids) if taken_ids is not None else [str(i) for i in range(len(taken_masks))]
        if len(ids) != len(taken):
            raise ValueError('BATCH_TAKEN_IDS_MASKS_MISMATCH')
        gone, still = taken_gone(np.asarray(a, float) * ref.frame.depth_scale_m, current, T_current, taken, ids,
                                 self_filter, q_current)
        items['taken_gone'] = gone
        if gone['status'] == 'FAIL' and still.any():
            images['taken_still_present'] = still
    offset = float(np.max(np.abs(np.asarray(q_current, float) - np.asarray(q_plan_start, float))))
    if offset <= start_tolerance_rad:
        items['start'] = dict(status='PASS', offset_deg=float(np.rad2deg(offset)), action='NONE')
    elif offset <= start_hard_cap_rad:
        items['start'] = dict(status='PASS', offset_deg=float(np.rad2deg(offset)), action='REPLAN_FROM_ACTUAL_JOINTS')
    else:
        items['start'] = dict(status='FAIL', offset_deg=float(np.rad2deg(offset)), action='HARD_CAP_EXCEEDED')
    ok = all(x['status'] == 'PASS' for x in items.values())
    return dict(result='PASS' if ok else 'FAIL', items=items, failed=[k for k, x in items.items() if x['status'] != 'PASS'],
                elapsed_s=time.monotonic() - started, head_observation_id=head.frame.observation_id,
                current_observation_id=current.frame.observation_id), images
