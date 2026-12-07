"""Dual-camera vision: per-camera detection, segmentation and carton recovery, fused only
where the two fields of view overlap (dual Gemini 335L, vision part of step 2).

User decisions: 2026-12-06 "箱子单相机测，只在两个相机视场重叠处做融合（目标和障碍都要融合）";
2026-12-07 "把现有的工程，改一个接入两台奥比相机的版本，先只改视觉部分（检测、分割和箱体恢复）"
and, for a carton measured by both cameras, "择优一台，另一台核对".

``cameras.perception: PER_CAMERA_OVERLAP_FUSION`` (explicit; PRIMARY_ONLY and the single
D435i are unchanged):

- every camera's frame of the frozen stationary window is detected and segmented by the same
  model, one after the other, and its cartons are recovered by the unchanged recover_boxes from
  that camera's own frame, intrinsics and T_world_camera: each carton is measured by one camera;
- the same carton recovered by two cameras (each measured-box centre inside the other camera's
  envelope, grown by CROSS_CAMERA_TOLERANCE_M): the camera with fewer missing edges (then the
  larger measured box, then the configured camera order) gives the whole box; the other camera
  checks it - every corner of its measured box must lie inside the chosen envelope grown by the
  tolerance - else both boxes are kept only as rejected detections
  CROSS_CAMERA_MEASUREMENT_CONFLICT (obstacles, never a target);
- a detection rejected by one camera whose observed face centre lies inside a carton the other
  camera recovered is that carton (MEASURED_BY_OTHER_CAMERA): recorded, not kept as an
  unresolved carton;
- detections rejected by every camera are all kept (each camera's obstacle evidence);
- a carton seen by one camera only is that camera's result unchanged.

Pairing can only happen for a carton both cameras see, so the fusion stays inside the overlap.
The collision scene is not fused yet: in this mode the observation ends at PHASE and planning
refuses (no motion with the rig before the scene and the collision model contain both cameras).
"""
import numpy as np
from .. import timing
from ..coordinates import rigid
from .geometry import corners, transform
from .perception import recover_boxes, reconstruct, secondary_record_name

MODE = 'PER_CAMERA_OVERLAP_FUSION'
PHASE = 'VISION_READY_SCENE_PENDING'
MISSING_METHODS = ('MISSING_BOUNDARY_MAXIMUM_EXTENT', 'MISSING_BOUNDARY_DEFAULT_SIZE')
# Two separately calibrated link_1 extrinsics (TCP calibration residuals of a few mm each)
# plus the 3 mm depth-noise allowance; implementer's value pending the field check.
CROSS_CAMERA_TOLERANCE_M = .015
TOLERANCE_BASIS = 'IMPLEMENTER_VALUE_PENDING_FIELD_CHECK_TWO_CAMERA_EXTRINSICS_PLUS_DEPTH_NOISE'
PAIR_RULE = 'EACH_MEASURED_BOX_CENTRE_INSIDE_THE_OTHER_CAMERA_ENVELOPE_PLUS_TOLERANCE'
CHOICE_RULE = 'FEWER_MISSING_EDGES_THEN_LARGER_MEASURED_BOX_THEN_CAMERA_ORDER'
CHECK_RULE = 'EVERY_CORNER_OF_THE_OTHER_CAMERA_MEASURED_BOX_INSIDE_THE_CHOSEN_ENVELOPE_PLUS_TOLERANCE'
SUPERSEDE_RULE = 'REJECTED_OBSERVED_FACE_CENTRE_INSIDE_A_CARTON_THE_OTHER_CAMERA_RECOVERED_PLUS_TOLERANCE'
USER_DECISIONS = ('2026-12-06 箱子单相机测，只在两个相机视场重叠处做融合（目标和障碍都要融合）',
                  '2026-12-07 先只改视觉部分（检测、分割和箱体恢复）',
                  '2026-12-07 重叠处同一箱子：择优一台，另一台核对')


def missing_edges(box):
    """Edges of a recovered box without boundary evidence (missing-boundary rules)."""
    u = box.get('uncertainty') or {}
    return sum(1 for i in u.get('intervals', ()) if i.get('method') in MISSING_METHODS)


def measured(box):
    return box.get('measured_box') or box


def centre(box):
    return rigid(box['pose'])[:3, 3]


def excess(box, points, tolerance=0.):
    """Largest distance (m) by which a point lies outside the box (pose, size_m) grown by
    ``tolerance``; <= 0 when every point is inside."""
    local = transform(np.linalg.inv(rigid(box['pose'])), np.atleast_2d(np.asarray(points, float)))
    return float(np.max(np.abs(local) - (np.asarray(box['size_m'], float) / 2 + tolerance)))


def same_carton(a, b, tolerance=CROSS_CAMERA_TOLERANCE_M):
    return excess(b, centre(measured(a)), tolerance) <= 0 and excess(a, centre(measured(b)), tolerance) <= 0


def measured_volume(box):
    return float(np.prod(np.asarray(measured(box)['size_m'], float)))


def _summary(box):
    m = measured(box)
    return dict(camera_id=box['camera_id'], box_id=box['id'], detection_index=box['detection_index'],
                missing_edges=missing_edges(box), measured_volume_m3=measured_volume(box),
                envelope=dict(pose=box['pose'], size_m=box['size_m']),
                measured_box=dict(pose=m['pose'], size_m=m['size_m']))


def fuse(per_camera, order, tolerance=CROSS_CAMERA_TOLERANCE_M):
    """Fuse each camera's (boxes, rejected) of one stationary window.

    ``per_camera``: {camera_id: (boxes, rejected)} as returned by recover_boxes for that camera's
    frame; ``order``: camera ids, primary first. Returns (boxes, rejected, record); boxes and
    rejected items carry ``camera_id`` and keep their own camera's ``detection_index`` and id.
    The inputs are not modified."""
    order = list(order)
    if sorted(order) != sorted(per_camera):
        raise ValueError('CAMERA_FUSION_CAMERAS_DIFFER')
    boxes = {cid: [dict(b, camera_id=cid) for b in per_camera[cid][0]] for cid in order}
    rejected = {cid: [dict(r, camera_id=cid) for r in per_camera[cid][1]] for cid in order}
    rank = lambda b: (missing_edges(b), -measured_volume(b), order.index(b['camera_id']))
    candidates = []
    for k, first in enumerate(order):
        for second in order[k + 1:]:
            for a in boxes[first]:
                for b in boxes[second]:
                    if same_carton(a, b, tolerance):
                        distance = float(np.linalg.norm(centre(measured(a)) - centre(measured(b))))
                        candidates.append((distance, k, a['detection_index'], order.index(second), b['detection_index'], a, b))
    candidates.sort(key=lambda c: c[:5])
    used, dropped, conflicts, pairs = set(), set(), [], []
    for distance, _, _, _, _, a, b in candidates:
        if a['id'] in used or b['id'] in used:
            continue
        used |= {a['id'], b['id']}
        chosen, other = (a, b) if rank(a) <= rank(b) else (b, a)
        outside = excess(chosen, corners(measured(other)['pose'], measured(other)['size_m']))
        status = 'PASS' if outside <= tolerance else 'CONFLICT'
        pair = dict(status=status, chosen=_summary(chosen), other=_summary(other), centre_distance_m=distance,
                    other_measured_corner_outside_chosen_envelope_m=max(outside, 0.), tolerance_m=tolerance,
                    pair_rule=PAIR_RULE, choice_rule=CHOICE_RULE, check_rule=CHECK_RULE)
        pairs.append(pair)
        if status == 'PASS':
            chosen['cross_camera'] = dict(status='PASS', other_camera_id=other['camera_id'], other_box_id=other['id'],
                other_detection_index=other['detection_index'], other_missing_edges=missing_edges(other),
                centre_distance_m=distance, other_measured_corner_outside_chosen_envelope_m=max(outside, 0.),
                tolerance_m=tolerance, tolerance_basis=TOLERANCE_BASIS, choice_rule=CHOICE_RULE, check_rule=CHECK_RULE)
            dropped.add(other['id'])
        else:
            dropped |= {a['id'], b['id']}
            for own, theirs in ((a, b), (b, a)):
                conflicts.append(dict(detection_index=own['detection_index'], camera_id=own['camera_id'],
                    reason='CROSS_CAMERA_MEASUREMENT_CONFLICT',
                    evidence=dict(own_box=own, other_camera_id=theirs['camera_id'], other_box_id=theirs['id'],
                        chosen_camera_id=chosen['camera_id'], other_measured_corner_outside_chosen_envelope_m=outside,
                        tolerance_m=tolerance, tolerance_basis=TOLERANCE_BASIS, check_rule=CHECK_RULE,
                        obstacle_kept=True, target=False)))
    fused = [b for cid in order for b in boxes[cid] if b['id'] not in dropped]
    kept, superseded = [], []
    for cid in order:
        for item in rejected[cid]:
            face = ((item.get('evidence') or {}).get('observed_face') or {}).get('center_m')
            hosts = [] if face is None else [b for b in fused if b['camera_id'] != cid and excess(b, face, tolerance) <= 0]
            if not hosts:
                kept.append(item)
                continue
            host = min(hosts, key=lambda b: (float(np.linalg.norm(centre(b) - np.asarray(face, float))), order.index(b['camera_id']), b['detection_index']))
            superseded.append(dict(camera_id=cid, detection_index=item['detection_index'], reason=item.get('reason'),
                measured_by=dict(camera_id=host['camera_id'], box_id=host['id'], detection_index=host['detection_index']),
                observed_face_center_m=face, status='MEASURED_BY_OTHER_CAMERA', rule=SUPERSEDE_RULE, tolerance_m=tolerance))
    key = lambda x: (order.index(x['camera_id']), x['detection_index'])
    fused.sort(key=key)
    out_rejected = sorted(kept + conflicts, key=key)
    record = dict(mode=MODE, cameras=order, user_decisions=list(USER_DECISIONS), tolerance_m=tolerance,
                  tolerance_basis=TOLERANCE_BASIS, pairs=pairs, superseded=superseded,
                  per_camera={cid: dict(boxes=[b['id'] for b in boxes[cid]],
                                        rejected=[dict(detection_index=r['detection_index'], reason=r.get('reason')) for r in rejected[cid]])
                              for cid in order},
                  fused=dict(boxes=[dict(camera_id=b['camera_id'], box_id=b['id'], detection_index=b['detection_index']) for b in fused],
                             rejected=[dict(camera_id=r['camera_id'], detection_index=r['detection_index'], reason=r.get('reason')) for r in out_rejected]),
                  scene='NOT_FUSED_YET_PLANNING_REFUSED')
    return fused, out_rejected, record


def views(observation, primary_id):
    """[(camera_id, frame, T_world_camera)] of one stationary window, primary first."""
    return [(primary_id, observation.frame, observation.world_camera)] + [
        (v.camera_id, v.frame, v.world_camera) for v in getattr(observation, 'secondary', ())]


def recover_all(observation, results, primary_id, geometry=None, workspace_bounds_m=None, pool=None, options=None):
    """{camera_id: (boxes, rejected)}: the unchanged single-camera recovery of every camera's own
    frame with its own same-frame segmentation (``results``: {camera_id: DetectionResult})."""
    out = {}
    for cid, frame, world_camera in views(observation, primary_id):
        result = results.get(cid)
        if result is None:
            raise ValueError('SAME_FRAME_REAL_SEGMENTATION_REQUIRED:' + cid)
        with timing.span('observe.reconstruct.camera', camera_id=cid):
            if cid == primary_id:
                out[cid] = reconstruct(observation, result, geometry, workspace_bounds_m, pool=pool, options=options)
            else:
                from ..contracts import Source
                if (result.source != Source.LIVE or result.observation_id != frame.observation_id
                        or len(result.masks) != len(result.detections)):
                    raise ValueError('SAME_FRAME_REAL_SEGMENTATION_REQUIRED:' + cid)
                out[cid] = recover_boxes(frame, world_camera, result.detections, result.masks, geometry,
                                         workspace_bounds_m, pool=pool, options=options)
    return out


def write_inference_records(record, record_npz, observation, results, primary_id):
    """Each further camera's detections and masks next to the primary's detections.json and
    segmentation.npz (those two keep their exact single-camera content)."""
    for cid, frame, _ in views(observation, primary_id)[1:]:
        result = results[cid]
        record(secondary_record_name('detections', cid) + '.json',
               dict(observation_id=frame.observation_id, camera_id=cid, detections=result.detections,
                    provenance=getattr(result, 'provenance', 'EXISTING_DETECTOR_OUTPUT')))
        record_npz(secondary_record_name('segmentation', cid) + '.npz',
                   {f'mask_{i}': m for i, m in enumerate(result.masks)})


def summary(record, labels=None):
    """One operator line per camera and the overlap result (Chinese UI text)."""
    labels = labels or {}
    name = lambda cid: labels.get(cid, cid)
    per = record['per_camera']
    parts = [f"{name(cid)}测出 {len(per[cid]['boxes'])} 箱、未恢复 {len(per[cid]['rejected'])} 个" for cid in record['cameras']]
    passed = sum(p['status'] == 'PASS' for p in record['pairs'])
    conflict = len(record['pairs']) - passed
    text = '；'.join(parts) + f"。重叠处同一箱 {len(record['pairs'])} 对（核对通过 {passed}，冲突 {conflict}）"
    if record['superseded']:
        text += f"，另一台已测出而本台未恢复 {len(record['superseded'])} 个"
    fused = record['fused']
    return text + f"。融合后 {len(fused['boxes'])} 箱、未恢复 {len(fused['rejected'])} 个。"
