"""One segmentation mask covering two stacked cartons is cut at their horizontal seam (user decision 2026-12-17).

Field job 6c9672cc (tree 20261217-cc22e66, frame d409d628, fourth layer): the middle carton's mask ran from its top face
down over the front of the carton below it (their fronts coplanar, the image bottom cutting the lower one). The front
plane of that mask was 0.291 m high - no carton is that high - and the recovery refused it
(MASK_MIXED_NEIGHBOR_OR_NONCUBOID -> HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD); being the layer's middle carton it
stopped the batch, and the job ended. The two cartons beside it had their lower neighbours as separate detections.

User decision 2026-12-17 "方案 1：按接缝切开", on the proposal "同一个箱子的正面，如果比最高的箱型还高，而且中间有一条横向接缝
（颜色和深度都能看出来），就从接缝处切开，上半是本箱，下半当作下一层的箱子": ``geometry.stacked_mask_split {mode:
SPLIT_AT_HORIZONTAL_SEAM_WHEN_FRONT_TALLER_THAN_A_CARTON, basis}`` (absent = unchanged), applied to the segmentation
result before the box recovery. For each mask: its front plane - the mask's returns within FRONT_BAND_M of a plane
fitted (x = a y + b z + c, base frame) to the returns nearest the robot (within FRONT_SEED_M of the 90th percentile of
x) - is measured; only a front whose normal is within FRONT_NORMAL_MAX_DEG of base X (a face toward the robot; the stack's
side faces and people are left alone, 2026-12-17 scan of 77 saved frames) is considered; when that front is higher (1st-99th percentile of z) than max_carton_extent_m + HEIGHT_TOLERANCE_M,
the seam is looked for along the height: the mean vertical RGB gradient of the front's returns in SEAM_BIN_M bins, from
SEAM_FROM_TOP_M (0.10 m) below the front top to SEAM_FROM_BOTTOM_M above its bottom; the strongest bin must be at least
SEAM_PEAK_RATIO times the median bin of the whole front. The cut is the image line fitted through, per image column,
the first front row below the seam height; mask pixels on or below it are the lower carton, appended as a new
detection (same label and score, ``stacked_mask_split`` part LOWER); the original detection keeps its index with the
upper part (part UPPER). Nothing is cut when either part is smaller than MIN_PART_PIXELS, the upper front would still be
too high, or no seam passes. The detector's output is recorded unchanged in each item (``stacked_mask_split``). The
geometry rules after it are unchanged.

Option ``top_steps: SPLIT_AT_TOP_FACE_HEIGHT_STEPS`` (field jobs 9a2843e6, 9e6135f5 and cb22a3de of 2026-12-23, user "改并离线
验证"; absent = unchanged): one mask ran over the last carton of a layer and the cartons of the layer below beside it, 0.12 m
lower, was refused as a non-cuboid and ended three of four jobs. Before the seam rule, the mask's upward returns are
grouped into connected top faces; when two of them lie at least TOP_STEP_M apart in height, each height level above the
lowest keeps its own top returns and the returns below it that lie on its front or side planes (within TOP_SKIRT_M outside
its footprint, down to the largest carton height); the lowest level keeps the rest. The highest part keeps the index.

Every constant is the implementer's value (frame d409d628: front 0.291 m, seam
z -0.040 m at 4.4-5.0 x the median, upper front 0.159 m, the neighbours' bottoms at -0.031 / -0.036 m).
"""
import numpy as np

MODE = 'SPLIT_AT_HORIZONTAL_SEAM_WHEN_FRONT_TALLER_THAN_A_CARTON'
FRONT_SEED_M = .015
FRONT_BAND_M = .006
HEIGHT_TOLERANCE_M = .012
SEAM_BIN_M = .003
SEAM_FROM_TOP_M = .10   # the smallest carton edge (113 mm) less the 12 mm thickness tolerance
SEAM_FROM_BOTTOM_M = .03
SEAM_PEAK_RATIO = 3.
MIN_PART_PIXELS = 300
MIN_FRONT_PIXELS = 500
FRONT_NORMAL_MAX_DEG = 20.
TOP_STEPS = 'SPLIT_AT_TOP_FACE_HEIGHT_STEPS'
TOP_STEP_M = .05             # less than half the smallest carton edge (113 mm)
TOP_LEVEL_BAND_M = .012      # returns of one top face about its median height (tilt and depth noise)
TOP_NORMAL_MIN_Z = .9
TOP_MIN_SIDE_M = .08         # both sides of a top face: a strip leaking from a neighbour is no carton
TOP_SKIRT_M = .02


def policy(geometry):
    value = (geometry or {}).get('stacked_mask_split')
    if value is None or (isinstance(value, dict) and value.get('mode') == 'DISABLED'):
        return None
    if not isinstance(value, dict) or value.get('mode') != MODE or set(value) - {'top_steps'} != {'mode', 'basis'} or value.get('top_steps', TOP_STEPS) != TOP_STEPS or not str(value.get('basis', '')).strip():
        raise ValueError('STACKED_MASK_SPLIT_POLICY_INVALID: {mode: ' + MODE + ', basis, top_steps (optional): ' + TOP_STEPS + '}')
    extent = (geometry or {}).get('max_carton_extent_m')
    if isinstance(extent, bool) or not isinstance(extent, (int, float)) or not extent > 0:
        raise ValueError('STACKED_MASK_SPLIT_NEEDS_MAX_CARTON_EXTENT_M')
    return dict(mode=MODE, basis=str(value['basis']), max_front_height_m=float(extent) + HEIGHT_TOLERANCE_M,
                **(dict(top_steps=TOP_STEPS) if 'top_steps' in value else {}))


def _front(world, valid):
    """Rows, columns and base z of the mask's front-plane returns, or None."""
    rows, cols = np.nonzero(valid)
    w = world[valid]
    if len(w) < MIN_FRONT_PIXELS:
        return None
    x = w[:, 0]
    seed = np.abs(x - np.percentile(x, 90)) <= FRONT_SEED_M
    if seed.sum() < MIN_FRONT_PIXELS:
        return None
    A = np.c_[w[:, 1], w[:, 2], np.ones(len(w))]
    coef = np.linalg.lstsq(A[seed], x[seed], rcond=None)[0]
    on = np.abs(x - A @ coef) <= FRONT_BAND_M
    if on.sum() < MIN_FRONT_PIXELS:
        return None
    normal = np.array([1., -coef[0], -coef[1]]); normal /= np.linalg.norm(normal)
    return rows[on], cols[on], w[on, 2], float(np.degrees(np.arccos(min(1., abs(normal[0])))))


def _vertical_gradient(rgb):
    gray = np.asarray(rgb, float).mean(-1)
    g = np.zeros_like(gray)
    g[1:-1] = np.abs(gray[2:] - gray[:-2])
    return g


def find_split(mask, world, valid_points, gradient, setting):
    """(lower mask, evidence) or (None, evidence) for one mask."""
    valid = mask & valid_points
    front = _front(world, valid)
    if front is None:
        return None, dict(status='NO_FRONT_PLANE')
    rows, cols, z, tilt = front
    lo, hi = np.percentile(z, 1), np.percentile(z, 99)
    ev = dict(front_height_m=float(hi - lo), front_z_m=[float(lo), float(hi)], max_front_height_m=setting['max_front_height_m'],
              front_normal_from_base_x_deg=tilt, front_normal_max_deg=FRONT_NORMAL_MAX_DEG)
    if tilt > FRONT_NORMAL_MAX_DEG:
        return None, dict(ev, status='NOT_A_FRONT_FACING_THE_ROBOT')
    if hi - lo <= setting['max_front_height_m']:
        return None, dict(ev, status='FRONT_NOT_TALLER_THAN_A_CARTON')
    g = gradient[rows, cols]
    edges = np.arange(lo, hi + SEAM_BIN_M, SEAM_BIN_M)
    index = np.clip(np.digitize(z, edges) - 1, 0, len(edges) - 2)
    counts = np.bincount(index, minlength=len(edges) - 1)
    sums = np.bincount(index, weights=g, minlength=len(edges) - 1)
    filled = counts > 0
    means = np.where(filled, sums / np.maximum(counts, 1), np.nan)
    median = float(np.nanmedian(means))
    centres = edges[:-1] + SEAM_BIN_M / 2
    allowed = filled & (centres <= hi - SEAM_FROM_TOP_M) & (centres >= lo + SEAM_FROM_BOTTOM_M)
    if not allowed.any() or median <= 0:
        return None, dict(ev, status='NO_SEAM_RANGE')
    best = int(np.nanargmax(np.where(allowed, means, -np.inf)))
    ratio = float(means[best] / median)
    seam_z = float(edges[best])   # the bin's lower edge: the dark seam line is the upper carton's bottom
    ev.update(seam_z_m=seam_z, seam_peak_ratio=ratio, seam_peak_ratio_required=SEAM_PEAK_RATIO, upper_front_height_m=float(hi - seam_z))
    if ratio < SEAM_PEAK_RATIO:
        return None, dict(ev, status='NO_SEAM')
    if hi - seam_z > setting['max_front_height_m']:
        return None, dict(ev, status='UPPER_FRONT_STILL_TOO_HIGH')
    # Per column the first front row below the seam height; a line through them (image rows grow downwards).
    below = z < seam_z
    first = {}
    for r, c in zip(rows[below], cols[below]):
        if c not in first or r < first[c]:
            first[c] = r
    if len(first) < 5:
        return None, dict(ev, status='SEAM_LINE_TOO_SHORT')
    c = np.fromiter(first.keys(), float); r = np.fromiter(first.values(), float)
    for _ in range(2):
        a, b = np.polyfit(c, r, 1)
        keep = np.abs(r - (a * c + b)) <= max(3., 2.5 * float(np.median(np.abs(r - (a * c + b)))))
        c, r = c[keep], r[keep]
    a, b = np.polyfit(c, r, 1)
    yy, xx = np.indices(mask.shape)
    lower = mask & (yy >= a * xx + b)
    upper = mask & ~lower
    ev.update(cut_line_row_per_column=[float(a), float(b)], upper_pixels=int(upper.sum()), lower_pixels=int(lower.sum()))
    if upper.sum() < MIN_PART_PIXELS or lower.sum() < MIN_PART_PIXELS:
        return None, dict(ev, status='PART_TOO_SMALL')
    return lower, dict(ev, status='SPLIT')


def _upward(world, valid, step=3):
    """Pixels whose local surface (central differences over ``step`` pixels) faces up."""
    up = np.zeros(valid.shape, bool); k = step
    du = world[k:-k, 2*k:] - world[k:-k, :-2*k]; dv = world[2*k:, k:-k] - world[:-2*k, k:-k]
    n = np.cross(du, dv); size = np.linalg.norm(n, axis=-1)
    ok = valid[k:-k, 2*k:] & valid[k:-k, :-2*k] & valid[2*k:, k:-k] & valid[:-2*k, k:-k] & valid[k:-k, k:-k]
    with np.errstate(invalid='ignore', divide='ignore'):
        up[k:-k, k:-k] = ok & (np.abs(n[..., 2]) >= TOP_NORMAL_MIN_Z * size)
    return up


def _footprint(xy):
    """(centre, axes, half sides) of the smallest rectangle around the 1-99 % of the returns."""
    import cv2
    lo, hi = np.percentile(xy, [1, 99], axis=0)
    inner = xy[np.all((xy >= lo) & (xy <= hi), axis=1)]
    corners = cv2.boxPoints(cv2.minAreaRect(inner.astype('float32'))).astype(float)
    a, b = corners[1] - corners[0], corners[2] - corners[1]
    size = np.array([np.linalg.norm(a), np.linalg.norm(b)])
    if size.min() < 1e-6:
        return None
    return corners.mean(0), np.stack([a / size[0], b / size[1]]), size / 2


def top_levels(mask, world, valid_points):
    """[(height, pixels, footprint)] of the mask's separate top faces, highest first; faces of one height are one level."""
    import cv2
    valid = mask & valid_points
    up = _upward(np.where(valid[..., None], world, 0.), valid)
    faces, z = [], world[..., 2]
    left = up.copy()
    while left.sum() >= MIN_PART_PIXELS:
        # the fullest height band first
        values = z[left]; edges = np.arange(values.min(), values.max() + 2 * SEAM_BIN_M, SEAM_BIN_M)
        hist = np.histogram(values, edges)[0]
        peak = edges[int(np.argmax(hist))] + SEAM_BIN_M / 2
        band = left & (np.abs(z - peak) <= TOP_LEVEL_BAND_M)
        left &= np.abs(z - peak) > TOP_LEVEL_BAND_M
        count, labels = cv2.connectedComponents(band.astype('uint8'))
        for i in range(1, count):
            part = labels == i
            if part.sum() < MIN_PART_PIXELS:
                continue
            place = _footprint(world[part][:, :2])
            if place is not None and 2 * place[2].min() >= TOP_MIN_SIDE_M:
                faces.append((float(np.median(z[part])), part, place))
    levels = []
    for height, part, place in sorted(faces, key=lambda f: -f[0]):
        if levels and levels[-1][0] - height < TOP_STEP_M:
            levels[-1][1].append((part, place))
        else:
            levels.append((height, [(part, place)]))
    return levels


def split_top_steps(mask, world, valid_points, setting):
    """([parts, highest first], evidence) or (None, evidence)."""
    levels = top_levels(mask, world, valid_points)
    ev = dict(rule=TOP_STEPS, top_heights_m=[round(h, 4) for h, _ in levels], step_required_m=TOP_STEP_M)
    if len(levels) < 2:
        return None, dict(ev, status='ONE_TOP_HEIGHT')
    rest = mask.copy(); parts = []
    for height, faces in levels[:-1]:
        part = np.zeros(mask.shape, bool)
        for own, (centre, axes, half) in faces:
            local = np.abs((world[..., :2] - centre) @ axes.T)
            with np.errstate(invalid='ignore'):
                below = (world[..., 2] <= height + TOP_LEVEL_BAND_M) & (world[..., 2] >= height - setting['max_front_height_m'])
                part |= own | (rest & valid_points & below & np.all(local <= half + TOP_SKIRT_M, axis=-1))
        # the lower tops are never part of the upper carton
        for low, lower in levels[len(parts) + 1:]:
            for own, (centre, axes, half) in lower:      # with its rim, where the local surface is not flat
                inside = np.all(np.abs((world[..., :2] - centre) @ axes.T) <= half + TOP_LEVEL_BAND_M, axis=-1)
                part &= ~(own | (inside & (np.abs(world[..., 2] - low) <= TOP_LEVEL_BAND_M)))
        part &= rest; rest &= ~part; parts.append(part)
    parts.append(rest)
    ev['part_pixels'] = [int(p.sum()) for p in parts]
    if min(ev['part_pixels']) < MIN_PART_PIXELS:
        return None, dict(ev, status='PART_TOO_SMALL')
    return parts, dict(ev, status='SPLIT')


def _bbox(mask):
    ys, xs = np.nonzero(mask)
    return [float(xs.min()), float(ys.min()), float(xs.max() + 1), float(ys.max() + 1)]


def split_lists(frame, world_camera, detections, masks, geometry):
    """(detections, masks, records): unchanged lists when the policy is absent or nothing is cut."""
    setting = policy(geometry)
    if setting is None:
        return list(detections), list(masks), []
    from ..detection import metric_points
    points = metric_points(frame)
    T = np.asarray(world_camera, float)
    valid = np.isfinite(points).all(-1) & (points[..., 2] > .1) & (points[..., 2] < 3.)
    world = points @ T[:3, :3].T + T[:3, 3]
    gradient = _vertical_gradient(frame.rgb)
    detections, masks, records = list(detections), list(masks), []
    if 'top_steps' in setting:
        for i in range(len(masks)):
            source = np.asarray(masks[i], bool)
            parts, ev = split_top_steps(source, world, valid, setting)
            if parts is None:
                continue
            original = detections[i]
            rule = dict(mode=MODE, basis=setting['basis'], source_detection_index=i, original_bbox_xyxy=original.get('bbox_xyxy'), **ev)
            for k, part in enumerate(parts):
                j = i if k == 0 else len(masks)
                item = dict(original, bbox_xyxy=_bbox(part), stacked_mask_split=dict(rule, part='UPPER' if k == 0 else 'LOWER',
                            **(dict(upper_detection_index=i) if k else dict(lower_detection_index=len(masks)))))
                if k == 0:
                    detections[i], masks[i] = item, part
                else:
                    detections.append(item); masks.append(part)
            records.append(dict(detection_index=i, **ev))
    i = 0
    while i < len(masks):   # an appended lower part is looked at too (three cartons in one mask)
        lower, ev = find_split(np.asarray(masks[i], bool), world, valid, gradient, setting)
        if lower is None:
            if ev.get('status') not in ('NO_FRONT_PLANE', 'FRONT_NOT_TALLER_THAN_A_CARTON', 'NOT_A_FRONT_FACING_THE_ROBOT'):
                records.append(dict(detection_index=i, **ev))
            i += 1
            continue
        j = len(masks)
        upper = np.asarray(masks[i], bool) & ~lower
        rule = dict(mode=MODE, basis=setting['basis'], source_detection_index=i, original_bbox_xyxy=detections[i].get('bbox_xyxy'), **ev)
        detections[i] = dict(detections[i], bbox_xyxy=_bbox(upper), stacked_mask_split=dict(rule, part='UPPER', lower_detection_index=j))
        detections.append(dict(detections[i], bbox_xyxy=_bbox(lower), stacked_mask_split=dict(rule, part='LOWER', upper_detection_index=i)))
        masks[i] = upper
        masks.append(lower)
        records.append(dict(detection_index=i, lower_detection_index=j, **ev))
        i += 1
    return detections, masks, records


def split_result(result, observation, geometry):
    """The segmentation result with stacked masks cut (a new DetectionResult), and the records."""
    if policy(geometry) is None:
        return result, []
    import dataclasses
    detections, masks, records = split_lists(observation.frame, observation.world_camera, result.detections, result.masks, geometry)
    if len(masks) == len(result.masks):
        return result, records
    return dataclasses.replace(result, detections=tuple(detections), masks=tuple(np.asarray(m, bool).copy() for m in masks)), records


def refit_obscured_lowers(boxes, rejected, masks, points, world_camera, geometry, recover_one):
    """A lower mask may also claim a patch of the resolved carton above it.

    Refit only the lower detection. Never turn a rejection into a selectable target.
    The scene keeps the original masks and all returns, including contested pixels.
    """
    from .geometry import transform
    from .site_scene import MEASURED_EXTENT_PAD_M
    from .stack_support import demote_resting_lowers, resting_policy
    setting = policy(geometry)
    if not setting or not boxes or not rejected or not resting_policy(geometry):
        return rejected
    out = list(rejected)
    for pos, item in enumerate(rejected):
        if item['reason'] != 'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD':
            continue
        face = (item.get('evidence') or {}).get('observed_face')
        if not face or abs(face['normal'][0]) < np.cos(np.deg2rad(FRONT_NORMAL_MAX_DEG)):
            continue
        height = sum(abs(face[k][2])*s for k, s in zip(('u', 'v'), face['size_m']))
        if height <= setting['max_front_height_m']:
            continue
        i = item['detection_index']
        mask = np.asarray(masks[i], bool)
        overlaps = [(b, mask & np.asarray(masks[b['detection_index']], bool)) for b in boxes]
        overlaps = [(b, shared) for b, shared in overlaps if shared.sum() >= MIN_PART_PIXELS]
        if len(overlaps) != 1:
            continue
        upper, shared = overlaps[0]
        samples = points[shared]
        samples = samples[np.isfinite(samples).all(axis=1) & (samples[:, 2] > .1) & (samples[:, 2] < 3.)]
        if len(samples) < MIN_PART_PIXELS:
            continue
        local = transform(np.linalg.inv(np.asarray(upper['pose'])) @ world_camera, samples)
        if np.any(abs(local) > np.asarray(upper['size_m']) / 2 + MEASURED_EXTENT_PAD_M):
            continue
        fit = list(masks)
        fit[i] = mask & ~shared
        if fit[i].sum() < MIN_FRONT_PIXELS:
            continue
        result = recover_one(i, fit)
        if result[0] != 'BOX':
            continue
        _, lower = demote_resting_lowers([upper, result[1]], [], geometry)
        if len(lower) != 1 or lower[0]['detection_index'] != i or lower[0]['evidence']['resting_under'] != upper['id']:
            continue
        lower[0]['evidence']['overlapping_upper_mask'] = dict(
            upper_detection_index=upper['detection_index'], original_reason=item['reason'], original_height_m=height,
            shared_pixels=int(shared.sum()), checked_returns=len(samples), envelope_pad_m=MEASURED_EXTENT_PAD_M,
            original_scene_masks_retained=True)
        out[pos] = lower[0]
    return out
