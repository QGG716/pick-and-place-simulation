"""Length of a top face to its far edge, and the carton height from the seam in its front (user 2026-12-23 "按顺序改").

Field jobs 0354be46 and b1745f8f (tree 20261223-c58fcce): the upper right carton, 233 x 133 x 162 mm by the user's tape
(LARGE_233 standing on its 233 x 133 face), measured 220-221 mm long: 12.2-13.0 mm short, over the 12 mm type tolerance,
so no carton type was matched, its mask was not cut at the carton below, and it was refused in every frame. At the edge
farthest from the camera the depth reads about 3 mm too high; these returns leave the fitted plane and the length ends early.

``far_edge_length_policy {mode: FAR_EDGE_FROM_THE_MASK_OUTLINE, basis}``: the far end of the face axis pointing away from
the camera is taken where the mask outline meets the face plane, when that end is free (the surface drops away behind it,
no image border), its returns are still at the face, and the gain is at most MAX_GAIN_M.

``type_height_from_seam_policy {mode: FRONT_SEAM_PICKS_THE_TYPE_HEIGHT, basis}``: when the types matching the face differ in
height (233 x 133 fits 160 and 168 mm), the strongest horizontal line in the front picks one. No clear line: no height.

``lone_top_type_height_policy {mode: WHOLE_TOP_FACE_GIVES_THE_TYPE_HEIGHT_WITHOUT_A_SIDE, basis}`` (job b1745f8f round 2: the same
carton's 33 mm of side was found in one frame and not in the next, and the job stopped on the unknown bottom): a whole top
face without any side takes the height of the types it matches, for the layer bottom only. Needs far_edge_length_policy: a
length read short takes a 233 mm carton for the 213 mm type, whose height is 49 mm less.

All absent = unchanged. Pure numpy; the constants are the implementer's values. Physical acceptance NOT_RUN.
"""
import numpy as np

LENGTH_MODE = 'FAR_EDGE_FROM_THE_MASK_OUTLINE'
SEAM_MODE = 'FRONT_SEAM_PICKS_THE_TYPE_HEIGHT'
LONE_TOP_MODE = 'WHOLE_TOP_FACE_GIVES_THE_TYPE_HEIGHT_WITHOUT_A_SIDE'
SEAM_CUT_MARGIN_M = .005   # as geometry.SIDE_CUT_MARGIN_M
TOP_NORMAL_MIN_Z = .9
STRIPS = 12
MIN_STRIPS = 8
MAX_GAIN_M = .010          # frames of 2026-12-23: 2.8-6.7 mm
MAX_SPREAD_M = .004        # frames: 0.5-2.0 mm
FACE_BAND_M = .008         # returns of the far strip still belonging to the face
DROP_M = .030              # behind a free edge the surface is at least this much lower
BEHIND_M = (.006, .030)
SEAM_BIN_M = .002
SEAM_SEARCH_M = .008       # beyond the lowest and highest candidate
SEAM_PEAK_RATIO = 3.       # as stacked_mask_split; frames: 4.9-5.3
SEAM_PEAK_HALF_M = .0045   # the row on either side of the line, at 2-3 mm per row
# The line is read short: 156-157 mm on the carton of 162 mm by tape (registered 160). Taking a carton for a shorter type puts
# its bottom too high, so a height is taken only up to SEAM_OVER_M below the line; in doubt the caller keeps the largest type.
SEAM_OVER_M = .001
SEAM_SHORT_M = (.008, .004)   # how much shorter the line may read: the lowest candidate, the others
FRONT_BAND_M = .008
MIN_FRONT_PIXELS = 300


def _policy(geometry, key, mode, error):
    value = (geometry or {}).get(key)
    if value is None or (isinstance(value, dict) and value.get('mode') == 'DISABLED'):
        return None
    if (not isinstance(value, dict) or set(value) != {'mode', 'basis'} or value['mode'] != mode
            or not isinstance(value['basis'], str) or not value['basis'].strip()):
        raise ValueError(error + ': {mode: ' + mode + ', basis}')
    return dict(value)


def length_policy(geometry):
    return _policy(geometry, 'far_edge_length_policy', LENGTH_MODE, 'FAR_EDGE_LENGTH_POLICY_INVALID')


def seam_policy(geometry):
    return _policy(geometry, 'type_height_from_seam_policy', SEAM_MODE, 'TYPE_HEIGHT_FROM_SEAM_POLICY_INVALID')


def _needs_types(geometry, error):
    from .measured_envelope import missing_boundary_policy
    types = (missing_boundary_policy(geometry) or {}).get('carton_types') or {}
    if types.get('face_match') != 'SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION':
        raise ValueError(error)


def seam_cut_policy(geometry):
    value = seam_policy(geometry)
    if value is not None:
        _needs_types(geometry, 'TYPE_HEIGHT_FROM_SEAM_POLICY_NEEDS_SPAN_FACE_MATCH')
    return value


def lone_top_policy(geometry):
    value = _policy(geometry, 'lone_top_type_height_policy', LONE_TOP_MODE, 'LONE_TOP_TYPE_HEIGHT_POLICY_INVALID')
    if value is not None:
        _needs_types(geometry, 'LONE_TOP_TYPE_HEIGHT_POLICY_NEEDS_SPAN_FACE_MATCH')
        if length_policy(geometry) is None:
            raise ValueError('LONE_TOP_TYPE_HEIGHT_POLICY_NEEDS_FAR_EDGE_LENGTH_POLICY')
    return value


def recovery_options(geometry):
    """The three policies for geometry.recover, or None when all are absent."""
    out = dict(length=length_policy(geometry), seam=seam_cut_policy(geometry), lone_top=lone_top_policy(geometry))
    return out if any(out.values()) else None


def matching_heights(missing, size2):
    """Heights of the carton types whose two edges both match the measured face (the thickness is left open)."""
    from .measured_envelope import checked_type_extents
    record = checked_type_extents(missing, [float(size2[0]), float(size2[1]), 0.], [False, False], None)[2]
    return sorted({round(float(r['extents'][2]), 4) for r in record.get('candidates', []) if len(r['matched_axes']) == 2})


def pixel_rays(points):
    """Camera-frame rays (z = 1) of every pixel, from the pinhole points themselves; None when they are not pinhole points."""
    h, w = points.shape[:2]; valid = np.isfinite(points).all(-1) & (points[..., 2] > .1)
    if valid.sum() < 1000:
        return None
    v, u = np.nonzero(valid); p = points[valid]; out = np.ones((h, w, 3))
    for axis, pixel, grid in ((0, u, np.arange(w)[None, :]), (1, v, np.arange(h)[:, None])):
        ratio = p[:, axis] / p[:, 2]; a, b = np.polyfit(pixel, ratio, 1)
        if np.max(np.abs(ratio - (a * pixel + b))) > 1e-3:
            return None
        out[..., axis] = a * grid + b
    return out


def extend_face(points, mask, n, x, face_center, size2):
    """(face centre, size, record) in the camera frame with the far end at the mask outline."""
    rays = pixel_rays(points)
    if rays is None:
        return face_center, size2, dict(mode=LENGTH_MODE, status='NOT_A_PINHOLE_FRAME')
    p = np.where((np.isfinite(points).all(-1) & (points[..., 2] > .1))[..., None], points, np.nan)
    axes = np.array([x, np.cross(n, x)]); half = np.asarray(size2, float) / 2
    axis, sign, bound, record = far_edge(mask, p, rays, np.zeros(3), face_center, n, axes, -half, half)
    if bound is None:
        return face_center, size2, record
    gain = abs(bound) - half[axis]; size = np.array(size2, float); size[axis] += gain
    return face_center + axes[axis] * sign * gain / 2, size, record


def cut_at_seam(points, mask, rgb, n, face_center, size2, missing):
    """(pixels of the carton below, or None, record): the mask below the seam that picked the type height."""
    rays = pixel_rays(points); heights = matching_heights(missing, size2)
    if rays is None or rgb is None:
        return None, dict(mode=SEAM_MODE, status='NO_IMAGE')
    p = np.where((np.isfinite(points).all(-1) & (points[..., 2] > .1))[..., None], points, np.nan)
    height, record = seam_height(mask, p, rays, np.zeros(3), rgb, face_center, n, heights)
    if height is None:
        return None, record
    cut = height + SEAM_CUT_MARGIN_M; below = below_cut(p, mask, n, face_center, cut)
    return below, dict(record, cut_m=cut, pixels_below=int(below.sum()), rule='MASK_BELOW_THE_SEAM_IS_THE_CARTON_BELOW')


def below_cut(points, mask, n, center, cut):
    """Pixels deeper than ``cut`` below the face; a pixel without depth goes with the returns of its image row."""
    with np.errstate(invalid='ignore'):
        depth = -((points - center) @ n)
    below = np.asarray(mask, bool) & (depth > cut)
    known = np.asarray(mask, bool) & np.isfinite(depth); hole = np.asarray(mask, bool) & ~np.isfinite(depth)
    share = below.sum(1) / np.maximum(known.sum(1), 1)
    return below | (hole & (share > .5)[:, None])


def lone_top_height(missing, size2, clipped, up, far_record):
    """(height or None, record) of a top face seen without a side: every type it can be has the same height."""
    record = dict(mode=LONE_TOP_MODE, face_m=[float(v) for v in size2])
    if up < TOP_NORMAL_MIN_Z:
        return None, dict(record, status='NOT_A_TOP_FACE')
    if clipped:
        return None, dict(record, status='FACE_CUT_BY_THE_IMAGE')
    heights = set(matching_heights(missing, size2))
    if not heights:
        return None, dict(record, status='FACE_MATCHES_NO_TYPE')
    if (far_record or {}).get('status') != 'EXTENDED':
        # The far edge was not measured: the carton may be longer by up to the correction's own limit.
        longer = np.array(size2, float); longer[int((far_record or {}).get('axis', np.argmax(longer)))] += MAX_GAIN_M
        heights |= set(matching_heights(missing, longer))
    record['heights_m'] = sorted(heights)
    if len(heights) > 1:
        return None, dict(record, status='MATCHING_TYPES_DIFFER_IN_HEIGHT')
    return record['heights_m'][0], dict(record, status='HEIGHT_FROM_CARTON_TYPE', height_m=record['heights_m'][0])


def far_edge(mask, points, rays, camera, center, normal, axes, lo, hi):
    """(axis, sign, bound or None, record). ``points`` (H,W,3) with NaN where there is no depth, ``rays`` (H,W,3) and
    ``camera`` in one frame; ``lo``/``hi``: the measured bounds along the two in-plane ``axes`` from ``center``. ``bound`` is
    the new signed end of that axis; the other end and the other axis stay as measured."""
    mask = np.asarray(mask, bool); axes = np.asarray(axes, float); lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    toward = axes @ (np.asarray(camera, float) - center)
    outside = np.maximum(toward - hi, lo - toward)
    axis = int(np.argmax(outside)); other = 1 - axis
    sign = -1 if toward[axis] > 0 else 1
    record = dict(mode=LENGTH_MODE, axis=axis, sign=sign, measured_length_m=float(hi[axis] - lo[axis]))
    if outside[axis] <= 0:
        return axis, sign, None, dict(record, status='CAMERA_ABOVE_THE_FACE')
    with np.errstate(all='ignore'):
        distance = ((center - camera) @ normal) / (rays @ normal)
        hit = np.where((distance > 0)[..., None], camera + rays * distance[..., None] - center, np.nan)
        along = sign * (hit @ axes[axis]); across = hit @ axes[other]
        height = (points - center) @ normal
    measured = float(hi[axis] if sign > 0 else -lo[axis])
    margin = .08 * (hi[other] - lo[other]); a, b = lo[other] + margin, hi[other] - margin
    border = np.zeros(mask.shape, bool); border[:2] = border[-2:] = True; border[:, :2] = border[:, -2:] = True
    edges = np.linspace(a, b, STRIPS + 1); outline = []; heights = []; drops = []; cut = 0
    for left, right in zip(edges[:-1], edges[1:]):
        strip = (across >= left) & (across < right)
        own = strip & mask
        if own.sum() < 10:
            continue
        end = float(np.percentile(along[own], 99.8))
        outline.append(end)
        cut += bool((own & border & (along > end - .010)).any())
        heights.append(height[own & (along > measured) & (along <= end)])
        behind = height[strip & ~mask & (along > end + BEHIND_M[0]) & (along <= end + BEHIND_M[1])]
        behind = behind[np.isfinite(behind)]
        drops.append(bool(len(behind)) and float(np.median(behind)) < -DROP_M)
    record.update(strips=len(outline), strips_free_behind=int(sum(drops)))
    if len(outline) < MIN_STRIPS:
        return axis, sign, None, dict(record, status='OUTLINE_TOO_SHORT')
    bound = float(np.median(outline)); gain = bound - measured
    spread = float(1.4826 * np.median(np.abs(np.asarray(outline) - bound)))
    record.update(outline_length_m=record['measured_length_m'] + gain, gain_m=gain, spread_m=spread)
    if cut:
        return axis, sign, None, dict(record, status='CUT_BY_THE_IMAGE')
    if gain <= 0:
        return axis, sign, None, dict(record, status='DEPTH_REACHES_THE_OUTLINE')
    if gain > MAX_GAIN_M:
        return axis, sign, None, dict(record, status='GAIN_TOO_LARGE')
    if spread > MAX_SPREAD_M:
        return axis, sign, None, dict(record, status='OUTLINE_NOT_STRAIGHT')
    if sum(drops) < .75 * len(drops):
        return axis, sign, None, dict(record, status='NOT_A_FREE_EDGE')
    band = np.concatenate(heights); band = band[np.isfinite(band)]
    if len(band):
        record['far_strip_height_m'] = float(np.median(band))
        if abs(record['far_strip_height_m']) > FACE_BAND_M:
            return axis, sign, None, dict(record, status='FAR_STRIP_NOT_ON_THE_FACE')
    return axis, sign, sign * bound, dict(record, status='EXTENDED')


def seam_height(mask, points, rays, camera, rgb, center, normal, heights):
    """(height or None, record): the candidate type height at the strongest horizontal line of the front below the face. The
    line is located on the upper carton's own front plane: a lower front standing back is seen deeper than the seam is."""
    heights = sorted(float(h) for h in heights)
    record = dict(mode=SEAM_MODE, candidates_m=heights)
    if len(heights) < 2:
        return None, dict(record, status='NOTHING_TO_CHOOSE')
    with np.errstate(all='ignore'):
        down = -((points - center) @ normal)
        own = np.asarray(mask, bool) & (down > .02) & (down < heights[-1] + .08)
    if own.sum() < MIN_FRONT_PIXELS:
        return None, dict(record, status='NO_FRONT')
    p = points[own]; h = down[own]; seed = h < heights[0] - .02
    if seed.sum() < MIN_FRONT_PIXELS:
        return None, dict(record, status='NO_FRONT')
    middle = p[seed].mean(0)
    front = np.linalg.svd(p[seed] - middle, full_matrices=False)[2][2]
    on = np.abs((p - middle) @ front) <= FRONT_BAND_M
    gray = np.asarray(rgb, float).mean(-1); gradient = np.zeros_like(gray)
    gradient[1:-1] = np.abs(gray[2:] - gray[:-2])
    with np.errstate(all='ignore'):
        distance = ((middle - camera) @ front) / (rays[own][on] @ front)
        h = -((camera + rays[own][on] * distance[:, None] - center) @ normal)
    g = gradient[own][on]
    edges = np.arange(.03, heights[-1] + .08, SEAM_BIN_M); index = np.digitize(h, edges) - 1
    keep = (index >= 0) & (index < len(edges) - 1)
    count = np.bincount(index[keep], minlength=len(edges) - 1)
    total = np.bincount(index[keep], weights=g[keep], minlength=len(edges) - 1)
    mean = np.where(count >= 8, total / np.maximum(count, 1), np.nan); at = edges[:-1] + SEAM_BIN_M / 2
    allowed = np.isfinite(mean) & (at >= heights[0] - SEAM_SEARCH_M) & (at <= heights[-1] + SEAM_SEARCH_M)
    level = float(np.nanmedian(mean)) if np.isfinite(mean).any() else 0.
    if not allowed.any() or level <= 0:
        return None, dict(record, status='NO_SEAM_RANGE')
    best = int(np.argmax(np.where(allowed, mean, -np.inf)))
    near = np.isfinite(mean) & (np.abs(at - at[best]) <= SEAM_PEAK_HALF_M)   # both rows next to the line respond
    weight = np.maximum(mean[near] - level, 0.)
    seam = float(np.average(at[near], weights=weight)) if weight.sum() > 0 else float(at[best])
    record.update(seam_m=seam, peak_ratio=float(mean[best] / level))
    if record['peak_ratio'] < SEAM_PEAK_RATIO:
        return None, dict(record, status='NO_CLEAR_SEAM')
    fit = [x for i, x in enumerate(heights) if x - SEAM_SHORT_M[min(i, 1)] <= seam <= x + SEAM_OVER_M]
    if len(fit) != 1:
        return None, dict(record, status='SEAM_MATCHES_NO_SINGLE_HEIGHT')
    return fit[0], dict(record, status='CHOSEN', height_m=fit[0])
