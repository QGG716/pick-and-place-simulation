"""A measured carton bound to its measured top face, for contact_search.top_contact (offline what-if, user 2026-12-11:
"二是尝试把箱堆拉近后，再测试第二层的顶吸和第一层的正吸", the second layer being "顶层下面的那一层").

Box recovery binds a measured carton to its front face (local +Z = the gripped face, the native binding; local X = the
second plane's normal made orthogonal to the front, for a carton under the camera its top). ``rebind_to_top_face``
turns that same carton into one bound to its top: the envelope, the measured box, their boundary intervals and the
thickness check's per-axis fields are permuted (new X = old Z, new Y = -old Y, new Z = old X; a proper rotation, the
cuboids unchanged), and the gripped top face gets the gripped front face's rule (2026-11-21, measured_envelope: "Bound =
fitted plane + depth-noise allowance, never inside an accepted sample"): the measured box's top is the measured top plane
(on the box's centre line) and the envelope's top is that plane + DEPTH_NOISE_ALLOWANCE_M, or the highest accepted top
sample if higher. Without it the top edge of a front-bound carton is the front face's upper edge, which has no depth
boundary of its own (above it the camera sees the same carton's top) and grew to the carton type's edge plus its pad,
about 12 mm above the measured top (round 4 of job 51dcb764) - more than the rigid cup inserts clear. The face record is
the measured box's new top face with the frame's own top-plane samples (own mask, within TOP_BAND_M of the measured top
plane, inside the measured box footprint) as seal support. Only when the carton's second measured plane is a top (normal
within MAX_TOP_TILT_DEG of base +Z) within MAX_TOP_SHIFT_M of the front-measured top; else refused with a reason. The
front-face record is dropped: this carton is then searched for top grips only (top_face_center_candidates). Nothing here
is a field rule: the replay tool applies it on request (--top-grip), the scene being built before (target-claimed returns
between the new and the old envelope top stay out of the scene, as returns in front of a gripped front face do).

``rebind_to_front_face`` is the same rebinding the other way (offline what-if, user 2026-12-12 "最底层的3箱…试试这3箱的顶吸和
正吸"): a carton that box recovery bound to its top (local X = its measured front's normal, the side facing the robot at base
+X) is bound to its measured front face with the same axis permutation (it is its own inverse) and the gripped front face's
rule; the top-face record is dropped (front grips only). Applied on request (replay --front-grip).

``grip_face_policy.rebound_face_envelope`` (2026-12-15, see envelope_settings) changes only which samples may raise the
rebound face's envelope above plane + allowance: not those in the mask's edge band, not isolated groups."""
import numpy as np
from scipy import ndimage

from .geometry import corners, rigid, transform
from .measured_envelope import DEPTH_NOISE_ALLOWANCE_M

TOP_BAND_M = .004
FOOTPRINT_MARGIN_M = .002
MAX_TOP_TILT_DEG = 20.
MIN_TOP_SAMPLES = 200
MAX_TOP_SHIFT_M = .01
# new local axis i = sign * old local axis OLD[i]
OLD = (2, 1, 0)
SIGN = (1., -1., 1.)
P = np.array([[0., 0., 1.], [0., -1., 0.], [1., 0., 0.]])  # columns: new axes in old local coordinates


def _pose(T):
    T = np.asarray(T, float).copy(); T[:3, :3] = T[:3, :3] @ P
    return T


def _size(size):
    s = np.asarray(size, float)
    return [float(s[OLD[i]]) for i in range(3)]


def _lo_hi(lo, hi):
    lo = np.asarray(lo, float); hi = np.asarray(hi, float); nlo = []; nhi = []
    for i in range(3):
        a = OLD[i]
        if SIGN[i] > 0: nlo.append(float(lo[a])); nhi.append(float(hi[a]))
        else: nlo.append(float(-hi[a])); nhi.append(float(-lo[a]))
    return nlo, nhi


def _interval(item):
    a = item['axis']; i = OLD.index(a); s = SIGN[i]; out = dict(item, axis=i, side=int(item['side']*s))
    for key in ('measured_m', 'outer_m'):
        if key in out and out[key] is not None: out[key] = float(s*out[key])
    if isinstance(out.get('interval_m'), list): out['interval_m'] = sorted(float(s*v) for v in out['interval_m'])
    out['rebound_from'] = dict(axis=a, side=item['side'])
    return out


def _per_axis(values):
    return [values[OLD[i]] for i in range(3)]


# Base direction of the face each rebinding binds to (the stack faces the robot at base +X, B8 facing base -X).
FACE_DIRECTION = dict(top=(0., 0., 1.), front=(1., 0., 0.))


def measured_plane(box, direction):
    """The first of the box's observed plane models after its bound face whose normal lies within MAX_TOP_TILT_DEG of
    ``direction`` (base frame), else None."""
    limit = np.cos(np.deg2rad(MAX_TOP_TILT_DEG)); d = np.asarray(direction, float)
    for plane in (box.get('observed_plane_models') or [])[1:]:
        n = np.asarray(plane['normal'], float); n = n/np.linalg.norm(n)
        if n @ d >= limit: return dict(center=np.asarray(plane['center_m'], float), normal=n)
    return None


def top_plane(box):
    """The measured top plane among the box's observed plane models, else None."""
    return measured_plane(box, FACE_DIRECTION['top'])


def rebind_to_top_face(box, world_points, valid, mask, envelope=None):
    """(rebound box, record); (None, record with reason) when the carton cannot be bound to a measured top. ``envelope``:
    envelope_settings' result, or None (every accepted sample may raise the envelope, as before)."""
    return _rebind(box, world_points, valid, mask, 'top', envelope)


def rebind_to_front_face(box, world_points, valid, mask, envelope=None):
    """(rebound box, record); (None, record with reason) when a top-bound carton cannot be bound to its measured front."""
    return _rebind(box, world_points, valid, mask, 'front', envelope)


ENVELOPE_MODE = 'EDGE_BAND_AND_ISOLATED_SAMPLES_DO_NOT_RAISE'


def envelope_settings(value):
    """grip_face_policy.rebound_face_envelope (2026-12-15, user on the third-layer right carton of job 38a94eaa, frame
    bf8a51ea: "一是“第三层右箱的箱顶后边缘有十几个点高出顶面约 4 mm，整个顶面的包络跟着抬高到平面上方 5.45 mm”，这个处理明显是因小
    失大，不合理，要改";
    absent = every accepted sample may raise it, unchanged): {mode: EDGE_BAND_AND_ISOLATED_SAMPLES_DO_NOT_RAISE,
    edge_band_px 1-20, coherent_pixels 1-1000, basis}. The rebound face's envelope stays plane (on the box centre line) +
    depth-noise allowance; an accepted sample above that raises it only when it lies more than edge_band_px from the
    target mask's border and belongs to an 8-connected group of such samples of at least coherent_pixels pixels. Samples in
    the edge band are where the face meets what lies behind it in the image (the camera sees a lower top at a grazing
    angle, the depth there mixes both); a smaller group is depth noise. Both are recorded, never used. Implementer's
    reading and values (7 px and 30 px, the 2026-12-11 recheck tolerance's band and group size)."""
    keys = {'mode', 'edge_band_px', 'coherent_pixels', 'basis'}
    band = value.get('edge_band_px') if isinstance(value, dict) else None
    group = value.get('coherent_pixels') if isinstance(value, dict) else None
    if (not isinstance(value, dict) or value.get('mode') != ENVELOPE_MODE or set(value) != keys
            or not str(value.get('basis', '')).strip() or type(band) is not int or not 1 <= band <= 20
            or type(group) is not int or not 1 <= group <= 1000):
        raise ValueError('GRIP_FACE_POLICY_REBOUND_FACE_ENVELOPE_INVALID')
    return dict(value)


def _envelope_face_bound(heights, rows, cols, mask, floor, setting):
    """(bound, record) under envelope_settings: heights of the accepted samples along the face normal (same origin as
    floor = plane + allowance), their image rows / cols, the target mask."""
    mask = np.asarray(mask, bool)
    dist = ndimage.distance_transform_edt(mask)[rows, cols]
    band = dist <= setting['edge_band_px']
    above = heights > floor
    inner = above & ~band
    image = np.zeros(mask.shape, bool); image[rows[inner], cols[inner]] = True
    labels, _ = ndimage.label(image, structure=np.ones((3, 3), bool))
    lab = labels[rows[inner], cols[inner]]; sizes = np.bincount(lab)
    coherent = sizes[lab] >= setting['coherent_pixels']
    h = heights[inner]
    bound = max(floor, float(h[coherent].max())) if coherent.any() else floor
    top = lambda v: float(v.max()-floor) if len(v) else None
    groups = lambda keep: int(len(np.unique(lab[keep]))) if keep.any() else 0
    record = dict(mode=setting['mode'], edge_band_px=setting['edge_band_px'], coherent_pixels=setting['coherent_pixels'],
                  samples=int(len(heights)), samples_above_plane_plus_allowance=int(above.sum()),
                  edge_band_samples_above=int((above & band).sum()), edge_band_max_above_allowance_m=top(heights[above & band]),
                  isolated_groups=groups(~coherent), isolated_samples=int((~coherent).sum()),
                  isolated_max_above_allowance_m=top(h[~coherent]), coherent_groups=groups(coherent),
                  coherent_samples=int(coherent.sum()), coherent_max_above_allowance_m=top(h[coherent]),
                  bound_above_allowance_m=float(bound-floor), basis=setting['basis'])
    return bound, record


def _rebind(box, world_points, valid, mask, w, envelope=None):
    W = w.upper(); other = dict(top='front', front='top')[w]
    record = dict(box_id=box['id'], rule=f'MEASURED_CARTON_REBOUND_TO_ITS_MEASURED_{W}_FACE',
                  permutation=dict(new_x='old_z', new_y='-old_y', new_z='old_x'))
    m = box.get('measured_box'); u = box.get('uncertainty') or {}
    if not m or u.get('kind') != 'MEASURED_BOUNDARY_INTERVALS':
        return None, dict(record, reason='NOT_A_MEASURED_BOX')
    top = measured_plane(box, FACE_DIRECTION[w])
    if top is None: return None, dict(record, reason=f'NO_MEASURED_{W}_PLANE')
    T = rigid(m['pose']); h = np.asarray(m['size_m'], float)/2
    if T[:3, 0] @ top['normal'] < np.cos(np.deg2rad(MAX_TOP_TILT_DEG)):
        return None, dict(record, reason=f'MEASURED_BOX_X_IS_NOT_THE_{W}_NORMAL', box_x=T[:3, 0].tolist())
    sel = np.asarray(mask, bool) & np.asarray(valid, bool)
    p = np.asarray(world_points)[sel]; rows, cols = np.nonzero(sel)
    local = (p-T[:3, 3])@T[:3, :3]
    near = abs((p-top['center'])@top['normal']) <= TOP_BAND_M
    inside = (abs(local[:, 1]) <= h[1]+FOOTPRINT_MARGIN_M) & (abs(local[:, 2]) <= h[2]+FOOTPRINT_MARGIN_M)
    samples = p[near & inside]; rows, cols = rows[near & inside], cols[near & inside]
    if len(samples) < MIN_TOP_SAMPLES:
        return None, dict(record, reason=f'TOO_FEW_{W}_SAMPLES', samples=int(len(samples)), minimum=MIN_TOP_SAMPLES)
    R = _pose(T)[:3, :3]; c = T[:3, 3]; hn = np.asarray(_size(m['size_m']))/2
    # The measured top plane on the box's centre line, and the samples' heights, along the new Z (from the old centre).
    t = float(top['normal']@(top['center']-c)/(top['normal']@R[:, 2]))
    if abs(t-hn[2]) > MAX_TOP_SHIFT_M:
        return None, dict(record, reason=f'{W}_PLANE_FAR_FROM_THE_{other.upper()}_MEASURED_{W}', plane_m=t, measured_top_m=float(hn[2]))
    heights = (samples-c)@R[:, 2]
    mlo = -hn.copy(); mhi = hn.copy(); mhi[2] = t
    elo, ehi = (np.asarray(v, float) for v in _lo_hi(u['lower_m'], u['upper_m']))
    previous_top = float(ehi[2]); every_sample_top = max(t+DEPTH_NOISE_ALLOWANCE_M, float(heights.max()))
    if envelope is None: ehi[2] = every_sample_top; envelope_record = None
    else:
        ehi[2], envelope_record = _envelope_face_bound(heights, rows, cols, mask, t+DEPTH_NOISE_ALLOWANCE_M, envelope)
        envelope_record['every_accepted_sample_above_face_m'] = float(every_sample_top-t)
    if (elo > mlo+1e-12).any() or (ehi < mhi-1e-12).any():
        return None, dict(record, reason='MEASURED_BOX_NOT_INSIDE_THE_ENVELOPE')
    shift = (mlo+mhi)/2; cn = c+R@shift; size = mhi-mlo; h2 = size/2
    Tn = np.eye(4); Tn[:3, :3] = R; Tn[:3, 3] = cn
    elo -= shift; ehi -= shift
    centre = cn+R[:, 2]*h2[2]
    uv = np.c_[(samples-centre)@R[:, 0], (samples-centre)@R[:, 1]]
    _, idx = np.unique(np.floor(uv/.002).astype(int), axis=0, return_index=True)
    offset = (samples-centre)@R[:, 2]
    face = dict(center_m=centre.tolist(), normal=R[:, 2].tolist(), u=R[:, 0].tolist(), v=R[:, 1].tolist(),
                size_m=[float(size[0]), float(size[1])], observed=True, face=f'measured_{w}_rebound',
                support_points_uv_m=uv[idx].tolist(), support_radius_m=.004)
    out = dict(box)
    Te = Tn.copy(); Te[:3, 3] = cn+R@((elo+ehi)/2); se = (ehi-elo).tolist()
    out.update(pose=Te.tolist(), size_m=se, corners_m=corners(Te, se).tolist(), faces=[face],
               observed_faces=[f'measured_{w}_rebound', f'{other}_face_not_gripped'], measured_size_m=size.tolist())
    out['measured_box'] = dict(pose=Tn.tolist(), size_m=size.tolist(), corners_m=corners(Tn, size).tolist(), faces=[face])
    if box.get('collision_envelope'):
        out['collision_envelope'] = dict(pose=Te.tolist(), size_m=se, corners_m=corners(Te, se).tolist())
    if box.get('observed_side_geometry'):
        g = box['observed_side_geometry']; Tg = _pose(g['pose']); sg = _size(g['size_m'])
        out['observed_side_geometry'] = dict(g, pose=Tg.tolist(), size_m=sg, corners_m=corners(Tg, sg).tolist(), faces=[face])
    intervals = []
    for item in (_interval(i) for i in u['intervals']):
        a = item['axis']; d = shift[a]
        for key in ('measured_m', 'outer_m'):
            if item.get(key) is not None: item[key] = float(item[key]-d)
        if isinstance(item.get('interval_m'), list): item['interval_m'] = [float(v-d) for v in item['interval_m']]
        if (a, item['side']) == (2, 1):
            item.update(measured_m=float(h2[2]), outer_m=float(ehi[2]), interval_m=[float(h2[2]), float(ehi[2])],
                        method=f'GRIPPED_{W}_FACE_PLANE_BOUND', gripped_face_rule=dict(
                            previous_outer_m=float(previous_top-shift[2]), previous_method=item.get('method'),
                            rule=f'MEASURED_{W}_PLANE_PLUS_DEPTH_NOISE_ALLOWANCE_NEVER_INSIDE_AN_ACCEPTED_{W}_SAMPLE'
                                 if envelope is None else f'MEASURED_{W}_PLANE_PLUS_DEPTH_NOISE_ALLOWANCE_'
                                 f'NEVER_INSIDE_A_COHERENT_GROUP_OF_{W}_SAMPLES_OUTSIDE_THE_MASK_EDGE_BAND',
                            basis=f'the gripped front face rule of 2026-11-21 applied to the gripped {w} face'
                                  if envelope is None else envelope['basis']))
        intervals.append(item)
    nu = dict(u, lower_m=elo.tolist(), upper_m=ehi.tolist(), intervals=intervals, frame=f'MEASURED_BOX_REBOUND_TO_{W}')
    check = u.get('thickness_check')
    if check:
        check = dict(check)
        for key in ('size_index_per_axis', 'axis_extents_m'):
            if isinstance(check.get(key), list) and len(check[key]) == 3: check[key] = _per_axis(check[key])
        if isinstance(check.get('matched_face_axes'), list):
            check['matched_face_axes'] = [OLD.index(a) for a in check['matched_face_axes']]
        check[f'rebound_to_{w}'] = 'per-axis fields permuted with the box axes (new x = old z, new y = old y, new z = old x)'
        nu['thickness_check'] = check
    mbp = u.get('missing_boundary_policy')
    if mbp:
        mbp = dict(mbp)
        for key in ('axis_defaults_m', 'size_index_per_axis'):
            if isinstance(mbp.get(key), list) and len(mbp[key]) == 3: mbp[key] = _per_axis(mbp[key])
        nu['missing_boundary_policy'] = mbp
    out['uncertainty'] = nu
    q = dict(box.get('quality') or {})
    q[f'{w}_grip_rebinding'] = dict(record, **{f'{w}_samples': int(len(samples))}, support_cells=int(len(idx)),
        **{f'{w}_plane_normal': top['normal'].tolist()}, face_normal=R[:, 2].tolist(),
        normal_angle_deg=float(np.degrees(np.arccos(np.clip(top['normal']@R[:, 2], -1, 1)))),
        samples_above_face_m=dict(median=float(np.median(offset)), p05=float(np.quantile(offset, .05)),
                                  p95=float(np.quantile(offset, .95))),
        face_size_m=face['size_m'], band_m=TOP_BAND_M, footprint_margin_m=FOOTPRINT_MARGIN_M,
        **{f'{w}_moved_to_the_plane_m': float(t-hn[2]), f'envelope_{w}_above_face_m': float(ehi[2]-h2[2]),
           f'previous_envelope_{w}_above_face_m': float(previous_top-shift[2]-h2[2])},
        **({} if envelope_record is None else {'rebound_face_envelope': envelope_record}),
        note=f'The seal face is the measured {w} plane on the box centre line; envelope {w} = plane + depth-noise allowance '
             f'(never inside an accepted {w} sample). {other.capitalize()}-face record dropped: {w} grips only for this carton.')
    out['quality'] = q
    return out, dict(record, **{f'{w}_samples': int(len(samples))}, face_size_m=face['size_m'],
                     samples_above_face_median_m=float(np.median(offset)), **{f'{w}_moved_to_the_plane_m': float(t-hn[2]),
                     f'envelope_{w}_above_face_m': float(ehi[2]-h2[2]),
                     f'previous_envelope_{w}_above_face_m': float(previous_top-shift[2]-h2[2]),
                     **({} if envelope_record is None else {'rebound_face_envelope': envelope_record})})


GRIP_FACE_MODE = 'TOP_FACE_AT_OR_BELOW_HEIGHT_ELSE_FRONT'


def grip_face_settings(value):
    """grip_face_policy (2026-12-13, user "顶3、中2、下3这8箱的连续卸货 ... 问题主要集中在'隔远了底层顶吸够不着'和'隔近了上层箱子
    无法脱垛'这两大问题上，我要你去解决这两个问题，目前所有的条件、门控和layout都允许你修改"; absent = the face box recovery bound,
    unchanged): {mode: TOP_FACE_AT_OR_BELOW_HEIGHT_ELSE_FRONT, max_top_z_m 0-1, basis}. Needs contact_search.top_contact.
    A measured carton whose measured top (base z, on its centre line) is at or below max_top_z_m is gripped on its measured
    top (rebind_to_top_face when box recovery bound its front), one whose top is above it on its measured front
    (rebind_to_front_face when bound to its top). A rebinding refused (no measured top / front plane, too few samples, ...)
    keeps the carton's binding and is recorded. With the tool straight down the TCP reaches about 0.49-0.54 m from the J1 axis
    above a 0.29 m top and about 0.61 m above a 0.12 m top, about 0.45 m above a 0.44 m top: the top layer (tops 0.44 m) is
    gripped on its front, the lower layers (0.29 / 0.12 m) on their tops (2026-12-13 kinematics)."""
    top = value.get('max_top_z_m') if isinstance(value, dict) else None
    if (not isinstance(value, dict) or value.get('mode') != GRIP_FACE_MODE
            or not set(value) <= {'mode', 'max_top_z_m', 'basis', 'other_face', 'rotated_front_top_deg', 'other_face_basis',
                                    'rebound_face_envelope'}
            or not str(value.get('basis', '')).strip() or type(top) not in (float, int) or not np.isfinite(top) or not 0. <= top <= 1.):
        raise ValueError('GRIP_FACE_POLICY_INVALID')
    out = dict(value, max_top_z_m=float(top))
    if 'rebound_face_envelope' in value: out['rebound_face_envelope'] = envelope_settings(value['rebound_face_envelope'])
    if 'other_face' in value or 'rotated_front_top_deg' in value:
        # User decision 2026-12-14 "一是1-5都改" (item 4): other_face SEARCHED_AFTER_THE_PREFERRED - the other face's
        # binding is searched for the same carton after the preferred one failed (contact_search.top_contact and the
        # front rules unchanged); rotated_front_top_deg: a carton whose measured front normal lies more than this from
        # base X in the horizontal plane prefers its top whatever its height. Absent = one face, unchanged.
        deg = value.get('rotated_front_top_deg')
        if (value.get('other_face') != OTHER_FACE_MODE or type(deg) not in (float, int) or not 10. <= deg <= 80.
                or not str(value.get('other_face_basis', '')).strip()):
            raise ValueError('GRIP_FACE_POLICY_INVALID: other_face ' + OTHER_FACE_MODE + ', rotated_front_top_deg 10-80, other_face_basis')
        out['rotated_front_top_deg'] = float(deg)
    return out


OTHER_FACE_MODE = 'SEARCHED_AFTER_THE_PREFERRED'
ALTERNATE_KEY = 'grip_face_alternate'


def front_yaw_from_base_x_deg(box):
    """Horizontal angle (deg, 0-90) between the measured front's normal and base X, or None (no front / vertical normal)."""
    if bound_face_kind(box) != 'front': return None   # only a front binding carries its measured front normal
    n = rigid(box['pose'])[:3, 2]
    h = np.asarray(n[:2], float)
    if np.linalg.norm(h) < 1e-6: return None
    return float(np.rad2deg(np.arccos(min(1., abs(h[0]) / np.linalg.norm(h)))))


def bound_face_kind(box):
    """'top' when the box's bound face (local +Z) lies within MAX_TOP_TILT_DEG of base +Z, else 'front'."""
    z = rigid(box['pose'])[:3, 2]
    return 'top' if z @ np.asarray(FACE_DIRECTION['top']) >= np.cos(np.deg2rad(MAX_TOP_TILT_DEG)) else 'front'


def measured_top_z(box):
    """Base z of the carton's measured top on its measured box's centre line: the bound face when it is a top, else the
    measured top plane (None without one)."""
    m = box.get('measured_box') or {}
    T = rigid(m.get('pose', box['pose'])); c = T[:3, 3]
    if bound_face_kind(box) == 'top':
        return float(c[2] + np.asarray(m.get('size_m', box['size_m']), float)[2] / 2 * T[2, 2])
    plane = top_plane(box)
    if plane is None: return None
    n = plane['normal']
    return float(plane['center'][2] - (n[0] * (c[0] - plane['center'][0]) + n[1] * (c[1] - plane['center'][1])) / n[2])


def apply_grip_face_policy(boxes, setting, world_points, valid, masks):
    """(boxes, records) under grip_face_policy (see grip_face_settings); the list is a new one, boxes not rebound are the same
    objects."""
    setting = grip_face_settings(setting); out = []; records = []
    other = setting.get('other_face') == OTHER_FACE_MODE
    for box in boxes:
        box = {k: v for k, v in box.items() if k != ALTERNATE_KEY} if ALTERNATE_KEY in box else box
        kind = bound_face_kind(box); z = measured_top_z(box)
        want = 'front' if z is None or z > setting['max_top_z_m'] else 'top'
        record = dict(box_id=box['id'], bound_face=kind, measured_top_z_m=z, max_top_z_m=setting['max_top_z_m'], wanted_face=want)
        if other:
            yaw = front_yaw_from_base_x_deg(box)
            record['front_yaw_from_base_x_deg'] = yaw
            if yaw is not None and yaw > setting['rotated_front_top_deg'] and want == 'front':
                want = record['wanted_face'] = 'top'; record['rule'] = 'ROTATED_CARTON_PREFERS_ITS_TOP'
        index = box['detection_index']
        if want == kind:
            chosen = box; records.append(dict(record, result='KEPT_BOUND_FACE'))
        else:
            rebound, rec = _rebind(box, world_points, valid, masks[index], want, setting.get('rebound_face_envelope'))
            if rebound is None:
                chosen = box; records.append(dict(record, result='REBINDING_REFUSED_BOUND_FACE_KEPT', rebinding=rec))
            else:
                q = dict(rebound.get('quality') or {})
                q['grip_face_policy'] = dict(record, result=f'REBOUND_TO_{want.upper()}', basis=setting['basis'])
                rebound['quality'] = q
                chosen = rebound; records.append(dict(record, result=f'REBOUND_TO_{want.upper()}', rebinding=rec))
        if other:
            # The other face of the same measured carton, searched after the preferred one (planner: alternate face).
            chosen_kind = bound_face_kind(chosen); second = dict(top='front', front='top')[chosen_kind]
            if second == kind:
                alternate, rec = box, dict(rule='ORIGINAL_BINDING')
            else:
                alternate, rec = _rebind(box, world_points, valid, masks[index], second, setting.get('rebound_face_envelope'))
            records[-1] = dict(records[-1], other_face=second, other_face_result='READY' if alternate is not None else 'REBINDING_REFUSED',
                               **({} if alternate is not None else dict(other_face_rebinding=rec)))
            if alternate is not None:
                chosen = dict(chosen, **{ALTERNATE_KEY: dict(alternate, grip_face_order=2, grip_face=second)})
        out.append(chosen)
    return out, records
