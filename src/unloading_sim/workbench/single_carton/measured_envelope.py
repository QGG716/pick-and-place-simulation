"""Evidence-bounded collision geometry, separate from the observed contact box.

Constants are calibrated by the deterministic synthetic sweep, not sensor
qualification. Missing silhouette depth never certifies a carton boundary.
"""
from copy import deepcopy as _deepcopy
import contextvars as _contextvars

# box_recovery_implementation (round 3 5.3): PYTHON_VECTORIZED copies the box records with
# _fast_copy (the same values and structure; floats and strings are immutable) instead of
# copy.deepcopy, which walked every support point list (about 40 ms per recovered box).
IMPLEMENTATION=_contextvars.ContextVar('box_recovery_implementation',default='PYTHON')


def _fast_copy(x):
    if isinstance(x,dict):return {k:_fast_copy(v) for k,v in x.items()}
    if isinstance(x,list):return [_fast_copy(v) for v in x] if x and not isinstance(x[0],(float,int,str,bool,type(None))) else \
        (list(x) if all(isinstance(v,(float,int,str,bool,type(None))) for v in x) else [_fast_copy(v) for v in x])
    if isinstance(x,tuple):return tuple(_fast_copy(v) for v in x)
    if isinstance(x,np.ndarray):return x.copy()
    if isinstance(x,(float,int,str,bool,type(None),np.floating,np.integer,np.bool_)):return x
    return _deepcopy(x)


def deepcopy(x):
    return _fast_copy(x) if IMPLEMENTATION.get() in ('PYTHON_VECTORIZED','NATIVE_LIBRARY') else _deepcopy(x)
import cv2
import numpy as np
from .geometry import transform, corners

BOUNDARY_PIXEL_FOOTPRINTS = 1.0
DEPTH_NOISE_ALLOWANCE_M = .003


def max_carton_extent(geometry=None):
    g=geometry or {};value=g.get('max_carton_extent_m',.40)
    if type(value) not in (int,float) or not np.isfinite(value) or not 0<value<=.40:
        raise ValueError('MAX_CARTON_EXTENT_INVALID')
    if 'max_carton_extent_m' in g and not str(g.get('max_carton_extent_basis','')).strip():
        raise ValueError('MAX_CARTON_EXTENT_BASIS_REQUIRED')
    return float(value)


MISSING_DEFAULT_SIZE_RULE='MISSING_BOUNDARY_DEFAULT_SIZE_NOT_MAXIMUM_EXTENT'
# User statement 2026-12-07 "最近的测试都是长宽这一面面向机械臂": size_m = [length, width, height],
# the visible face is length x width, the thickness along the face normal is the height.
LENGTH_WIDTH_FACING='LENGTH_WIDTH_FACE_TOWARD_ROBOT'


def missing_boundary_policy(geometry=None):
    """User decision 2026-12-07 "缺失边界、取最大尺寸这条要取消掉，缺失边界，按默认尺寸":
    geometry.missing_boundary_policy {mode: DEFAULT_SIZE, size_m: [a, b, c], basis}.
    A measured box's edge with no boundary evidence ends at the opposite edge plus the
    default dimension of that axis (never inside the measured span plus its pad) instead
    of the maximum carton extent; evidence bounds that are tighter still win. Absent or
    mode MAXIMUM_EXTENT keeps the maximum extent."""
    value=(geometry or {}).get('missing_boundary_policy')
    if value is None or (isinstance(value,dict) and value.get('mode')=='MAXIMUM_EXTENT'):return None
    if (not isinstance(value,dict) or value.get('mode')!='DEFAULT_SIZE' or
            set(value)-{'mode','size_m','basis','facing','thickness_check','carton_types'} or
            not isinstance(value.get('basis'),str) or not value['basis'].strip() or
            value.get('facing',LENGTH_WIDTH_FACING) not in (LENGTH_WIDTH_FACING,'CLOSEST_SPANS')):
        raise ValueError('MISSING_BOUNDARY_POLICY_INVALID')
    size=value.get('size_m')
    if not _valid_size(size,geometry):raise ValueError('MISSING_BOUNDARY_DEFAULT_SIZE_INVALID')
    out=dict(mode='DEFAULT_SIZE',size_m=[float(v) for v in size],basis=value['basis'])
    if 'facing' in value:out['facing']=value['facing']
    check=thickness_check_policy(value.get('thickness_check'))
    if check is not None:out['thickness_check']=check
    types=carton_types_policy(value.get('carton_types'),out['size_m'],geometry)
    if types is not None:
        if check is None:raise ValueError('MISSING_BOUNDARY_CARTON_TYPES_NEED_THICKNESS_CHECK')
        out['carton_types']=types
    return out


def _valid_size(size,geometry):
    return (isinstance(size,list) and len(size)==3 and all(type(v) in (int,float) and np.isfinite(v) and v>0 for v in size)
            and max(size)<=max_carton_extent(geometry))


# carton_types (user decision 2026-12-08 "一是要做多箱型，大箱子的尺寸是长213mm*宽140mm*高113mm", after
# field jobs 18:12-18:23 where every larger carton was refused): several carton types inside
# missing_boundary_policy, each [length, width, height] in the same facing as size_m (the first type is
# size_m itself). The thickness check matches the measured face to every type; the type whose evidenced
# face edges are closest wins, and types within TYPE_TIE_M of the closest are a tie that takes the
# largest type (the unevidenced spans are lower bounds: the rule "take the largest consistent edge" of
# task 2026-12-07 3.4 applied across types). No type consistent: CARTON_SIZE_MISMATCH (unchanged fallback).
TYPE_TIE_M=.005


FACE_MATCH_MODES=('EVIDENCED_EDGES','SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION')


# face_common_edge_policy (user 2026-12-08 on field frame d3568bd4 det 3, the front and top of a lying carton recovered
# as one 221 x 209 mm face: "正面和顶面被分割成了一块，这是明显的错误，要去解决"): the mask had leaked onto the upper
# carton's front face, coplanar with this front (fronts aligned, user premise 2026-12-07), above this carton's own
# accepted top face. A cuboid's face ends at its common edge with an adjacent face: samples of the face plane on the far
# side of an accepted adjacent face's plane (beyond COMMON_EDGE_TOLERANCE) are not this carton - they leave the measured
# face, the envelope's samples and its own-surface extension (they stay scene returns). Absent / DISABLED = unchanged.
COMMON_EDGE_MODE='SAMPLES_BEYOND_ADJACENT_FACE_NOT_THIS_CARTON'


def common_edge_policy(geometry=None):
    value=(geometry or {}).get('face_common_edge_policy')
    if value is None or (isinstance(value,dict) and value.get('mode')=='DISABLED'):return None
    if (not isinstance(value,dict) or value.get('mode')!=COMMON_EDGE_MODE or set(value)-{'mode','basis'}
            or not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('FACE_COMMON_EDGE_POLICY_INVALID: {mode: '+COMMON_EDGE_MODE+', basis}')
    return dict(value)


# image_border_policy (user decision 2026-12-08 on the question about the bottom row cut by the image border - the
# camera on link_1 only turns with J1 and cannot look lower: "截断边按箱型补全"): a carton whose mask reaches the
# image border is not rejected BOX_ENVELOPE_CLIPPED_BY_IMAGE; its clipped edges are missing boundaries completed at the
# matched carton type (needs missing_boundary_policy DEFAULT_SIZE with carton_types). Absent / DISABLED = unchanged.
IMAGE_BORDER_MODE='CLIPPED_EDGE_AT_CARTON_TYPE'
# Its option ``partly_seen_carton`` (field job aa31c423 round 3, 2026-12-23; user: "箱体看不全是常态，算法要能从已有的测定去
# 匹配已知的箱型", the lower cartons are 210 x 138 x 113 mm): the top faces were whole, only the fronts below them ran out of
# the image (35 / 67 / 95 mm of 113 seen). The border returns of the front lie at the top's front edge, so the top's length
# counted as cut, was ignored, and the tie took the 168 mm high type; and the release height used the seen part as the bottom.
# With the option (1) only returns on the measured face itself, along at least half of an edge, call that edge cut; (2) a
# top face whose two whole spans match one type height gives the height when the side is seen shorter than that height by
# more than the type tolerance, whatever hides it (image border or a carton in front). Absent = unchanged.
PARTLY_SEEN_MODE='WHOLE_TOP_FACE_GIVES_THE_TYPE_HEIGHT'


# carton_types.own_surface_growth (field jobs 4d0a8b0f round 8, 8cca53b0 round 6, 2026-12-23): the own-surface growth follows
# depth-connected returns. The front of the carton below (or the top of the one beside) is coplanar, so the growth ran over the
# seam: in 158 field frames the bottom moved out 154 times, 135 times by more than 10 mm, for every type. The samples just
# excluded as "beyond the robust far end, another surface" were taken back in. Later support / neighbour planes usually cut it
# back; where they did not, the release gap was gone and the carton was refused before any search. With the option and both
# face spans matched to a type, a surface that runs on past the longest matching edge (+ the type tolerance + the pad) is not
# this carton's alone: on that side the bound is the type's (+ pad), never less than the measured or directly seen edge. A
# surface that ends within the type still grows the bound. No type, or a span cut by the image: unchanged.
GROWTH_MODE='WITHIN_THE_MATCHED_TYPES'


def growth_edges(missing,record):
    """The longest edge per box axis of the types that match both face spans, or None (growth not limited)."""
    if ((missing or {}).get('carton_types') or {}).get('own_surface_growth')!=GROWTH_MODE:return None
    if len((record or {}).get('matched_face_axes') or [])<2:return None
    rows=[r['extents'] for r in record['candidates'] if len(r['matched_axes'])==2]
    return [max(float(e[a]) for e in rows) for a in range(3)]


def image_border_policy(geometry=None):
    value=(geometry or {}).get('image_border_policy')
    if value is None or (isinstance(value,dict) and value.get('mode')=='DISABLED'):return None
    if (not isinstance(value,dict) or value.get('mode')!=IMAGE_BORDER_MODE or set(value)-{'mode','basis','partly_seen_carton'}
            or value.get('partly_seen_carton',PARTLY_SEEN_MODE)!=PARTLY_SEEN_MODE
            or not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('IMAGE_BORDER_POLICY_INVALID: {mode: '+IMAGE_BORDER_MODE+', basis, partly_seen_carton (optional): '+PARTLY_SEEN_MODE+'}')
    if not (missing_boundary_policy(geometry) or {}).get('carton_types'):
        raise ValueError('IMAGE_BORDER_POLICY_NEEDS_MISSING_BOUNDARY_CARTON_TYPES')
    return dict(value)


# side_beyond_type_thickness_policy (user 2026-12-08 on frame d3568bd4: det 3 and 7 "其实是两个同尺寸的箱子沿x轴并排放，
# 把两个箱子识别为了一个"): with the span face match, a side measured deeper than the type matched by both face spans
# continues into the carton behind; it is cut at the type thickness + 5 mm (geometry._side_within_type_thickness).
SIDE_CUT_MODE='CARTON_BEHIND_BEYOND_THE_TYPE_THICKNESS'
# Its option ``clipped_by_image`` (user 2026-12-23, job 5d3df01b round 4: two 233 x 133 x 168 mm cartons were measured 205 and
# 230 mm high, their fronts coplanar with the carton below and the mask running over the seam to the image bottom): the same
# cut also for a mask that reaches the image border. Absent = such a mask is not cut (unchanged).
SIDE_CUT_CLIPPED='CUT_AT_THE_TYPE_THICKNESS_TOO'


def side_cut_policy(geometry=None):
    value=(geometry or {}).get('side_beyond_type_thickness_policy')
    if value is None or (isinstance(value,dict) and value.get('mode')=='DISABLED'):return None
    if (not isinstance(value,dict) or value.get('mode')!=SIDE_CUT_MODE or set(value)-{'mode','basis','clipped_by_image'}
            or value.get('clipped_by_image',SIDE_CUT_CLIPPED)!=SIDE_CUT_CLIPPED
            or not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('SIDE_BEYOND_TYPE_THICKNESS_POLICY_INVALID: {mode: '+SIDE_CUT_MODE+', basis, clipped_by_image (optional): '+SIDE_CUT_CLIPPED+'}')
    types=(missing_boundary_policy(geometry) or {}).get('carton_types') or {}
    if types.get('face_match')!='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION':
        raise ValueError('SIDE_BEYOND_TYPE_THICKNESS_POLICY_NEEDS_SPAN_FACE_MATCH')
    return dict(value)


def beyond_adjacent_faces(world,face_samples,valid,models,residual):
    """Pixels on the far side of an accepted adjacent face's plane (models[1:], world frame), seen from the
    face samples (the median side is the carton's), beyond max(ADJACENT_EDGE_BAND_M, 3 x residual)."""
    from .geometry import ADJACENT_EDGE_BAND_M
    tol=max(ADJACENT_EDGE_BAND_M,3*float(residual));beyond=np.zeros(valid.shape,bool)
    for plane in models[1:]:
        with np.errstate(invalid='ignore'):
            s=(world-np.asarray(plane['center_m'],float))@np.asarray(plane['normal'],float)
        inside=s[face_samples]
        if not len(inside):continue
        sign=1. if float(np.median(inside))>=0 else -1.
        with np.errstate(invalid='ignore'):beyond|=valid&(s*sign<-tol)
    return beyond,tol


def carton_types_policy(value,size_m,geometry):
    """missing_boundary_policy.carton_types {types: [{name, size_m}, ...], face_match?, basis}; absent -> None.
    At least two types, unique names, the first type's size equal to size_m. face_match (absent =
    EVIDENCED_EDGES): see checked_type_extents."""
    if value is None:return None
    if (not isinstance(value,dict) or set(value)-{'types','basis','face_match','support_bound_match','own_surface_growth'} or not isinstance(value.get('basis'),str)
            or not value['basis'].strip() or not isinstance(value.get('types'),list) or len(value['types'])<2
            or value.get('face_match','EVIDENCED_EDGES') not in FACE_MATCH_MODES):
        raise ValueError('MISSING_BOUNDARY_CARTON_TYPES_INVALID: {types: [{name, size_m}, ...] (at least two), '
                         'face_match: EVIDENCED_EDGES | SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION, basis}')
    support=value.get('support_bound_match')
    if support is not None and (not isinstance(support,dict) or set(support)!={'mode','basis'}
            or support['mode'] not in ('DISABLED',SUPPORT_BOUND_MODE) or not str(support['basis']).strip()):
        raise ValueError('CARTON_TYPES_SUPPORT_BOUND_MATCH_INVALID: {mode: DISABLED | '+SUPPORT_BOUND_MODE+', basis}')
    if support is not None and support['mode']=='DISABLED':support=None
    if support is not None and value.get('face_match')!='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION':
        raise ValueError('CARTON_TYPES_SUPPORT_BOUND_MATCH_NEEDS_SPAN_FACE_MATCH')
    types=[];names=set()
    for t in value['types']:
        if (not isinstance(t,dict) or set(t)!={'name','size_m'} or not isinstance(t['name'],str) or not t['name'].strip()
                or t['name'] in names or not _valid_size(t['size_m'],geometry)):
            raise ValueError('MISSING_BOUNDARY_CARTON_TYPE_INVALID: unique name, size_m [length, width, height] '
                             'within max_carton_extent_m')
        names.add(t['name']);types.append(dict(name=t['name'],size_m=[float(v) for v in t['size_m']]))
    if types[0]['size_m']!=[float(v) for v in size_m]:
        raise ValueError('MISSING_BOUNDARY_CARTON_TYPES_FIRST_MUST_BE_SIZE_M')
    growth=value.get('own_surface_growth')
    if growth is not None and (growth!=GROWTH_MODE or value.get('face_match')!='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION'):
        raise ValueError('CARTON_TYPES_OWN_SURFACE_GROWTH_INVALID: '+GROWTH_MODE+', needs face_match SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION')
    out=dict(types=types,basis=value['basis'],tie_m=TYPE_TIE_M,face_match=value.get('face_match','EVIDENCED_EDGES'))
    if growth is not None:out['own_surface_growth']=growth
    if support is not None:out['support_bound_match']=dict(support)
    return out


def _pick_type(rows,types):
    """(chosen row, tied rows) of span_matched_extents: most matched spans, smallest error, a tie takes the largest type."""
    most=max(len(r['matched_axes']) for r in rows)
    best=min(r['error_m'] for r in rows if len(r['matched_axes'])==most)
    tied=[r for r in rows if len(r['matched_axes'])==most and r['error_m']<=best+TYPE_TIE_M+1e-12]
    return max(tied,key=lambda r:(float(np.prod(types[r['index']]['size_m'])),r['extents'][2],r['order'][2]==2,
                                  -r['index'],-rows.index(r))),tied


# carton_types.support_bound_match (user 2026-12-22 "先只改箱型识别", field job e6d6f041: a 168 x 132 x 107 mm carton lying on
# its support tied with LARGE_233 standing 233 mm high, the tie took the largest type and the clearance check put its bottom
# into the belt). The own measured thickness stays a lower bound and excludes nothing: large cartons are often seen thin.
# What excludes a type is the surface the carton stands on. Absent / DISABLED = unchanged.
SUPPORT_BOUND_MODE='EXCLUDE_TYPES_ABOVE_THE_SUPPORT_BOUND'


def support_reach_toward_camera(box,lower_masks,world_points,valid,camera_position):
    """How far (m) the supporting instances reach past the box's camera-facing sides, in the height band of the support
    plane and over the box's own width; None without a return. The support plane is accepted from returns within a 3 mm pad
    of the box's footprint, so a carton touching the box in front gives one too while it hides the box's lower part."""
    from .site_scene import SUPPORT_BELOW_M
    m=box.get('measured_box') or box;T=np.asarray(m['pose'],float);half=np.asarray(m['size_m'],float)/2
    R=T[:3,:3];axis=int(np.argmax(abs(R[2])));side=-int(np.sign(R[2,axis]))
    interval=next((i for i in box['uncertainty']['intervals'] if (i['axis'],i['side'])==(axis,side)),None)
    if interval is None or not lower_masks:return None
    seen=np.zeros(valid.shape,bool)
    for lower in lower_masks:seen|=np.asarray(lower,bool)
    local=(world_points[seen&valid]-T[:3,3])@R;camera=R.T@(np.asarray(camera_position,float)-T[:3,3])
    local=local[abs(local[:,axis]-float(interval['outer_m']))<=SUPPORT_BELOW_M]
    planar=[a for a in range(3) if a!=axis];reach=[]
    for a in planar:
        if abs(camera[a])<=half[a]:continue
        other=[b for b in planar if b!=a][0];strip=local[abs(local[:,other])<=half[other]]
        if len(strip):reach.append(float((np.sign(camera[a])*strip[:,a]).max()-half[a]))
    return max(reach) if reach else None


def match_type_to_support(box,geometry,support_reach_m):
    """Re-pick the carton type in place when the picked one is taller than the carton can be: one side of an axis ends at the
    support plane, the opposite side is a direct depth boundary, and the type's edge on that axis exceeds that span by more
    than the tolerance. The new type must match both face spans and lie inside the unchanged envelope on every axis, else the
    first pick stays. It also stays when the support reaches toward the camera as far as a carton would (support_reach_m, see
    support_reach_toward_camera; the smallest type edge less the tolerance) or that is unknown: it may then stand in front and
    hide the lower part of a taller carton. Only the type record changes, never the pose, the size or a bound. Returns the
    record or None."""
    policy=missing_boundary_policy(geometry) or {};carton=policy.get('carton_types') or {}
    u=box.get('uncertainty') or {};check=u.get('thickness_check') or {}
    if (carton.get('support_bound_match') is None or check.get('result')!='SPAN_MATCHED_TYPE' or
            u.get('kind')!='MEASURED_BOUNDARY_INTERVALS' or not check.get('candidates')):return None
    tol=float(check['tolerance_m']);sides={(i['axis'],i['side']):i for i in u['intervals']};limits={}
    for a in range(3):
        if a==2 and check.get('measured_thickness_m') is None:continue      # a lone face: no measured edge toward the support
        pair=[sides.get((a,-1)),sides.get((a,1))]
        if None in pair:continue
        for support,other in (pair,pair[::-1]):
            if support['method']=='CONFIRMED_STACK_SUPPORT_PLANE' and other['method']=='DIRECT_DEPTH_BOUNDARY':
                limits[a]=abs(float(pair[1]['outer_m'])-float(pair[0]['outer_m']))
    excess=lambda extents:[a for a,span in limits.items() if extents[a]>span+tol+1e-12]
    if not excess(check['axis_extents_m']):return None
    envelope=np.asarray(u['upper_m'],float)-np.asarray(u['lower_m'],float)
    reach_limit=min(min(t['size_m']) for t in carton['types'])-tol
    record=dict(carton['support_bound_match'],support_reach_m=support_reach_m,support_reach_limit_m=reach_limit,axis_span_limits_m={str(a):v for a,v in limits.items()},tolerance_m=tol,
                previous=dict(carton_type=check['carton_type'],size_index_per_axis=check['size_index_per_axis'],
                              axis_extents_m=check['axis_extents_m']))
    if support_reach_m is None or support_reach_m>=reach_limit:
        record.update(result='PREVIOUS_TYPE_KEPT',reason='THE_SUPPORT_MAY_STAND_IN_FRONT_AND_HIDE_THE_LOWER_PART')
        check['support_bound_match']=record;return record
    rows=[r for r in check['candidates'] if not excess(r['extents'])]
    pick,tied=_pick_type(rows,carton['types']) if rows else (None,[])
    if pick is None or len(pick['matched_axes'])<2 or np.any(np.asarray(pick['extents'],float)>envelope+1e-9):
        record.update(result='PREVIOUS_TYPE_KEPT',reason='NO_OTHER_TYPE_MATCHES_BOTH_SPANS_INSIDE_THE_ENVELOPE')
        check['support_bound_match']=record;return record
    k=pick['index'];t=carton['types'][k]
    check.update(size_index_per_axis=list(pick['order']),axis_extents_m=list(pick['extents']),thickness_m=pick['extents'][2],
                 matched_face_axes=list(pick['matched_axes']),
                 carton_type=dict(index=k,name=t['name'],size_m=list(t['size_m']),selection='SUPPORT_BOUND_EXCLUDED_TALLER_TYPES',
                                  tie_m=TYPE_TIE_M,tied=sorted({r['name'] for r in tied},key=[x['name'] for x in carton['types']].index)))
    record['result']='TYPE_CHANGED';check['support_bound_match']=record
    return record


def span_matched_extents(policy,span,evidenced,measured_thickness,truncated=(False,False)):
    """face_match SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION (carton_types only; pending the user's decision on the
    field frames of 2026-12-08, where no face edge of any carton had a direct depth boundary and the lower row
    showed its 113 mm high face): a face span within the tolerance of a type edge counts as that edge, in any
    orientation (the remaining edge is the thickness). Per (type, orientation): consistent as in
    checked_axis_extents (evidenced spans within the tolerance, other spans at most the edge plus the tolerance,
    the own measured thickness at most the thickness plus the tolerance); ranked by the number of matched face
    spans (more first), then their summed error; within TYPE_TIE_M of the best: the largest type, then the
    largest thickness, then the configured facing (thickness = height), then the configured order. A face span
    matching no edge stays a lower bound. None consistent: CARTON_SIZE_MISMATCH."""
    import itertools
    tol=float(policy['thickness_check']['tolerance_m']);s=[float(v) for v in span]
    types=policy['carton_types']['types'];rows=[]
    for k,t in enumerate(types):
        size=t['size_m']
        for o in itertools.permutations(range(3)):
            ext=[size[i] for i in o]
            if any(evidenced[a] and abs(s[a]-ext[a])>tol+1e-12 for a in (0,1)):continue
            if any(not evidenced[a] and ext[a]<s[a]-tol-1e-12 for a in (0,1)):continue
            # a span cut by the image border (image_border_policy) is a lower bound only, never a matched edge
            matched=[a for a in (0,1) if abs(s[a]-ext[a])<=tol+1e-12 and not truncated[a]]
            rows.append(dict(index=k,name=t['name'],order=list(o),extents=ext,matched_axes=matched,
                             error_m=float(sum(abs(s[a]-ext[a]) for a in matched)),
                             thickness_consistent=measured_thickness is None or ext[2]>=float(measured_thickness)-tol-1e-12))
    record=dict(mode=THICKNESS_CHECK_MODE,face_match='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION',tolerance_m=tol,face_spans_m=s[:2],
                face_edges_evidenced=[bool(e) for e in evidenced],
                measured_thickness_m=None if measured_thickness is None else float(measured_thickness))
    # The own measured thickness is a lower bound, except against a face whose two spans both match one type's edges:
    # a side face seen continuing into the coplanar side of the carton behind (field frame d3568bd4 det 3: the top
    # measured 130 mm deep on a 140 x 213 face of the 113 mm deep large type) does not overrule that face. The
    # envelope still grows over every own return (own-surface extension), so it is never shallower than observed.
    consistent=[r for r in rows if r['thickness_consistent']]
    if not consistent:
        consistent=[r for r in rows if len(r['matched_axes'])==2]
        if consistent:record['measured_thickness_conflict']=dict(rule='BOTH_FACE_SPANS_MATCH_A_TYPE_THICKNESS_LOWER_BOUND_NOT_DECIDING',
                                                                   measured_thickness_m=float(measured_thickness))
    rows=consistent
    if not rows:
        return None,None,dict(record,result='CARTON_SIZE_MISMATCH',reason='NO_CARTON_TYPE_MATCHES')
    pick,tied=_pick_type(rows,types)
    k=pick['index'];t=types[k]
    record.update(result='SPAN_MATCHED_TYPE',size_index_per_axis=pick['order'],axis_extents_m=pick['extents'],
                  thickness_m=pick['extents'][2],matched_face_axes=pick['matched_axes'],
                  carton_type=dict(index=k,name=t['name'],size_m=list(t['size_m']),
                                   selection='SPAN_MATCHED' if len({r['index'] for r in tied})==1 else 'TIE_TAKES_THE_LARGEST_CARTON_TYPE',
                                   tie_m=TYPE_TIE_M,tied=sorted({r['name'] for r in tied},key=[x['name'] for x in types].index)),
                  candidates=rows)
    return pick['extents'],pick['order'],record


IMAGE_BORDER_PX=2
IMAGE_BORDER_EDGE_M=.015


IMAGE_BORDER_FACE_BAND_M=.006


def face_edges_cut(pts,half):
    """partly_seen_carton: per face axis, whether the image border cuts that edge. ``pts``: the face's own returns next to the border
    (face frame), ``half``: the measured half spans. A cut edge has them along at least half of its length; at a mere corner
    the rest of the edge is seen and gives the span."""
    out=[]
    for a in (0,1):
        b=1-a;cut=False
        for sign in (-1,1):
            at=pts[sign*pts[:,a]>=half[a]-IMAGE_BORDER_EDGE_M] if len(pts) else pts
            cut|=bool(len(at)) and float(np.ptp(at[:,b]))>=half[b]
        out.append(bool(cut))
    return out


def type_height(missing,size2,thickness,cut):
    """(type height, record) below a whole top face, or (None, record): both face spans must match, every type they match must
    have the same height, and the seen side must be shorter than it by more than the type tolerance."""
    record=dict(mode=PARTLY_SEEN_MODE,seen_thickness_m=float(thickness),face_edges_cut=list(cut))
    if any(cut):return None,dict(record,result='FACE_CUT_BY_THE_IMAGE')
    extents,_,rec=checked_type_extents(missing,[float(size2[0]),float(size2[1]),float(thickness)],[False,False],float(thickness))
    if extents is None or len(rec.get('matched_face_axes') or [])<2:return None,dict(record,result='FACE_MATCHES_NO_TYPE')
    # Every type matching both spans counts, not only the closest: a 168 x 131 mm top fits SMALL_175 lying (113 high) and
    # LARGE_233_168 standing (233 high), and 107 mm of side was the whole side of the former.
    tol=missing['thickness_check']['tolerance_m']
    depths=sorted({round(r['extents'][2],4) for r in rec['candidates'] if len(r['matched_axes'])==2})
    record.update(carton_type=rec['carton_type']['name'],type_thicknesses_m=depths)
    if any(abs(thickness-d)<=tol for d in depths) or thickness>max(depths):return None,dict(record,result='SEEN_TO_THE_TYPE_THICKNESS')
    if len(depths)>1:return None,dict(record,result='MATCHING_TYPES_DIFFER_IN_THICKNESS')
    return float(extents[2]),dict(record,result='THICKNESS_FROM_CARTON_TYPE')


def image_border_axes(box,local,mask,valid,measured_hi):
    """image_border_policy: [axis 0, axis 1] of the measured face cut by the image border - at least half of the own-mask
    returns within IMAGE_BORDER_PX + 3 px of the border lie within IMAGE_BORDER_EDGE_M of that axis's measured edge. Such a span is
    only a lower bound and never matches a type edge. [False, False] without an image-border record."""
    if not ((box.get('quality') or {}).get('image_border')):return [False,False]
    m=np.asarray(mask,bool);h,w=m.shape;k=IMAGE_BORDER_PX+3
    near=np.zeros(m.shape,bool);near[:k]=near[-k:]=True;near[:,:k]=near[:,-k:]=True
    pts=local[m&near&valid]
    if not len(pts):return [False,False]
    # the cut edge: most border returns lie at that axis's measured edge (the other axis only at the corners)
    cut=[bool(np.mean(abs(pts[:,a])>=float(measured_hi[a])-IMAGE_BORDER_EDGE_M)>=.5) for a in (0,1)]
    if any(cut) and (box['quality']['image_border'].get('policy') or {}).get('partly_seen_carton'):
        half=np.asarray(measured_hi,float)  # only takes back a flag that came from another face's returns
        own=face_edges_cut(local[m&near&valid&(abs(local[...,2]-half[2])<=IMAGE_BORDER_FACE_BAND_M)],half)
        cut=[c and o for c,o in zip(cut,own)]
    return cut


def checked_type_extents(policy,span,evidenced,measured_thickness,truncated=(False,False)):
    """checked_axis_extents over every carton type of the policy (one type: unchanged).
    Returns (extents or None, order or None, record); with carton_types the record names the chosen
    type (carton_type {index, name, size_m, selection}) and every type's result (carton_types)."""
    tol=policy['thickness_check']['tolerance_m'];facing=policy.get('facing')
    types=(policy.get('carton_types') or {}).get('types')
    if not types:return checked_axis_extents(policy['size_m'],span,evidenced,measured_thickness,facing,tol)
    if policy['carton_types'].get('face_match')=='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION':
        return span_matched_extents(policy,span,evidenced,measured_thickness,truncated)
    rows=[]
    for k,t in enumerate(types):
        extents,order,record=checked_axis_extents(t['size_m'],span,evidenced,measured_thickness,facing,tol)
        cost=None if extents is None else float(sum(abs(float(span[a])-extents[a]) for a in (0,1) if evidenced[a]))
        rows.append((k,t,extents,order,record,cost))
    summary=[dict(index=k,name=t['name'],size_m=list(t['size_m']),result=record['result'],evidenced_edge_error_m=cost,
                  **({'reason':record['reason']} if 'reason' in record else {})) for k,t,_,_,record,cost in rows]
    fitting=[r for r in rows if r[2] is not None]
    if not fitting:
        record=dict(rows[0][4],result='CARTON_SIZE_MISMATCH',reason='NO_CARTON_TYPE_MATCHES',carton_types=summary)
        return None,None,record
    best=min(r[5] for r in fitting)
    tied=[r for r in fitting if r[5]<=best+TYPE_TIE_M+1e-12]
    k,t,extents,order,record,cost=max(tied,key=lambda r:(float(np.prod(r[2])),-r[0]))
    selection='EVIDENCED_FACE_EDGES_CLOSEST' if len(tied)==1 else 'TIE_TAKES_THE_LARGEST_CARTON_TYPE'
    record=dict(record,carton_type=dict(index=k,name=t['name'],size_m=list(t['size_m']),selection=selection,
                                        tie_m=TYPE_TIE_M,tied=[r[1]['name'] for r in tied]),carton_types=summary)
    return extents,order,record


# thickness_check (task file claude_code_task_20261207_support_front_pull.md section 3, the answer to the
# user's question 2026-12-07 "'沿拉出方向的厚度 + 6 cm'，如果厚度测得不准，要怎么办？"): the thickness is
# not measured but follows from the carton type matched by the visible face. Optional inside
# missing_boundary_policy, absent = unchanged.
THICKNESS_CHECK_MODE='GROW_TO_TYPE_EDGE'
THICKNESS_MIDWAY_M=.005           # task file 3.5: |span - midpoint of two type edges| < 5 mm takes the larger


def thickness_check_policy(value):
    """missing_boundary_policy.thickness_check {mode: GROW_TO_TYPE_EDGE, tolerance_m, basis}; absent -> None."""
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode')!=THICKNESS_CHECK_MODE or set(value)-{'mode','tolerance_m','basis'}
            or not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('MISSING_BOUNDARY_THICKNESS_CHECK_INVALID: {mode: '+THICKNESS_CHECK_MODE+', tolerance_m, basis}')
    tol=value.get('tolerance_m')
    if type(tol) not in (int,float) or not np.isfinite(tol) or not 0.<float(tol)<=.03:
        raise ValueError('MISSING_BOUNDARY_THICKNESS_CHECK_TOLERANCE_INVALID: 0 < tolerance_m <= 0.03 m')
    return dict(mode=THICKNESS_CHECK_MODE,tolerance_m=float(tol),basis=value['basis'])


def checked_axis_extents(size_m,span,evidenced,measured_thickness,facing,tolerance):
    """The per-axis carton-type dimensions under thickness_check (task file section 3).

    ``span``: the measured box's extents (axes 0, 1 the visible face, axis 2 its normal);
    ``evidenced[a]`` (a = 0, 1): both edges of that face axis have a direct depth boundary, so the span
    measures the edge; otherwise the span is only a lower bound. ``measured_thickness``: the carton's
    own measured extent along the face normal (None for a lone face), a lower bound.
    An assignment (permutation of size_m onto the axes) is consistent when every evidenced face span
    lies within ``tolerance`` of its dimension, every other face span is at most its dimension plus
    the tolerance and the measured thickness at most the thickness plus the tolerance.
      1. LENGTH_WIDTH_FACE_TOWARD_ROBOT: the default (thickness = size_m[2]) when consistent.
      2. Otherwise (the own thickness or the face spans contradict it) the consistent assignment with
         the largest thickness: THICKNESS_GREW_TO_TYPE_EDGE. CLOSEST_SPANS facing: any consistent one.
      3. An evidenced face span within the tolerance of no dimension, or no consistent assignment:
         CARTON_SIZE_MISMATCH (the caller falls back to the maximum extent).
    Order inside the pool: (when grown: larger thickness), evidenced spans closest (a span within
    5 mm of the midpoint of two dimensions within the tolerance counts as equally close to both),
    larger dimensions on the unevidenced axes (task 3.4: the span is a lower bound, take the largest
    consistent edge), larger thickness (task 3.5), the unchanged CLOSEST_SPANS score, the configured order.
    Returns (extents or None, order or None, record)."""
    import itertools
    size=[float(v) for v in size_m];s=[float(v) for v in span];tol=float(tolerance)
    record=dict(mode=THICKNESS_CHECK_MODE,tolerance_m=tol,face_spans_m=s[:2],face_edges_evidenced=[bool(e) for e in evidenced],
                measured_thickness_m=None if measured_thickness is None else float(measured_thickness),facing=facing or 'CLOSEST_SPANS')
    for a in (0,1):
        if evidenced[a] and min(abs(s[a]-d) for d in size)>tol+1e-12:
            return None,None,dict(record,result='CARTON_SIZE_MISMATCH',axis=a,
                                  reason='EVIDENCED_FACE_EDGE_MATCHES_NO_CARTON_TYPE_EDGE')
    def consistent(o):
        for a in (0,1):
            d=size[o[a]]
            if evidenced[a] and abs(s[a]-d)>tol+1e-12:return False
            if not evidenced[a] and d<s[a]-tol-1e-12:return False
        return measured_thickness is None or size[o[2]]>=float(measured_thickness)-tol-1e-12
    orders=list(itertools.permutations(range(3)))
    pool=[o for o in orders if consistent(o)]
    if not pool:return None,None,dict(record,result='CARTON_SIZE_MISMATCH',reason='NO_CONSISTENT_CARTON_TYPE_ASSIGNMENT')
    default=[o for o in pool if o[2]==2] if facing==LENGTH_WIDTH_FACING else []
    grew=facing==LENGTH_WIDTH_FACING and not default
    if default:pool=default
    def cost(a,d):
        c=abs(s[a]-d)
        for other in size:
            if other!=d and abs(s[a]-other)<=tol+1e-12 and abs(s[a]-(d+other)/2)<THICKNESS_MIDWAY_M:c=min(c,abs(s[a]-other))
        return c
    def key(o):
        evid=sum(cost(a,size[o[a]]) for a in (0,1) if evidenced[a])
        free=sum(size[o[a]] for a in (0,1) if not evidenced[a])
        closest=abs(s[0]-size[o[0]])+abs(s[1]-size[o[1]])
        return (-size[o[2]] if grew else 0.,round(evid,12),-round(free,12),-size[o[2]],round(closest,12),orders.index(o))
    best=min(pool,key=key)
    extents=[size[k] for k in best]
    result=('THICKNESS_GREW_TO_TYPE_EDGE' if grew else 'DEFAULT_ASSIGNMENT' if facing==LENGTH_WIDTH_FACING else 'CLOSEST_CONSISTENT_ASSIGNMENT')
    record.update(result=result,size_index_per_axis=list(best),axis_extents_m=extents,thickness_m=extents[2],
                  consistent_assignments=[list(o) for o in pool])
    if grew:record['reason']=('OWN_MEASURED_THICKNESS_ABOVE_DEFAULT_PLUS_TOLERANCE' if measured_thickness is not None and
                              float(measured_thickness)>size[2]+tol else 'FACE_SPANS_MATCH_ANOTHER_ORIENTATION')
    return extents,list(best),record


def default_axis_extents(size_m,span,facing=None):
    """Default dimension per measured-box axis. LENGTH_WIDTH_FACE_TOWARD_ROBOT: axis 2 (the face
    normal, the thickness) is size_m[2] (the height); axes 0 and 1 take length and width in the
    order closest to their measured spans. CLOSEST_SPANS (absent facing): axes 0 and 1 take the
    two default dimensions closest to their measured spans (least total |span - default|, ties in
    the configured order), axis 2 the remaining one."""
    import itertools
    best=None
    orders=[o for o in itertools.permutations(range(3)) if facing!=LENGTH_WIDTH_FACING or o[2]==2]
    for order in orders:
        score=abs(float(span[0])-size_m[order[0]])+abs(float(span[1])-size_m[order[1]])
        if best is None or score<best[0]-1e-12:best=(score,order)
    return [float(size_m[k]) for k in best[1]],list(best[1])


def single_face_policy(geometry=None):
    """User decision 2026-11-23: a carton whose only accepted plane is its
    front face is not rejected; its unobserved thickness is bounded by the
    configured maximum carton extent (free-space witnesses only tighten it)."""
    value=(geometry or {}).get('single_face_depth_policy')
    if value is None or (isinstance(value,dict) and value.get('mode')=='DISABLED'):return None
    if (not isinstance(value,dict) or value.get('mode')!='BOUND_BY_MAX_CARTON_EXTENT' or
        not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('SINGLE_FACE_DEPTH_POLICY_INVALID')
    # Optional (user decision 2026-11-25, "改成按单面处理"): thin_second_plane=
    # AS_SINGLE_FACE - a second visible plane whose connected thickness is
    # below the resolvable bound (field 1b7de01d: a 2.3 mm top-edge sliver) is
    # not a measured side: the carton is handled as a lone face instead of
    # BOX_THICKNESS_UNRESOLVED. Absent or REJECT keeps the rejection.
    if set(value)-{'mode','basis','thin_second_plane','thin_second_plane_basis'}:
        raise ValueError('SINGLE_FACE_DEPTH_POLICY_INVALID')
    thin=value.get('thin_second_plane','REJECT')
    if thin not in ('REJECT','AS_SINGLE_FACE') or (thin=='AS_SINGLE_FACE' and not str(value.get('thin_second_plane_basis','')).strip()):
        raise ValueError('SINGLE_FACE_DEPTH_POLICY_THIN_SECOND_PLANE_INVALID')
    return dict(value)


def continuation_policy(geometry=None):
    """User decision 2026-11-23: a front face continuing coplanar past its
    mask (too little RGB edge) is not rejected; those edges stay missing."""
    value=(geometry or {}).get('coplanar_continuation_policy')
    if value is None or (isinstance(value,dict) and value.get('mode')=='DISABLED'):return None
    if (not isinstance(value,dict) or value.get('mode')!='EXTEND_ENVELOPE_TO_NEXT_BOUNDARY' or
        not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('COPLANAR_CONTINUATION_POLICY_INVALID')
    return dict(value)


# Same 3x3 depth-jump test as site_scene.FLYING_DEPTH_JUMP_M.
OWN_SURFACE_DEPTH_JUMP_M = .012
OWN_SURFACE_BASIS = ('USER_CONFIRMATION_2026_11_20_OWN_MASK_RETURNS_DEPTH_CONNECTED_TO_THE_MEASURED_FACES_'
                     'ARE_THE_CARTON_ITSELF')


def depth_jump(z,valid):
    zz=np.where(valid,z,0.).astype(np.float32);square=np.ones((3,3),np.uint8)
    return (cv2.dilate(zz,square)-cv2.erode(zz,square))>OWN_SURFACE_DEPTH_JUMP_M


def own_connected_surface(region,seed):
    """Pixels of ``region`` (own mask, valid, no depth jump) 4-connected to ``seed``.

    A mask that bleeds onto the background or an occluder is separated from the
    carton by a depth jump; returns depth-continuous with the measured faces
    (a bulging or skewed side, the user confirmed 2026-11-20) are the carton.
    """
    region=np.asarray(region,bool)
    _,labels=cv2.connectedComponents(region.astype(np.uint8),connectivity=4)
    ids=np.unique(labels[region&np.asarray(seed,bool)]);ids=ids[ids!=0]
    return region&np.isin(labels,ids)


def measured_geometry(box):
    """Ownership/display/mass estimate; never use this to reduce collision size."""
    return box.get('measured_box',box)


def payload_mass_properties(box,mass):
    measured=measured_geometry(box);size=np.asarray(measured['size_m'])
    relative=np.linalg.inv(box['pose'])@np.asarray(measured['pose'])
    inertia=mass/12*np.diag([size[1]**2+size[2]**2,size[0]**2+size[2]**2,size[0]**2+size[1]**2])
    return dict(mass_kg=mass,com_box_m=relative[:3,3].tolist(),
        inertia_box_kg_m2=(relative[:3,:3]@inertia@relative[:3,:3].T).tolist(),
        inertia_reference='ABOUT_ESTIMATED_COM_IN_COLLISION_ENVELOPE_AXES',
        geometry_source='MEASURED_BOX' if box.get('measured_box') else 'CONSERVATIVE_ENVELOPE_NO_MEASURED_BOX',
        basis='USER_CONFIGURED_MASS_UNIFORM_CUBOID_INERTIA_ESTIMATE_NOT_MEASURED_MASS_DISTRIBUTION')


# Height uncertainty of a fitted face plane for free-ray witnesses: the 2 mm
# plane residual plus the 3 mm depth-noise allowance (both existing values).
# Checked 2026-11-24 against the user's ruler measurement (carton 174 x 133 x
# 110 mm): without it 4 of 6 field frames left the true back 5-23 mm outside
# the envelope; with 5 mm every frame contains it (closest margin 14 mm).
FREE_PLANE_INWARD_M=.005


def plane_free_witnesses(points,camera_pose,face_axis,face_position,measured_lo,measured_hi,pad):
    """Bound a measured cuboid face's in-plane extents by sensor-free rays.

    ``face_axis``/``face_position`` name a visible face of the carton in the
    measured box frame (front, side or top). A cuboid containing the observed
    rectangle spans each observed coordinate interval on that face. If a ray
    crosses the face plane at a point inside the span of one in-plane axis and
    the sensor returned clearly farther depth, the carton is not at that point
    (a solid there would have returned it), so it cannot extend that far along
    the other in-plane axis. Foreground, absent and off-image returns give no
    witness. The existing RGB-D free-space margin and pixel guard apply.
    """
    from .visibility_geometry import FREE_MARGIN_M,PIXEL_GUARD
    p=np.asarray(points,float);R=camera_pose[:3,:3];normal=R[:,face_axis]
    # The fitted face plane is not the carton's surface everywhere: a top or
    # side seen at a grazing angle (camera ~6 cm above a carton top) turns a
    # few millimetres of sag, bulge or tape into tens of millimetres along the
    # face (field 90c7aaed: back bound 23 mm short of the true 133 mm depth).
    # A ray is a free witness only where it is free at the plane moved inward
    # by FREE_PLANE_INWARD_M, which lengthens grazing bounds; never shortens.
    inward=FREE_PLANE_INWARD_M if face_position>0 else -FREE_PLANE_INWARD_M
    face_position=face_position-inward
    on_face=camera_pose[:3,3]+normal*face_position
    if IMPLEMENTATION.get()=='NATIVE_LIBRARY':
        # box_recovery_implementation NATIVE_LIBRARY (round 4 task 2.2): the whole-image part in C++, bitwise identical.
        return _plane_free_witnesses_native(p,camera_pose,face_axis,face_position,on_face,normal,measured_lo,measured_hi,pad)
    valid=np.isfinite(p).all(-1)&(p[...,2]>.1)&(p[...,2]<3.)
    with np.errstate(divide='ignore',invalid='ignore'):
        denominator=(p@normal)/p[...,2]
        z=(on_face@normal)/denominator
        query=p*(z/p[...,2])[...,None]
        free=valid&(z>.1)&(abs(denominator)>1e-8)&(
            p[...,2]>z+FREE_MARGIN_M/abs(denominator)+FREE_MARGIN_M)
    free=cv2.erode(free.astype('uint8'),np.ones((2*PIXEL_GUARD+1,)*2,'uint8'),
        borderType=cv2.BORDER_CONSTANT,borderValue=0).astype(bool)
    query=np.where(np.isfinite(query).all(-1)[...,None],query,0.)
    local=(query-camera_pose[:3,3])@R;witnesses={}
    in_plane=[a for a in range(3) if a!=face_axis]
    for axis in in_plane:
        other=in_plane[0] if axis==in_plane[1] else in_plane[1]
        strip=(local[...,other]>measured_lo[other]+pad[other])&(
            local[...,other]<measured_hi[other]-pad[other])
        for sign in (-1,1):
            edge=measured_lo[axis] if sign<0 else measured_hi[axis]
            use=free&strip&((local[...,axis]<edge-pad[axis]) if sign<0 else
                           (local[...,axis]>edge+pad[axis]))
            if not use.any():continue
            values=local[use,axis];k=int(np.argmax(values) if sign<0 else np.argmin(values))
            y,x=map(int,np.argwhere(use)[k]);outer=float(values[k]+sign*pad[axis])
            witnesses[(axis,sign)]=dict(outer_m=outer,pixel_xy=[x,y],
                observed_depth_m=float(p[y,x,2]),plane_depth_m=float(z[y,x]),
                query_face_local_m=local[y,x].tolist(),face_axis=int(face_axis),
                face_position_m=float(face_position),witness_pixels=int(use.sum()),
                interior_other_axis_m=[float(measured_lo[other]+pad[other]),float(measured_hi[other]-pad[other])],
                free_margin_m=FREE_MARGIN_M,pixel_guard=PIXEL_GUARD,
                method='SENSOR_FREE_POINT_IN_OBSERVED_RECTANGLE_SPAN',
                mask_boundary_used_as_carton_edge=False)
    return witnesses


def _plane_free_witnesses_native(p,camera_pose,face_axis,face_position,on_face,normal,measured_lo,measured_hi,pad):
    """plane_free_witnesses' result from perception_native.free_witnesses (same queries, same order, same dicts)."""
    from .visibility_geometry import FREE_MARGIN_M,PIXEL_GUARD
    from .perception_native import free_witnesses
    R=camera_pose[:3,:3];in_plane=[a for a in range(3) if a!=face_axis];queries=[]
    for axis in in_plane:
        other=in_plane[0] if axis==in_plane[1] else in_plane[1]
        for sign in (-1,1):
            edge=measured_lo[axis] if sign<0 else measured_hi[axis]
            queries.append((axis,other,sign,measured_lo[other]+pad[other],measured_hi[other]-pad[other],
                            edge-pad[axis] if sign<0 else edge+pad[axis]))
    results=free_witnesses(p,normal,on_face@normal,FREE_MARGIN_M,PIXEL_GUARD,camera_pose[:3,3],R,queries)
    witnesses={}
    for (axis,other,sign,_,_,_),(count,found,y,x,value,z,local) in zip(queries,results):
        if not found:continue
        outer=float(value+sign*pad[axis])
        witnesses[(axis,sign)]=dict(outer_m=outer,pixel_xy=[x,y],
            observed_depth_m=float(p[y,x,2]),plane_depth_m=float(z),
            query_face_local_m=list(local),face_axis=int(face_axis),
            face_position_m=float(face_position),witness_pixels=int(count),
            interior_other_axis_m=[float(measured_lo[other]+pad[other]),float(measured_hi[other]-pad[other])],
            free_margin_m=FREE_MARGIN_M,pixel_guard=PIXEL_GUARD,
            method='SENSOR_FREE_POINT_IN_OBSERVED_RECTANGLE_SPAN',
            mask_boundary_used_as_carton_edge=False)
    return witnesses


def front_free_witnesses(points,camera_pose,measured_lo,measured_hi,pad):
    """The measured front face (+Z) case of plane_free_witnesses."""
    return plane_free_witnesses(points,camera_pose,2,measured_hi[2],measured_lo,measured_hi,pad)


def visible_face_witnesses(points,camera_pose,models,W,measured_lo,measured_hi,pad):
    """Tightest witness per boundary over every accepted visible plane."""
    out={}
    C=np.linalg.inv(np.asarray(W,float))
    for model in models or [None]:
        if model is None:axis,position=2,measured_hi[2]
        else:
            n=C[:3,:3]@np.asarray(model['normal']);c=transform(C,[model['center_m']])[0]
            axis=int(np.argmax(abs(camera_pose[:3,:3].T@n)))
            position=float((c-camera_pose[:3,3])@camera_pose[:3,axis])
            if axis==2:position=measured_hi[2]
        for key,w in plane_free_witnesses(points,camera_pose,axis,position,measured_lo,measured_hi,pad).items():
            if key not in out or (w['outer_m']-out[key]['outer_m'])*key[1]<0:out[key]=w
    return out


SUPPORT_TILT_LIMIT_RAD = float(np.deg2rad(5))  # same limit as observed_support_plane
# Direct boundary coverage. Calibrated by the synthetic mask-defect sweep in
# docs/evidence/<date>_geometry_robustness (values recorded there).
DIRECT_MIN_PIXELS = 10
DIRECT_MIN_SPAN_M = .015


def direct_coverage(local,candidates,axis,low,high,pad):
    """Strip rule for a direct depth boundary, as in front_free_witnesses.

    A witness pixel must lie inside the measured box on the coordinate running
    ALONG the edge (other coordinate minus pad); a pixel at the end of both
    other coordinates is a corner, which cannot certify an edge. The accepted
    pixels need a minimum count and a minimum span along the edge.
    """
    others=[o for o in range(3) if o!=axis]
    interior={o:(local[...,o]>low[o]+pad[o])&(local[...,o]<high[o]-pad[o]) for o in others}
    accepted=candidates&(interior[others[0]]|interior[others[1]])
    spans={}
    for o in others:
        values=local[accepted&interior[o],o]
        spans[o]=float(np.ptp(values)) if len(values) else 0.
    count=int(accepted.sum());span=max(spans.values())
    return dict(accepted=bool(count>=DIRECT_MIN_PIXELS and span>=DIRECT_MIN_SPAN_M),
        candidate_pixels=int(candidates.sum()),strip_pixels=count,span_m=span,
        corner_pixels_rejected=int((candidates&~accepted).sum()),min_pixels=DIRECT_MIN_PIXELS,
        min_span_m=DIRECT_MIN_SPAN_M,rule='EDGE_PIXELS_INSIDE_OTHER_AXIS_SPAN_MINUS_PAD')


def support_clip(T,lo,hi,plane):
    """Conservatively clip an OBB bottom at a horizontal support up to 5 deg.

    The new bottom face is placed so its HIGHEST point is at the support top
    minus one robust sigma of the support height estimate: every removed point
    lies below the support plane, no volume above it is removed. Its lowest point is ``drop_m`` below the plane; the observed
    support solid is then bound to that lowest point (existing 0.4 mm detach
    rule). The drop may not exceed the existing support-surface noise window,
    otherwise the support is not applied and the envelope keeps its interval.
    """
    from .site_scene import SUPPORT_ABOVE_M
    T=np.asarray(T,float);g=T[2,:3];axis=int(np.argmax(abs(g)))
    tilt=float(np.arccos(min(1.,abs(g[axis]))))
    others=[j for j in range(3) if j!=axis]
    window=float(max(SUPPORT_ABOVE_M,4*plane.get('noise_m',0.)))
    record=dict(axis=axis,side=-1 if g[axis]>0 else 1,tilt_rad=tilt,tilt_limit_rad=SUPPORT_TILT_LIMIT_RAD,
        support_noise_window_m=window,rule='HIGHEST_POINT_OF_NEW_BOTTOM_AT_SUPPORT_TOP_NO_VOLUME_ABOVE_REMOVED')
    if tilt>SUPPORT_TILT_LIMIT_RAD:
        return dict(record,applied=False,reason='MEASURED_SUPPORT_TILT_EXCEEDS_5_DEG')
    # The support top is itself a noisy estimate (median of its points). The
    # highest bottom point goes one robust height sigma below it, so noise in
    # that estimate cannot cut the true carton; the drop budget includes it.
    margin=float(plane.get('noise_m',0.))
    highest=sum(max(g[j]*lo[j],g[j]*hi[j]) for j in others)
    cut=float((plane['top_world_m']-margin-T[2,3]-highest)/g[axis])
    drop=float(sum(abs(g[j])*(hi[j]-lo[j]) for j in others))
    record.update(cut_m=cut,drop_m=drop,support_estimate_margin_m=margin,
        highest_bottom_world_m=float(plane['top_world_m']-margin),
        lowest_bottom_world_m=float(plane['top_world_m']-margin-drop))
    if drop+margin>window+1e-12:
        return dict(record,applied=False,reason='MEASURED_SUPPORT_TILT_DROP_EXCEEDS_SUPPORT_NOISE_WINDOW')
    return dict(record,applied=True)


def conservative_envelope(box,points,mask,world_camera,maximum=.40,*,rgb=None,seam_policy=None,bbox=None,
                          shadow_policy=None,neighbors=None,colour_policy=None,own_mask_first=False,missing_policy=None,
                          edge_policy=None):
    b=deepcopy(box);p=np.asarray(points,float);mask=np.asarray(mask,bool)
    W=np.asarray(world_camera,float);T=np.asarray(box['pose'],float)
    depth_unmeasured=(box.get('quality') or {}).get('depth_measured') is False
    camera_pose=np.linalg.inv(W)@T;R=camera_pose[:3,:3]
    valid=np.isfinite(p).all(-1)&(p[...,2]>.1)&(p[...,2]<3.)
    use=valid&mask
    raw_count=int(use.sum())
    beyond_edge=np.zeros(mask.shape,bool)
    edge_models=box.get('observed_plane_models',[])
    if edge_policy is not None and len(edge_models)>1:
        # face_common_edge_policy: own-mask samples beyond an accepted adjacent face are not this carton.
        world_all=transform(W,p.reshape(-1,3)).reshape(p.shape)
        m0=edge_models[0]
        with np.errstate(invalid='ignore'):
            face_samples=use&(abs((world_all-np.asarray(m0['center_m']))@np.asarray(m0['normal']))<=m0['residual_m']+1e-9)
        beyond_edge,edge_tol=beyond_adjacent_faces(world_all,face_samples,valid,edge_models,m0['residual_m'])
        b['quality']['face_common_edge_envelope']=dict(policy=dict(edge_policy),tolerance_m=edge_tol,
            mask_samples_beyond_adjacent_face=int((use&beyond_edge).sum()))
        use&=~beyond_edge
    seam=(box.get('quality') or {}).get('type_height_from_seam') or {}
    if seam.get('status')=='CHOSEN' and box.get('observed_plane_models'):
        # type_height_from_seam_policy: what lies below the seam is the carton below (it stays scene returns).
        from .far_edge_length import below_cut
        m0=box['observed_plane_models'][0];world_all=transform(W,p.reshape(-1,3)).reshape(p.shape)
        everywhere=below_cut(np.where(valid[...,None],world_all,np.nan),np.ones(mask.shape,bool),np.asarray(m0['normal'],float),
                             np.asarray(m0['center_m'],float),float(seam['cut_m']))&valid
        below=below_cut(np.where(valid[...,None],world_all,np.nan),mask,np.asarray(m0['normal'],float),
                        np.asarray(m0['center_m'],float),float(seam['cut_m']))
        mask=mask&~below;use&=~below;beyond_edge=beyond_edge|everywhere
    side_cut=((box.get('quality') or {}).get('thickness_evidence') or {}).get('side_beyond_type_thickness')
    if side_cut and len(edge_models)>1:
        # side_beyond_type_thickness_policy: the adjacent faces' samples deeper than the cut are the carton behind
        # (they stay scene returns) - out of the envelope samples and the own-surface extension.
        world_all=transform(W,p.reshape(-1,3)).reshape(p.shape)
        m0=edge_models[0]
        with np.errstate(invalid='ignore'):
            depth=-((world_all-np.asarray(m0['center_m']))@np.asarray(m0['normal']))
            on_side=np.zeros(mask.shape,bool)
            for plane in edge_models[1:]:
                on_side|=abs((world_all-np.asarray(plane['center_m']))@np.asarray(plane['normal']))<=3*plane['residual_m']+1e-9
            behind=valid&on_side&(depth>float(side_cut['cut_m']))
        b['quality']['side_beyond_type_thickness_envelope']=dict(cut_m=float(side_cut['cut_m']),mask_samples_behind=int((use&behind).sum()))
        use&=~behind;beyond_edge=beyond_edge|behind
    # A segmentation mask is not a guarantee of valid stereo correspondence.
    # The original reconstruction already fitted trustworthy visible planes;
    # use their accepted residual, not arbitrary far/background returns inside
    # the mask, for measured extrema. Excluded returns remain in the scene
    # pipeline; no obstacle or unknown region is made free by this selection.
    models=box.get('observed_plane_models',[])
    if models:
        world=transform(W,p.reshape(-1,3)).reshape(p.shape);supported=np.zeros(mask.shape,bool)
        from .geometry import ADJACENT_EDGE_BAND_M
        main=models[0];main_distance=abs((world-np.asarray(main['center_m']))@np.asarray(main['normal']))
        disconnected=0;adjacent_only=np.zeros(mask.shape,bool)
        for k,plane in enumerate(models):
            on=use&(abs((world-np.asarray(plane['center_m']))@np.asarray(plane['normal']))<=plane['residual_m']+1e-9)
            if k:
                # An adjacent face only counts where its patch connects to the
                # common edge with the front face (same rule as thickness):
                # mask bleed across the plane's extension is not carton surface.
                _,labels=cv2.connectedComponents(on.astype('uint8'),connectivity=8)
                ids=np.unique(labels[on&(main_distance<=ADJACENT_EDGE_BAND_M)]);ids=ids[ids!=0]
                connected=on&np.isin(labels,ids);disconnected+=int((on&~connected).sum());on=connected
            supported|=on
            if k:adjacent_only|=on
        use&=supported
        b['quality']['envelope_side_points_not_connected_to_common_edge']=disconnected
    b['quality']['envelope_surface_depth_points']=int(use.sum())
    b['quality']['envelope_rejected_off_plane_depth_points']=raw_count-int(use.sum())
    b['quality']['envelope_depth_source']='ACCEPTED_VISIBLE_PLANES' if models else 'LEGACY_ALL_VALID_MASK_DEPTH'
    local=(p-camera_pose[:3,3])@R
    if models:
        # Adjacent-face samples beyond the robust connected far end (plus the
        # depth-noise allowance) are another surface crossing that plane's
        # extension, not this carton. They stay scene obstacles; the far
        # boundary itself is still decided by direct or free-ray evidence.
        limit=np.asarray(box['size_m'])/2+DEPTH_NOISE_ALLOWANCE_M
        beyond=use&adjacent_only&~(abs((world-np.asarray(models[0]['center_m']))@np.asarray(models[0]['normal']))
            <=models[0]['residual_m']+1e-9)&np.any(abs(local)>limit,axis=-1)
        use&=~beyond;b['quality']['envelope_side_points_beyond_robust_far_end']=int(beyond.sum())
    observed=local[use]
    if not len(observed):raise ValueError('NO_MEASURED_ENVELOPE_SUPPORT')
    measured_lo=-np.asarray(box['size_m'])/2;measured_hi=-measured_lo
    if np.max(box['size_m'])>maximum:raise ValueError('MEASURED_BOX_EXCEEDS_CONFIGURED_MAXIMUM_EXTENT')
    if depth_unmeasured and np.max(observed.max(0)-observed.min(0))>maximum:
        raise ValueError('MEASURED_BOX_EXCEEDS_CONFIGURED_MAXIMUM_EXTENT')
    low=np.minimum(observed.min(0),measured_lo);high=np.maximum(observed.max(0),measured_hi)
    # Full 3-D footprint on each visible surface, including foreshortening.
    differences=[]
    for axis in (0,1):
        delta=np.diff(local,axis=axis);a=np.take(use,range(use.shape[axis]-1),axis=axis)
        z=np.take(use,range(1,use.shape[axis]),axis=axis)
        near=a&z&(np.linalg.norm(delta,axis=-1)<.02)
        if near.any():differences.append(abs(delta[near]))
    if not differences:raise ValueError('PIXEL_FOOTPRINT_UNRESOLVED')
    footprint=np.maximum(np.quantile(np.concatenate(differences),.95,axis=0),.0001)
    pad=BOUNDARY_PIXEL_FOOTPRINTS*footprint+DEPTH_NOISE_ALLOWANCE_M
    free_witnesses=visible_face_witnesses(p,camera_pose,models,W,measured_lo,measured_hi,pad)
    defaults=None;thickness_record=None
    # A direct boundary needs a valid target return immediately adjacent to
    # valid, farther background. A hole between it and the mask edge is unknown.
    boundary=mask&~cv2.erode(mask.astype('uint8'),np.ones((3,3),'uint8')).astype(bool)
    background=np.where(valid&~mask,p[...,2],-np.inf).astype('float32')
    farther=cv2.dilate(background,np.ones((3,3),'uint8'))>p[...,2]+.012
    witnesses=use&boundary&farther
    if missing_policy is not None and missing_policy.get('thickness_check') is not None:
        # thickness_check (task 2026-12-07 section 3): the face axes whose two edges both have a direct
        # depth boundary measure the carton edge, the others only bound it from below; the own measured
        # thickness (a lone face has none) is a lower bound. Same coverage test as the edge loop below.
        evidenced=[all(direct_coverage(local,witnesses&(abs(local[...,a]-(low[a] if sg<0 else high[a]))<=pad[a]),
                                       a,low,high,pad)['accepted'] for sg in (-1,1)) for a in (0,1)]
        thickness=None if depth_unmeasured else float(np.asarray(box['size_m'],float)[2])
        truncated=image_border_axes(box,local,mask,valid,measured_hi)
        defaults,default_order,thickness_record=checked_type_extents(missing_policy,np.asarray(box['size_m'],float),
                                                                     evidenced,thickness,truncated=truncated)
        if any(truncated):thickness_record['face_axes_cut_by_image_border']=[bool(t) for t in truncated]
        thickness_record['basis']=missing_policy['thickness_check']['basis']
        if defaults is not None:
            # carton_types: the chosen type's size (one type: size_m, unchanged).
            chosen=(thickness_record.get('carton_type') or {}).get('size_m',missing_policy['size_m'])
            plain,_=default_axis_extents(chosen,np.asarray(box['size_m'],float),missing_policy.get('facing'))
            thickness_record['unchecked_axis_extents_m']=plain
    elif missing_policy is not None:
        # missing_boundary_policy DEFAULT_SIZE (user decision 2026-12-07): per-axis default
        # dimensions matched to the measured face spans; the thickness takes the third.
        defaults,default_order=default_axis_extents(missing_policy['size_m'],np.asarray(box['size_m'],float),missing_policy.get('facing'))
    lo=low.copy();hi=high.copy();intervals=[]
    from . import coplanar_seam,stereo_shadow,rgb_color_boundary
    try:front_plane=coplanar_seam.FrontPlane(p,camera_pose,measured_hi[2])
    except ValueError as error:front_plane=error
    rms=float((box.get('quality') or {}).get('plane_rms_m',0.))
    for axis in range(3):
        for sign in (-1,1):
            edge=low[axis] if sign<0 else high[axis]
            near=abs(local[...,axis]-edge)<=pad[axis]
            coverage=direct_coverage(local,witnesses&near,axis,low,high,pad)
            direct=coverage['accepted']
            # The dominant observed plane is direct position evidence for +Z,
            # even though its outer contour can be occluded.
            if axis==2 and sign==1:direct=True
            # A lone visible face has no measured back: front-face silhouette
            # witnesses near the placeholder thickness are not a back boundary.
            if axis==2 and sign<0 and depth_unmeasured:direct=False
            shadow=None
            if axis==2 and sign==1:
                # The front face is a fitted plane, not a boundary between
                # pixels: no pixel-footprint pad and no extreme-sample plus
                # noise double count. Bound = fitted plane + depth-noise
                # allowance, never inside an accepted sample. (Field 6e13d059:
                # 6.03 mm in front of the plane left 0.67 mm to the rigid cup
                # core against the 2.4 mm pair clearance.)
                outer=max(float(measured_hi[2])+DEPTH_NOISE_ALLOWANCE_M,float(observed[:,2].max()))
                method='DIRECT_DEPTH_BOUNDARY'
            elif direct:outer=edge+sign*pad[axis];method='DIRECT_DEPTH_BOUNDARY'
            else:
                if defaults is None:
                    outer=(high[axis]-maximum-pad[axis] if sign<0 else low[axis]+maximum+pad[axis])
                    method='MISSING_BOUNDARY_MAXIMUM_EXTENT'
                else:
                    outer=(min(high[axis]-defaults[axis]-pad[axis],low[axis]-pad[axis]) if sign<0 else
                           max(low[axis]+defaults[axis]+pad[axis],high[axis]+pad[axis]))
                    method='MISSING_BOUNDARY_DEFAULT_SIZE'
                witness=free_witnesses.get((axis,sign))
                if witness and (witness['outer_m']-outer)*sign<0:
                    outer=(min(witness['outer_m'],low[axis]-pad[axis]) if sign<0 else
                           max(witness['outer_m'],high[axis]+pad[axis]))
                    method='SENSOR_FREE_RECTANGLE_SPAN_BOUND'
                if shadow_policy is not None and axis!=2:
                    # User policy (2026-11-20): a no-return band on the stereo
                    # shadow side, ended by a farther return, is background.
                    # Same strip/coverage rule as the direct boundary; only a
                    # tighter bound than the sensor evidence above is used.
                    shadow=stereo_shadow.shadow_edge(p,mask,use,local,front_plane,axis,sign,low,high,pad,rms)
                    image=shadow.pop('witnesses',None)
                    if image is not None:
                        shadow['coverage']=direct_coverage(local,(witnesses|image)&near,axis,low,high,pad)
                        shadow['accepted']=bool(shadow['coverage']['accepted'] and 'outer_m' in shadow)
                    if shadow.get('accepted') and (shadow['outer_m']-outer)*sign<0:
                        outer=shadow['outer_m'];method='STEREO_SHADOW_DEPTH_STEP_POLICY'
            missing=None
            if method in ('MISSING_BOUNDARY_MAXIMUM_EXTENT','MISSING_BOUNDARY_DEFAULT_SIZE'):
                # Seam policy only after direct and free-ray evidence are both
                # absent; every remaining missing edge is classified. With the
                # default size an evidence bound replaces it only when tighter.
                tighter=lambda bound:method=='MISSING_BOUNDARY_MAXIMUM_EXTENT' or (bound-outer)*sign<0
                missing=coplanar_seam.missing_edge(p,mask,rgb,front_plane,axis,sign,low,high,pad,rms,seam_policy,bbox,neighbors)
                if missing.get('seam_policy')=='APPLIED' and tighter(missing['outer_m']):
                    outer=missing['outer_m'];method='COPLANAR_SEAM_MASK_RGB_EDGE_POLICY'
                elif colour_policy is not None:
                    # User policy (2026-11-20): carton colour differs from its
                    # surroundings; only after every depth rule and the seam.
                    colour=rgb_color_boundary.colour_edge(p,mask,rgb,front_plane,axis,sign,low,high,pad,rms,
                                                          colour_policy,footprint[axis])
                    missing['rgb_color_boundary']=colour
                    if colour.get('applied') and tighter(colour['outer_m']):outer=colour['outer_m'];method='RGB_COLOR_BOUNDARY_POLICY'
            if sign<0:lo[axis]=min(outer,low[axis])
            else:hi[axis]=max(outer,high[axis])
            intervals.append(dict(axis=axis,side=sign,measured_m=float(edge),outer_m=float(outer),
                interval_m=sorted([float(edge),float(outer)]),method=method,
                direct_boundary_pixels=int(np.count_nonzero(witnesses&near)),direct_coverage=coverage,
                pixel_footprint_m=float(footprint[axis]),noise_allowance_m=DEPTH_NOISE_ALLOWANCE_M))
            if method=='SENSOR_FREE_RECTANGLE_SPAN_BOUND':
                intervals[-1]['free_space_witness']=free_witnesses[(axis,sign)]
            if defaults is not None and not direct and not (axis==2 and sign==1):
                intervals[-1]['default_size']=dict(default_m=defaults[axis],
                    maximum_extent_outer_m=float(high[axis]-maximum-pad[axis] if sign<0 else low[axis]+maximum+pad[axis]),
                    rule=MISSING_DEFAULT_SIZE_RULE,basis=missing_policy['basis'])
            if axis==2 and sign==1:
                intervals[-1].update(rule='FITTED_FRONT_PLANE_PLUS_DEPTH_NOISE_ALLOWANCE_NOT_EXTREME_SAMPLE_PLUS_PIXEL_PAD',
                    fitted_plane_m=float(measured_hi[2]),extreme_accepted_sample_m=float(observed[:,2].max()))
            if shadow is not None:intervals[-1]['stereo_shadow']=shadow
            if method=='STEREO_SHADOW_DEPTH_STEP_POLICY':
                intervals[-1].update(basis=shadow_policy['basis'],
                    evidence_kind='USER_POLICY_INVALID_BAND_IS_BACKGROUND_BEYOND_DEPTH_STEP')
            if method=='RGB_COLOR_BOUNDARY_POLICY':
                intervals[-1].update(rgb_color_boundary=missing['rgb_color_boundary'],missing_boundary=missing,
                    basis=colour_policy['basis'],uncertainty_m=colour_policy['uncertainty_m'],
                    evidence_kind='USER_POLICY_RGB_COLOUR_DIFFERS_FROM_SURROUNDINGS_NOT_DEPTH_BOUNDARY')
            elif method=='COPLANAR_SEAM_MASK_RGB_EDGE_POLICY':
                intervals[-1].update(seam=missing,basis=seam_policy['basis'],uncertainty_m=seam_policy['uncertainty_m'],
                    evidence_kind='USER_POLICY_RGB_SEAM_NOT_DEPTH_BOUNDARY')
            elif missing is not None:
                intervals[-1].update(missing_boundary_class=missing['classification'],missing_boundary=missing)
    # The carton's own returns off the fitted planes (e.g. a bulging or skewed
    # side) must lie inside the envelope: grow (never shrink) each bound to
    # contain them plus the same pad. Other instances' pixels never count.
    # Unlabelled returns just outside the mask (stereo fattening past the
    # silhouette) count when depth-continuous, within the scene's pixel band.
    from .site_scene import TARGET_PIXEL_BAND_PX
    band=cv2.dilate(mask.astype(np.uint8),np.ones((2*TARGET_PIXEL_BAND_PX+1,)*2,np.uint8)).astype(bool)
    region=band&valid&~depth_jump(p[...,2],valid)&~beyond_edge
    if neighbors is not None:
        # own_mask_claim_policy (2026-11-23): an overlapping instance does not
        # take pixels of this carton's own mask away from it.
        region&=~(np.asarray(neighbors,bool)&~mask if own_mask_first else np.asarray(neighbors,bool))
    if own_mask_first:
        # Own-mask no-return pixels (tape, grazing top face) connect own
        # returns; depth jumps still separate background bleed. Grows only.
        own=own_connected_surface(region|(mask&~valid),use)&region
        # Silhouette fattening (7-14 px, user 2026-11-20): returns on the
        # front-face plane band within SILHOUETTE_ARTIFACT_PX of the mask,
        # whatever their instance label, are contained (grow only); another
        # measured carton's pixels are cut back by non_interpenetration.
        from .site_scene import SILHOUETTE_ARTIFACT_PX,TARGET_PLANE_BAND_M
        near_mask=cv2.distanceTransform((~mask).astype(np.uint8),cv2.DIST_L2,5)<=SILHOUETTE_ARTIFACT_PX
        with np.errstate(invalid='ignore'):on_front=abs(local[...,2]-measured_hi[2])<=TARGET_PLANE_BAND_M
        face_fat=valid&near_mask&on_front&~depth_jump(p[...,2],valid)&~mask&~beyond_edge
        b['quality']['face_band_fattening_points_contained']=int((face_fat&~own).sum())
        own|=face_fat
    else:own=own_connected_surface(region,use)
    extra=own&~use
    b['quality']['own_surface_points_off_fitted_planes']=int(extra.sum())
    if extra.any():
        e=local[extra]
        # Front face (+Z): cardboard may bulge up to TARGET_PLANE_BAND_M past
        # the fitted plane (existing site_scene rule); own returns within that
        # band are contained (no extra pad: the 3 mm allowance is in the plane
        # bound), returns farther in front are not this face and are only
        # recorded (field 67dbcaac: 95 px of corner noise 4-12 mm in front).
        edges=growth_edges(missing_policy,thickness_record)
        from .site_scene import TARGET_PLANE_BAND_M
        face_band=float(measured_hi[2])+TARGET_PLANE_BAND_M
        b['quality']['own_surface_points_in_front_beyond_face_band']=int((e[:,2]>face_band).sum())
        for interval in intervals:
            a,sign=interval['axis'],interval['side']
            if a==2 and sign>0:
                within=e[:,2][e[:,2]<=face_band]
                reach=float(within.max()) if len(within) else -np.inf
            else:reach=float(e[:,a].min()-pad[a] if sign<0 else e[:,a].max()+pad[a])
            if edges is not None and not (a==2 and sign>0):
                bound=(high[a]-edges[a]-pad[a] if sign<0 else low[a]+edges[a]+pad[a])
                if (reach-(bound+sign*missing_policy['thickness_check']['tolerance_m']))*sign>0:
                    interval['own_surface_beyond_type']=dict(reach_m=reach,type_bound_m=float(bound),longest_edge_m=edges[a],rule=GROWTH_MODE)
                    reach=float(bound)
            if (reach-interval['outer_m'])*sign>0:
                interval['own_surface_extension']=dict(previous_outer_m=interval['outer_m'],outer_m=reach,
                    points=int(extra.sum()),basis=OWN_SURFACE_BASIS,rule='OWN_MASK_DEPTH_CONNECTED_RETURNS_PLUS_PAD')
                interval['outer_m']=reach;interval['interval_m']=sorted([interval['measured_m'],reach])
                if sign<0:lo[a]=reach
                else:hi[a]=reach
    measured={k:deepcopy(box[k]) for k in ('pose','size_m','corners_m','faces')}
    b.update(measured_box=measured,measured_size_m=deepcopy(box['size_m']))
    from .partial_geometry import observed_support_plane
    front=camera_pose[:3,3]+R[:,2]*measured_hi[2]
    support=p[use&(abs(local[...,2]-measured_hi[2])<.003)]
    plane=observed_support_plane(p,mask,W,front,R,measured_lo[:2],measured_hi[:2],support) if len(support) else None
    if plane:
        clip=support_clip(T,lo,hi,plane)
        if clip['applied']:
            axis=clip['axis'];cut=clip['cut_m']
            if clip['side']<0:lo[axis]=cut
            else:hi[axis]=cut
            if np.any(hi<=lo):raise ValueError('MEASURED_SUPPORT_ENVELOPE_CONFLICT')
            plane=dict(plane,**{k:v for k,v in clip.items() if k!='applied'})
            b['quality']['observed_support_plane']=plane
            for interval in intervals:
                if interval['axis']==axis and interval['side']==clip['side']:
                    interval.update(outer_m=float(cut),interval_m=sorted([interval['measured_m'],float(cut)]),
                        method='MEASURED_SUPPORT_PLANE',support=plane)
        else:b['quality']['observed_support_plane_not_applied']=dict(plane,**clip)
    center=(lo+hi)/2;size=hi-lo;pose=T.copy();pose[:3,3]+=T[:3,:3]@center
    b.update(pose=pose.tolist(),size_m=size.tolist(),corners_m=corners(pose,size).tolist())
    b['collision_envelope']={k:deepcopy(b[k]) for k in ('pose','size_m','corners_m')}
    b['quality']['hidden_extent_measured']=False
    b['quality']['full_extent_bounded']=True
    b['quality']['coplanar_seam_policy']=dict(seam_policy) if seam_policy else dict(mode='DISABLED')
    b['quality']['stereo_shadow_boundary_policy']=dict(shadow_policy) if shadow_policy else dict(mode='DISABLED')
    b['quality']['rgb_color_boundary_policy']=dict(colour_policy) if colour_policy else dict(mode='DISABLED')
    b['uncertainty']=dict(kind='MEASURED_BOUNDARY_INTERVALS',bound_method='PIXEL_FOOTPRINT_AND_MAXIMUM_EXTENT',
        frame='MEASURED_BOX',intervals=intervals,lower_m=lo.tolist(),upper_m=hi.tolist(),
        max_carton_extent_m=maximum,pixel_footprints=BOUNDARY_PIXEL_FOOTPRINTS,
        depth_noise_allowance_m=DEPTH_NOISE_ALLOWANCE_M,
        basis='SYNTHETIC_SWEEP_CALIBRATION_NOT_FIELD_DIMENSION_VALIDATION')
    if defaults is not None:
        b['uncertainty']['missing_boundary_policy']=dict(missing_policy,axis_defaults_m=defaults,
            size_index_per_axis=default_order,rule=MISSING_DEFAULT_SIZE_RULE,
            note='MISSING_EDGES_AT_DEFAULT_SIZE_TRUE_CARTON_MAY_EXCEED_THE_ENVELOPE_USER_DECISION')
    if thickness_record is not None:
        # CARTON_SIZE_MISMATCH: the missing edges took the maximum extent above (and the pull keeps the largest extent).
        b['uncertainty']['thickness_check']=thickness_record
    return b


EDGE_METHOD_LABELS={'DIRECT_DEPTH_BOUNDARY':'深度边界','SENSOR_FREE_RECTANGLE_SPAN_BOUND':'自由射线',
    'MEASURED_SUPPORT_PLANE':'实测支撑面','CONFIRMED_STACK_SUPPORT_PLANE':'叠箱支撑面',
    'COPLANAR_SEAM_MASK_RGB_EDGE_POLICY':'接缝策略','STEREO_SHADOW_DEPTH_STEP_POLICY':'阴影带深度差','RGB_COLOR_BOUNDARY_POLICY':'颜色边界',
    'MISSING_BOUNDARY_MAXIMUM_EXTENT':'缺边','MISSING_BOUNDARY_DEFAULT_SIZE':'缺边按默认尺寸',
    'NON_INTERPENETRATION_OTHER_INSTANCE_SURFACE':'邻物实测面截止'}
MISSING_CLASS_LABELS={'COPLANAR_CONTINUATION':'共面延续','INVALID_DEPTH_BAND':'无效深度带',
    'FOREGROUND_OCCLUDER':'前景遮挡','IMAGE_BORDER':'画面边缘','DETECTION_BOX_EDGE':'贴检测框边',
    'NO_RGB_EDGE':'无RGB边缘','OTHER':'其他'}


def edge_summary(box):
    """One display line: envelope size and the method of each of the six edges."""
    u=box.get('uncertainty') or {}
    if u.get('kind')!='MEASURED_BOUNDARY_INTERVALS':return None
    parts=[]
    for i in u['intervals']:
        name='宽高厚'[i['axis']]+('-' if i['side']<0 else '+')
        text=EDGE_METHOD_LABELS.get(i['method'],i['method'])
        if i['method'] in ('MISSING_BOUNDARY_MAXIMUM_EXTENT','MISSING_BOUNDARY_DEFAULT_SIZE'):
            text+='（'+MISSING_CLASS_LABELS.get(i.get('missing_boundary_class'),'未分类')+'）'
        parts.append(name+' '+text)
    size=(np.asarray(box['size_m'])*1000).round(1).tolist()
    return '包络 '+str(size)+' mm · '+'，'.join(parts)
