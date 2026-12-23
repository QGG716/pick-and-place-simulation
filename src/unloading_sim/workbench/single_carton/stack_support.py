"""A confirmed stack relation bounds a static support, not a carton size.

The field statement supplies stacked support topology. Frozen RGB-D must
independently associate the two instances at the upper carton's bottom. The
lower carton may extend arbitrarily far inward/laterally: keep its entire
possible body within the enforced workspace, below that support plane.
"""
from itertools import combinations
import cv2
import numpy as np
from .geometry import rigid,transform


def policy(geometry):
    value=(geometry or {}).get('confirmed_stack_support',{'mode':'DISABLED'})
    if not isinstance(value,dict):raise ValueError('STACK_SUPPORT_POLICY_INVALID')
    if value.get('mode')=='DISABLED':return None
    if (value.get('mode')!='USER_CONFIRMED_TWO_CARTON_STACK' or
        not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('STACK_SUPPORT_FIELD_CONFIRMATION_REQUIRED')
    spread=value.get('max_height_spread_m')
    if spread is not None:
        # User decision 2026-11-23 ("放宽判据"): the height-estimate spread
        # limit may be enlarged with a basis; the default stays SUPPORT_BELOW_M.
        from .site_scene import SUPPORT_BELOW_M
        if (isinstance(spread,bool) or not isinstance(spread,(int,float)) or
            not SUPPORT_BELOW_M<=float(spread)<=MAX_HEIGHT_SPREAD_CAP_M):
            raise ValueError(f'STACK_SUPPORT_MAX_HEIGHT_SPREAD_OUT_OF_RANGE_{SUPPORT_BELOW_M}_{MAX_HEIGHT_SPREAD_CAP_M}')
        if not isinstance(value.get('max_height_spread_basis'),str) or not value['max_height_spread_basis'].strip():
            raise ValueError('STACK_SUPPORT_MAX_HEIGHT_SPREAD_BASIS_REQUIRED')
    return dict(value)


# ---------------------------------------------------------------------------
# support_front_policy (user decisions 2026-12-07 "在真实场景中，上层箱子和下层支撑体沿在x轴最大值处是
# 对齐的", "支撑体去掉倾斜外凸（正面竖直），让顶面前棱和上箱正面对齐"; task file
# claude_code_task_20261207_support_front_pull.md section 1). The possible lower body (workspace AND
# inward of the lower's front bound AND below the support plane) was replaced by one cuboid aligned
# with the fitted support plane (2-4 deg tilted): its front leaned out of the polyhedron's front by
# height x tan(angle) and the top-front edge stood 15-47 mm in front of the upper's measured face at
# the target (0a, 25 records). With the switch the cuboid becomes two cuboids:
#   TOP_SLAB: the original attitude (z = support plane normal, x = the upper face direction in the
#     plane), top face exactly the support plane, thickness t = max(0.03 m, the plane's height range
#     over the parts' footprint); its most forward point on the front plane;
#   BODY: x = f, z = world vertical, front on the front plane, top at the lowest support plane point
#     over its footprint (never above the plane, no gap to the slab), back / sides / bottom the
#     original polyhedron's bounding box in that frame.
# Front plane: vertical, normal f = the horizontal part of the upper's measured front-face normal,
# through P_upper (the upper measured box's front face meets the support plane, laterally at the
# measured centre) when the lower's own front bound at that line lies within alignment_tolerance_m
# of P_upper, else through that bound (LOWER_FRONT_NOT_ALIGNED, recorded with the difference).
# Explicit switch, default off (absent or OFF: the single cuboid, byte-identical); PYTHON flow only.
# ---------------------------------------------------------------------------
SUPPORT_FRONT_MODE='VERTICAL_ALIGNED_TO_UPPER_FACE'
SUPPORT_FRONT_DEFAULT_TOLERANCE_M=.05      # task file: the largest overhang of the 25 0a records was 47 mm
SUPPORT_FRONT_SLAB_MIN_M=.03               # task file section 1: t = max(0.03 m, ...)
SUPPORT_FRONT_PART_SUFFIXES=('_top','_body')


def support_front_policy(geometry):
    """geometry.support_front_policy {mode: VERTICAL_ALIGNED_TO_UPPER_FACE, alignment_tolerance_m, basis};
    absent or mode OFF -> None."""
    value=(geometry or {}).get('support_front_policy')
    if value is None or (isinstance(value,dict) and value.get('mode')=='OFF' and set(value)<={'mode','basis'}):return None
    if (not isinstance(value,dict) or value.get('mode')!=SUPPORT_FRONT_MODE or set(value)-{'mode','alignment_tolerance_m','basis'}
            or not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('SUPPORT_FRONT_POLICY_INVALID: {mode: '+SUPPORT_FRONT_MODE+', alignment_tolerance_m, basis}')
    tol=value.get('alignment_tolerance_m',SUPPORT_FRONT_DEFAULT_TOLERANCE_M)
    if type(tol) not in (int,float) or not np.isfinite(tol) or not 0.<=float(tol)<=.10:
        raise ValueError('SUPPORT_FRONT_ALIGNMENT_TOLERANCE_INVALID: 0 .. 0.10 m')
    return dict(mode=SUPPORT_FRONT_MODE,alignment_tolerance_m=float(tol),basis=value['basis'])


def support_solids(body):
    """The world objects that represent one support body: its two parts under support_front_policy,
    else the body itself."""
    return list(body['support_parts']) if body.get('support_parts') else [body]


def _plane_height(normal,offset,point_xy_world):
    """World z of the support plane above a horizontal world point."""
    p=np.asarray(point_xy_world,float)
    return float((offset-normal[0]*p[0]-normal[1]*p[1])/normal[2])


def upper_front_line(upper,normal,offset,outward=None):
    """(f, P_upper, lateral) of support_front_policy: f = the horizontal part of the upper's measured
    front-face normal (toward ``outward`` when given), P_upper = that face meets the plane
    normal.x = offset, laterally at the measured centre. None when the face is not upright."""
    up=np.array([0.,0.,1.]);normal=np.asarray(normal,float)
    m=upper.get('measured_box') or upper
    Tm=rigid(m['pose']);Rm=Tm[:3,:3];half=np.asarray(m['size_m'],float)/2;centre=Tm[:3,3]
    s=1. if outward is None or Rm[:,2]@np.asarray(outward,float)>=0 else -1.
    face_normal=Rm[:,2]*s
    f=face_normal-up*(face_normal@up);norm=float(np.linalg.norm(f))
    if norm<.5:return None
    f/=norm;lat=np.cross(up,f)
    face_point=centre+face_normal*half[2]
    try:P=np.linalg.solve(np.array([face_normal,normal,lat]),np.array([face_normal@face_point,float(offset),lat@centre]))
    except np.linalg.LinAlgError:return None
    return f,P,lat


def cut_box_front(obj,f,h):
    """(object, cut m) - a cuboid world object whose frame has a horizontal axis close to f, shortened on
    its f side so that its most forward corner lies on f.x = h (unchanged when it already does)."""
    T=np.asarray(obj['pose'],float);half=np.asarray(obj['size'],float)/2
    reach=float(T[:3,3]@f+np.sum(np.abs(T[:3,:3].T@f)*half))
    if reach<=h+1e-12:return obj,0.
    k=int(np.argmax(np.abs(T[:3,:3].T@f)));c=float(T[:3,k]@f)
    cut=(reach-h)/abs(c)
    if cut>=2*half[k]-1e-6:return None,cut
    size=2*half;size[k]-=cut
    pose=T.copy();pose[:3,3]=T[:3,3]-T[:3,k]*np.sign(c)*cut/2
    return dict(obj,pose=pose.tolist(),size=size.tolist()),float(cut)


def front_cut_record(setting,f,P,h,before,kind):
    """support_front record of a support object other than a possible-lower body (task section 1.2)."""
    protrusion=float(before-h)
    aligned=protrusion<=setting['alignment_tolerance_m']+1e-12
    out=dict(mode=setting['mode'],tolerance_m=setting['alignment_tolerance_m'],basis=setting['basis'],object_kind=kind,
             front_normal_world=np.asarray(f).tolist(),upper_front_point_m=np.asarray(P).tolist(),front_plane_offset_m=float(h),
             original_front_beyond_upper_m=protrusion,aligned=bool(aligned),
             rule='FRONT_CUT_TO_THE_VERTICAL_PLANE_THROUGH_THE_UPPER_MEASURED_BOTTOM_FRONT_EDGE')
    if not aligned:out['status']='LOWER_FRONT_NOT_ALIGNED'
    return out


def vertical_front_parts(body,upper,A,b,vertices,normal,offset,setting,front_bound_kind):
    """(parts or None, support_front record) for one support body (see support_front_policy)."""
    normal=np.asarray(normal,float);offset=float(offset);up=np.array([0.,0.,1.])
    record=dict(mode=setting['mode'],tolerance_m=setting['alignment_tolerance_m'],basis=setting['basis'],
                front_bound_kind=front_bound_kind,object_id=body['id'])
    m=upper.get('measured_box') or upper
    Tm=rigid(m['pose']);Rm=Tm[:3,:3];half=np.asarray(m['size_m'],float)/2;centre=Tm[:3,3]
    B=np.asarray(body['pose'],float);hb=np.asarray(body['size'],float)/2;x0=B[:3,0]
    # The measured front face is the measured box's +Z face (measured_envelope convention, facing the
    # camera); its side toward the robot is the side of the original body's x (outward).
    s=1. if Rm[:,2]@x0>=0 else -1.
    face_normal=Rm[:,2]*s
    f=face_normal-up*(face_normal@up);norm=float(np.linalg.norm(f))
    if norm<.5:return None,dict(record,applied=False,reason='UPPER_MEASURED_FACE_NOT_UPRIGHT')
    f/=norm;lat=np.cross(up,f)
    face_point=centre+face_normal*half[2]
    try:P=np.linalg.solve(np.array([face_normal,normal,lat]),np.array([face_normal@face_point,offset,lat@centre]))
    except np.linalg.LinAlgError:return None,dict(record,applied=False,reason='UPPER_FACE_SUPPORT_PLANE_LINE_UNDEFINED')
    # The lower's original front bound at the support plane, laterally at P: where the line on the
    # plane through P along f leaves the possible-body polyhedron (its front bound or the workspace).
    d=np.cross(normal,lat);d/=np.linalg.norm(d)
    if d@f<0:d=-d
    exits=[(float(bi)-ai@P)/(ai@d) for ai,bi in zip(np.asarray(A,float),b) if ai@d>1e-9]
    if not exits:return None,dict(record,applied=False,reason='POSSIBLE_BODY_UNBOUNDED_ALONG_THE_UPPER_FACE_NORMAL')
    Q=P+min(exits)*d;difference=float((Q-P)@f)
    aligned=abs(difference)<=setting['alignment_tolerance_m']+1e-12
    h=float(f@P) if aligned else float(f@Q)
    # Original cuboid's top-front edge at the same lateral position.
    a=B[:3,3]+B[:3,:3]@np.array([hb[0],-hb[1],hb[2]]);e=B[:3,3]+B[:3,:3]@np.array([hb[0],hb[1],hb[2]])
    u=(lat@P-lat@a)/(lat@(e-a)) if abs(lat@(e-a))>1e-12 else .5
    overhang=float(((a+u*(e-a))-P)@f)
    V=np.asarray(vertices,float)
    # BODY: x = f, y = lateral, z = world vertical; back / sides / bottom from the polyhedron.
    Fb=np.column_stack((f,lat,up));vb=V@Fb;blo,bhi=vb.min(0),vb.max(0);bhi[0]=h
    footprint=[f*X+lat*Y for X in (blo[0],h) for Y in (blo[1],bhi[1])]
    heights=[_plane_height(normal,offset,p) for p in footprint]
    bhi[2]=min(heights)
    if not (blo[0]<bhi[0]-1e-6 and blo[2]<bhi[2]-1e-6):
        return None,dict(record,applied=False,reason='VERTICAL_FRONT_BODY_EMPTY',front_plane_offset_m=h)
    # TOP_SLAB: z = support normal, x = f in the plane (its lateral edges stay perpendicular to f).
    xs=f-normal*(normal@f);xs/=np.linalg.norm(xs);ys=np.cross(normal,xs)
    Fs=np.column_stack((xs,ys,normal));vs=V@Fs;slo,shi=vs.min(0),vs.max(0);shi[2]=offset
    fn=float(f@normal);fx=float(f@xs);t=SUPPORT_FRONT_SLAB_MIN_M
    for _ in range(4):
        zfront=offset if fn>=0 else offset-t
        X=(h-zfront*fn)/fx
        top_corners=[Fs@np.array([xx,yy,offset]) for xx in (slo[0],X) for yy in (slo[1],shi[1])]
        span=max(heights+[float(c[2]) for c in top_corners])-bhi[2]
        need=max(SUPPORT_FRONT_SLAB_MIN_M,float(normal[2])*span+1e-6)
        if need<=t+1e-12:break
        t=need
    shi[0]=X;slo[2]=offset-t
    if not slo[0]<shi[0]-1e-6:return None,dict(record,applied=False,reason='VERTICAL_FRONT_SLAB_EMPTY',front_plane_offset_m=h)
    common={k:body[k] for k in ('category','supports_target_id','detection_index','geometry_uncertain','support_plane',
                                'support_basis','observation_id') if k in body}
    def part(name,F,lo,hi,kind):
        pose=np.eye(4);pose[:3,:3]=F;pose[:3,3]=F@((lo+hi)/2)
        return dict(id=body['id']+name,pose=pose.tolist(),size=(hi-lo).tolist(),**common,
                    support_front_part=kind,support_front_of=body['id'])
    parts=[part(SUPPORT_FRONT_PART_SUFFIXES[0],Fs,slo,shi,'TOP_SLAB'),part(SUPPORT_FRONT_PART_SUFFIXES[1],Fb,blo,bhi,'BODY')]
    residual=float(t*abs(fn)) if fn<0 else 0.
    top_front=(h-float(f@P))-residual            # the slab's top-front edge relative to P_upper along f
    beyond=[]
    for p in parts:
        # How far a part's corner lies outside the original cuboid (a cuboid in another frame can reach
        # past the other's corners), and where: along f from the front plane, laterally from P_upper,
        # vertically from the support plane.
        T=np.asarray(p['pose'],float);hp=np.asarray(p['size'],float)/2
        corners=np.array([T[:3,3]+T[:3,:3]@(np.array([i,j,k])*hp) for i in (-1,1) for j in (-1,1) for k in (-1,1)])
        out=np.max(np.abs((corners-B[:3,3])@B[:3,:3])-hb,axis=1);k=int(np.argmax(out));c=corners[k]
        beyond.append(dict(max_m=float(out[k]),corner_along_front_m=float(c@f-h),corner_lateral_from_upper_m=float((c-P)@lat),
                           corner_below_plane_m=float((offset-normal@c)/max(1e-9,float(normal@up)))))
    record.update(applied=True,aligned=bool(aligned),front_normal_world=f.tolist(),upper_front_point_m=P.tolist(),
        lower_front_bound_point_m=Q.tolist(),lower_front_bound_minus_upper_m=difference,front_plane_offset_m=h,
        original_top_front_overhang_m=overhang,top_front_edge_minus_upper_m=float(top_front),
        applied_shift_m=float(overhang-top_front),top_slab_thickness_m=float(t),top_front_edge_residual_m=residual,
        support_plane_along_front_sin=fn,body_top_world_z_m=float(bhi[2]),parts=[p['id'] for p in parts],
        parts_beyond_original_cuboid_m=dict(zip(('TOP_SLAB','BODY'),beyond)),
        rule='VERTICAL_FRONT_THROUGH_UPPER_MEASURED_BOTTOM_FRONT_EDGE_TOP_SLAB_ON_PLANE_BODY_BELOW_ITS_LOWEST_POINT')
    if not aligned:record['status']='LOWER_FRONT_NOT_ALIGNED'
    return parts,record


def apply_support_front(body,record,upper,A,b,vertices,normal,offset,setting,front_bound_kind):
    """In place: under support_front_policy the body gets its two parts and the record its
    support_front entry (a body the rule cannot rebuild keeps its cuboid, recorded)."""
    if setting is None:return
    parts,front=vertical_front_parts(body,upper,A,b,vertices,normal,offset,setting,front_bound_kind)
    record['support_front']=front
    if parts is not None:body['support_parts']=parts


def intersect_vertices(normals,offsets):
    """Vertices of a bounded half-space intersection n.x <= d."""
    A=np.asarray(normals,float);b=np.asarray(offsets,float);vertices=[]
    for index in combinations(range(len(A)),3):
        matrix=A[list(index)]
        if abs(np.linalg.det(matrix))<1e-10:continue
        p=np.linalg.solve(matrix,b[list(index)])
        if np.all(A@p<=b+1e-9):vertices.append(p)
    if len(vertices)<4:raise ValueError('STACK_SUPPORT_EMPTY_WORKSPACE_INTERSECTION')
    return np.unique(np.round(vertices,12),axis=0)


SEAM_BAND_OWNERSHIP_BASIS=('USER_DECISION_2026_11_20_SEAM_BAND_POINTS_OWNED_BY_UPPER_VISIBLE_FACE_'
                           'LOWER_VISIBLE_TOP_IS_OCCLUSION_LIMITED_NOT_THE_SUPPORT_HEIGHT')
STACK_INSTANCE_DUPLICATE_IOU=.95   # same rule as recover_boxes deduplication
STACK_INSTANCE_NESTED=.95          # same rule as nested-instance fitting
LOWER_TOP_QUANTILE=99.5
# The upper's bottom is an in-plane edge of its measured front face; a lone
# face (depth bounded by the maximum extent, 2026-11-23) measures it the same way.
UPPER_MEASURED_SOURCES=('RGBD_VISIBLE_BOUNDARIES','RGBD_VISIBLE_FACE_BOUNDARIES_DEPTH_MAX_EXTENT')
# Upper bound of the optional height-spread limit (user decision 2026-11-23):
# beyond it the lower interface returns (<= SUPPORT_BELOW_M under the plane)
# could no longer be the lower's top seen under an overhang.
MAX_HEIGHT_SPREAD_CAP_M=.03


def effective_instances(masks,outside_ignored=()):
    """Physical instances after duplicate removal, nested/group handling and
    OUTSIDE_WORKSPACE ignoring. A mask containing two or more other instances
    (each >= 95 %) is a whole-stack mask, not another carton."""
    masks=[np.asarray(m,bool) for m in masks];kept=[]
    for i,m in enumerate(masks):
        if any(np.count_nonzero(m&masks[j])/max(1,np.count_nonzero(m|masks[j]))>=STACK_INSTANCE_DUPLICATE_IOU for j in kept):continue
        kept.append(i)
    kept=[i for i in kept if i not in set(outside_ignored)]
    groups=[]
    for i in kept:
        area=np.count_nonzero(masks[i])
        inside=[j for j in kept if j!=i and 0<np.count_nonzero(masks[j])<area and
                np.count_nonzero(masks[i]&masks[j])/np.count_nonzero(masks[j])>=STACK_INSTANCE_NESTED]
        if len(inside)>=2:groups.append(i)
    return [i for i in kept if i not in groups],dict(after_duplicates_and_outside=kept,group_masks=groups,
        total_masks=len(masks),outside_ignored=sorted(set(outside_ignored)))


def _measured_frame(upper):
    m=upper.get('measured_box') or upper
    T=rigid(m['pose']);R=T[:3,:3];half=np.asarray(m['size_m'],float)/2
    axis=int(np.argmax(abs(R[2])));down=-np.sign(R[2,axis])  # side of the bottom face
    normal=R[:,axis]*np.sign(R[2,axis])
    return T,R,half,axis,int(down),normal


def under_upper_footprint(upper,local,R,half,planar):
    """Returns lying under the upper's bottom (user decision 2026-11-26 "按此
    规则来改"). Laterally: the measured extent plus the measured-extent pad, as
    before. Along the depth axis (the horizontal axis closest to the observed
    face normal): from the observed front face (pad) inward to the upper's
    conservative envelope, i.e. up to its hidden-depth bound. The upper's
    bottom spans its real depth whether or not a side face was seen; with the
    front face alone the measured box is ~1 mm deep and the lower's returns
    6-16 mm behind the front edge were all excluded (field d5090aff, J1 73.7
    deg: 0 and 26 of 687 and 1721 returns, support NOT_APPLIED)."""
    from .site_scene import MEASURED_EXTENT_PAD_M
    faces=upper.get('faces') or []
    if not faces or 'normal' not in faces[0] or upper.get('corners_m') is None:
        under=np.all(abs(local[...,planar])<=half[planar]+MEASURED_EXTENT_PAD_M,axis=-1)
        return under,dict(rule='MEASURED_FOOTPRINT_NO_OBSERVED_FACE_NORMAL')
    n_face=np.asarray(faces[0]['normal'],float)
    depth=max(planar,key=lambda i:abs(R[:,i]@n_face));toward=float(np.sign(R[:,depth]@n_face)) or 1.
    lateral=[i for i in planar if i!=depth]
    m=upper.get('measured_box') or upper
    corners=(np.asarray(upper['corners_m'],float)-np.asarray(m['pose'],float)[:3,3])@R
    inward=max(float((-toward*corners[:,depth]).max()),float(half[depth]))
    d=-toward*local[...,depth]
    under=(np.all(abs(local[...,lateral])<=half[lateral]+MEASURED_EXTENT_PAD_M,axis=-1)&
           (d>=-half[depth]-MEASURED_EXTENT_PAD_M)&(d<=inward+MEASURED_EXTENT_PAD_M))
    return under,dict(rule='LATERAL_MEASURED_DEPTH_FRONT_FACE_TO_ENVELOPE_HIDDEN_EXTENT',depth_axis=int(depth),
                      measured_half_depth_m=float(half[depth]),inward_extent_m=inward,pad_m=MEASURED_EXTENT_PAD_M,
                      basis='USER_DECISION_2026_11_26_UNDER_FOOTPRINT_TO_HIDDEN_DEPTH')


def clip_upper_bottom(upper,offset,record):
    """Set the upper envelope bottom to the support plane (bigger or cut below it)."""
    from .geometry import corners
    T,R,half,axis,side,normal=_measured_frame(upper)
    u=upper['uncertainty'];lo=np.asarray(u['lower_m'],float);hi=np.asarray(u['upper_m'],float)
    c=float((offset-normal@T[:3,3])/(normal@R[:,axis]))
    if side<0:
        if c>-half[axis]+1e-9:raise ValueError('STACK_SUPPORT_PLANE_ABOVE_MEASURED_BOTTOM')
        previous=float(lo[axis]);lo[axis]=c
    else:
        if c<half[axis]-1e-9:raise ValueError('STACK_SUPPORT_PLANE_ABOVE_MEASURED_BOTTOM')
        previous=float(hi[axis]);hi[axis]=c
    if np.any(hi<=lo):raise ValueError('STACK_SUPPORT_ENVELOPE_CONFLICT')
    pose=T.copy();pose[:3,3]+=R@((lo+hi)/2);size=hi-lo
    upper.update(pose=pose.tolist(),size_m=size.tolist(),corners_m=corners(pose,size).tolist())
    upper['collision_envelope']={k:upper[k] for k in ('pose','size_m','corners_m')}
    u.update(lower_m=lo.tolist(),upper_m=hi.tolist())
    for interval in u['intervals']:
        if interval['axis']==axis and interval['side']==side:
            interval.update(previous_method=interval['method'],previous_outer_m=interval['outer_m'],
                method='CONFIRMED_STACK_SUPPORT_PLANE',outer_m=c,interval_m=sorted([interval['measured_m'],c]),
                support=record)
    upper.setdefault('quality',{})['confirmed_stack_support_clip']=dict(record,axis=axis,side=side,
        previous_outer_m=previous,outer_m=c,rule='ENVELOPE_BOTTOM_AT_UPPER_VISIBLE_FACE_BOTTOM_BOUND')


def contain_seam_band_front(upper,world_points,owned,record):
    """Grow the upper envelope's front (+Z of the measured frame) to contain
    the seam-band returns the upper owns, within the existing face band."""
    from .geometry import corners
    from .site_scene import TARGET_PLANE_BAND_M
    T,R,half,axis,side,normal=_measured_frame(upper)
    if axis==2 or not owned.any():return None
    u=upper['uncertainty'];lo=np.asarray(u['lower_m'],float);hi=np.asarray(u['upper_m'],float)
    t=((world_points[owned]-T[:3,3])@R)[:,2];t=t[t<=half[2]+TARGET_PLANE_BAND_M]
    if not len(t) or t.max()<=hi[2]:return dict(grown=False,points=int(owned.sum()))
    previous=float(hi[2]);hi[2]=float(t.max())
    pose=T.copy();pose[:3,3]+=R@((lo+hi)/2);size=hi-lo
    upper.update(pose=pose.tolist(),size_m=size.tolist(),corners_m=corners(pose,size).tolist())
    upper['collision_envelope']={k:upper[k] for k in ('pose','size_m','corners_m')}
    u.update(lower_m=lo.tolist(),upper_m=hi.tolist())
    extension=dict(grown=True,points=int(owned.sum()),previous_outer_m=previous,outer_m=hi[2],
        cap_m=float(half[2]+TARGET_PLANE_BAND_M),basis=SEAM_BAND_OWNERSHIP_BASIS,record=record)
    for interval in u['intervals']:
        if interval['axis']==2 and interval['side']==1:
            interval['seam_band_front_extension']=extension;interval['outer_m']=hi[2]
            interval['interval_m']=sorted([interval['measured_m'],hi[2]])
    return extension


def infer_supports(observation,result,boxes,unresolved,site,geometry,world_points,valid,outside_ignored=()):
    """Return source-bound support bodies and explicit rejected associations.

    The upper envelope may be a MEASURED_BOUNDARY_INTERVALS envelope; its
    bottom is then set (in place) to the support plane. User decision
    2026-11-20: the upper carton's visible face decides the seam band. The
    plane is the upper measured bottom moved down by that edge's direct
    boundary pad (one pixel footprint plus the depth-noise allowance), or the
    seam line minus its uncertainty where the seam policy bounded that edge,
    whichever is lower. The lower visible-face top is limited by occlusion
    under the upper's front edge (field frames: 9.6-11.3 mm below the upper
    bottom); it only checks consistency and no longer lowers the plane.
    Returns in the seam band above the plane inside the upper envelope are
    the upper's (site_scene.stack_seam_band_claims); below it, the lower's.
    """
    from .site_scene import TARGET_PIXEL_BAND_PX,TARGET_PLANE_BAND_M,SUPPORT_MIN_POINTS,SUPPORT_BELOW_M,SUPPORT_ABOVE_M,NEAR_TARGET_M
    resting=resting_policy(geometry)
    front_setting=support_front_policy(geometry)
    if resting is not None:
        return general_supports(observation,result,boxes,unresolved,site,world_points,valid,outside_ignored,resting,
                                front_setting=front_setting)
    setting=policy(geometry)
    if setting is None:return {},[]
    effective,counting=effective_instances(result.masks,outside_ignored)
    boxes=[b for b in boxes if b['detection_index'] in effective]
    unresolved=[u for u in unresolved if u['detection_index'] in effective]
    if len(boxes)!=1 or not unresolved:
        return {},[dict(status='NOT_APPLIED',reason='CONFIRMATION_ONLY_COVERS_TWO_CARTON_STACK',instances=counting,
                        effective_instances=effective)]
    upper=boxes[0]
    def reject(reason,lower=None,**detail):
        return {},[dict(status='NOT_APPLIED',reason=reason,upper_id=upper['id'],
                        lower_index=None if lower is None else lower['detection_index'],**detail)]
    kind=(upper.get('uncertainty') or {}).get('kind')
    if ((upper.get('uncertainty') and kind!='MEASURED_BOUNDARY_INTERVALS') or
        (upper.get('quality') or {}).get('all_dimensions_source') not in UPPER_MEASURED_SOURCES):
        return reject('MEASURED_UPPER_BOTTOM_AND_RELIABLE_LOWER_FACE_REQUIRED')
    T,R,half,axis,side,normal=_measured_frame(upper)
    if normal[2]<np.cos(np.deg2rad(10)):
        return reject('UPPER_BOTTOM_NOT_WITHIN_EXISTING_SUPPORT_ORIENTATION_RANGE')
    # The upper's own pixels: a nested difference fit excludes its children.
    upper_mask=np.asarray(result.masks[upper['detection_index']],bool).copy()
    fit=upper.get('instance_fit') or {}
    if fit.get('used')=='DIFFERENCE_MASK':
        for child in fit.get('excluded',[]):upper_mask&=~np.asarray(result.masks[child['detection_index']],bool)
    band=cv2.dilate(upper_mask.astype('uint8'),np.ones((2*TARGET_PIXEL_BAND_PX+1,)*2,'uint8')).astype(bool)
    local=(world_points-T[:3,3])@R;planar=[i for i in range(3) if i!=axis]
    measured_bottom=float(normal@T[:3,3]-half[axis]);distance=world_points@normal-measured_bottom
    # Same column: the lower is the one unresolved instance with a same-frame
    # interface at the upper's bottom; other instances (elsewhere in view)
    # neither block nor join the confirmed two-carton relation.
    # A support is under the upper: its interface returns lie within the upper
    # measured footprint (plus the measured extent pad), not merely within the
    # 60 mm neighbourhood (field 9b51a37e: a black object behind the upper's
    # corner gave 90 such points and made the lower "ambiguous").
    under,footprint=under_upper_footprint(upper,local,R,half,planar)
    interfaces={}
    for u in unresolved:
        m=np.asarray(result.masks[u['detection_index']],bool)
        interfaces[u['detection_index']]=int((m&band&valid&under&(distance>=-SUPPORT_BELOW_M)&
                                              (distance<=SUPPORT_ABOVE_M+SUPPORT_BELOW_M)).sum())
    lowers=[u for u in unresolved if interfaces[u['detection_index']]>=SUPPORT_MIN_POINTS]
    if not lowers:return reject('NO_SAME_FRAME_SUPPORT_INTERFACE',interface_points_by_instance=interfaces)
    if len(lowers)>1:return reject('AMBIGUOUS_STACK_LOWER_MORE_THAN_ONE_INTERFACE',interface_points_by_instance=interfaces)
    lower=lowers[0];e=lower.get('evidence') or {};face=e.get('observed_face')
    def reject(reason,_lower=lower,**detail):
        return {},[dict(status='NOT_APPLIED',reason=reason,upper_id=upper['id'],lower_index=_lower['detection_index'],**detail)]
    if not face:return reject('MEASURED_UPPER_BOTTOM_AND_RELIABLE_LOWER_FACE_REQUIRED')
    if abs(normal@np.asarray(face['normal']))>np.sin(np.deg2rad(10)):
        return reject('LOWER_FACE_NOT_COMPATIBLE_WITH_STACK_SUPPORT_PLANE')
    lower_mask=np.asarray(result.masks[lower['detection_index']],bool)
    column=dict(lower_index=lower['detection_index'],interface_points_by_instance=interfaces,
                other_instances_not_in_column=[u['detection_index'] for u in unresolved if u is not lower])
    # Height estimates along the support normal.
    measured_bottom=float(normal@T[:3,3]-half[axis])
    estimates=dict(upper_measured_bottom=measured_bottom)
    from .measured_envelope import BOUNDARY_PIXEL_FOOTPRINTS,DEPTH_NOISE_ALLOWANCE_M
    bottom_interval=next((i for i in (upper.get('uncertainty') or {}).get('intervals',[])
                          if i['axis']==axis and i['side']==side),None)
    pixel_footprint=float(bottom_interval.get('pixel_footprint_m',0.)) if bottom_interval else 0.
    face_pad=BOUNDARY_PIXEL_FOOTPRINTS*pixel_footprint+DEPTH_NOISE_ALLOWANCE_M
    # Same bound as a direct depth boundary of that edge: lowest observed
    # face sample (the interval's measured position) plus the pad.
    lowest=(float(bottom_interval['measured_m']) if bottom_interval else side*half[axis])
    selected=dict(upper_visible_face_bottom_bound=float(normal@(T[:3,3]+R[:,axis]*(lowest+side*face_pad))))
    front=np.asarray(face['normal']);on_face=abs((world_points-np.asarray(face['center_m']))@front)<=TARGET_PLANE_BAND_M
    lower_face=lower_mask&~upper_mask&valid&on_face
    if int(lower_face.sum())>=SUPPORT_MIN_POINTS:
        estimates['lower_visible_top']=float(np.percentile(world_points[lower_face]@normal,LOWER_TOP_QUANTILE))
    if bottom_interval and bottom_interval['method']=='COPLANAR_SEAM_MASK_RGB_EDGE_POLICY':
        selected['seam_line_minus_uncertainty']=float(normal@(T[:3,3]+R[:,axis]*bottom_interval['outer_m']))
    estimates.update(selected)
    offset=min(selected.values())
    record_estimates=dict(estimates=estimates,selected_m=offset,selected_from=sorted(selected),
        upper_visible_face_pad_m=face_pad,spread_m=float(max(estimates.values())-min(estimates.values())))
    if estimates.get('lower_visible_top',-np.inf)-measured_bottom>SUPPORT_ABOVE_M:
        return reject('OBSERVED_LOWER_SURFACE_CONFLICTS_WITH_STACK_RELATION',**record_estimates)
    spread_limit=float(setting.get('max_height_spread_m',SUPPORT_BELOW_M))
    record_estimates['spread_limit_m']=spread_limit
    if setting.get('max_height_spread_m') is not None:record_estimates['spread_limit_basis']=setting['max_height_spread_basis']
    if record_estimates['spread_m']>spread_limit:
        return reject('STACK_SUPPORT_HEIGHT_ESTIMATES_DISAGREE',**record_estimates)
    support=np.asarray(face['center_m'])+np.asarray(face['support_points_uv_m'])@np.asarray([face['u'],face['v']])
    signed=support@normal-offset
    if signed.min()>=0:
        return reject('OBSERVED_LOWER_SURFACE_CONFLICTS_WITH_STACK_RELATION',min_below_plane_m=float(signed.min()),**record_estimates)
    distance=world_points@normal-offset
    joint=lower_mask&band&valid&under&(distance>=-SUPPORT_BELOW_M)&(distance<=SUPPORT_ABOVE_M+measured_bottom-offset)
    if int(joint.sum())<SUPPORT_MIN_POINTS:
        return reject('NO_SAME_FRAME_SUPPORT_INTERFACE',interface_points=int(joint.sum()),**record_estimates)
    # Full possible lower body: workspace AND inward side of its observed
    # front plane AND below the support plane. No depth/width guess.
    lo,hi=np.asarray(site['workspace_bounds_m'],float)
    A=list(np.eye(3))+list(-np.eye(3));b=list(hi)+list(-lo)
    A += [front,normal]
    b += [float(front@np.asarray(face['center_m'])+TARGET_PLANE_BAND_M),offset]
    vertices=intersect_vertices(A,b)
    x=front-normal*(normal@front);x/=np.linalg.norm(x)
    frame=np.column_stack((x,np.cross(normal,x),normal));v=vertices@frame
    low,high=v.min(0),v.max(0);high[2]=offset
    pose=np.eye(4);pose[:3,:3]=frame;pose[:3,3]=frame@((low+high)/2)
    body=dict(id=f"rgbd_confirmed_stack_support_{lower['detection_index']}_for_{upper['id']}",
        category='confirmed_stack_support',pose=pose.tolist(),size=(high-low).tolist(),
        supports_target_id=upper['id'],detection_index=lower['detection_index'],geometry_uncertain=True,
        support_plane=dict(normal_world=normal.tolist(),offset_m=offset),
        support_basis=setting['basis'],observation_id=observation.frame.observation_id)
    record=dict(status='APPLIED',upper_id=upper['id'],lower_index=lower['detection_index'],
        object_id=body['id'],basis=setting['basis'],plane=body['support_plane'],
        plane_source='UPPER_VISIBLE_FACE_BOTTOM_DIRECT_BOUND_OR_SEAM_PLUS_USER_CONFIRMED_STACK_TOPOLOGY',
        seam_band_ownership=dict(rule='RETURNS_INSIDE_UPPER_ENVELOPE_BETWEEN_PLANE_AND_UPPER_MEASURED_BOTTOM_ARE_UPPER',
            basis=SEAM_BAND_OWNERSHIP_BASIS,upper_index=upper['detection_index'],lower_index=lower['detection_index'],
            plane_m=offset,upper_measured_bottom_m=measured_bottom,band_top_m=measured_bottom+SUPPORT_ABOVE_M,
            normal_world=normal.tolist(),image_band_px=TARGET_PIXEL_BAND_PX),
        **record_estimates,instances=counting,column=column,
        interface_points=int(joint.sum()),interface_gap_m=[float(-distance[joint].max()),float(-distance[joint].min())],
        lower_front_max_above_plane_m=float(signed.max()),
        hidden_depth_measured=False,full_dimensions_m=None,carton_end_at_workspace_boundary_assumed=False,
        complete_static_domain_vertices=vertices.tolist(),support_penetration_limit_m=.0004,
        contact_permission_scope='THIS_TARGET_PAYLOAD_DURING_DETACH_ONLY_NO_ROBOT_OR_TOOL_EXCEPTION')
    apply_support_front(body,record,upper,A,b,vertices,normal,offset,front_setting,'LOWER_OBSERVED_FRONT_FACE_PLANE')
    if kind=='MEASURED_BOUNDARY_INTERVALS':
        try:clip_upper_bottom(upper,offset,dict(object_id=body['id'],**record_estimates))
        except ValueError as error:return reject(str(error),**record_estimates)
        record['upper_envelope_bottom_set_to_plane']=True
        # Seam-band returns the upper owns (user decision 2026-11-20) must be
        # inside its envelope: those just in front of the fitted face (bulged
        # bottom edge) grow the front, capped by the existing face band.
        labelled=np.zeros(valid.shape,bool)
        for m in result.masks:labelled|=np.asarray(m,bool)
        local=(world_points-T[:3,3])@R;lateral=[i for i in (0,1) if i!=axis]
        u=upper['uncertainty'];lo=np.asarray(u['lower_m']);hi=np.asarray(u['upper_m'])
        height=world_points@normal
        owned=(valid&band&(upper_mask|lower_mask|~labelled)&(height>=offset)&(height<=measured_bottom+SUPPORT_ABOVE_M)&
               np.all((local[...,lateral]>=lo[lateral])&(local[...,lateral]<=hi[lateral]),axis=-1)&(local[...,2]>=lo[2]))
        record['seam_band_front_extension']=contain_seam_band_front(upper,world_points,owned,dict(object_id=body['id']))
    return {lower['detection_index']:(body,record)},[record]


# ---------------------------------------------------------------------------
# General resting contact (user decision 2026-11-23, item 4). Stacking is the
# normal case, not a field confirmation of one two-carton column: every
# measured carton rests on whatever is directly under its measured bottom.
#
# * The support plane comes from the upper alone (its visible face bottom
#   bound, or the seam line minus its uncertainty), as in the confirmed stack;
#   the lower visible top is occlusion-limited and only checks conflict.
# * Every unresolved instance with same-frame interface returns under the
#   upper footprint (the upper's own pixels excluded) and a reliable face is a
#   lower: its complete possible body below the plane (workspace, inward of
#   its front plane) replaces its neighbour shadow and is a support of that
#   upper (payload contact during detach only, 0.4 mm penetration, as before).
#   Several lowers may support one upper; a lower supports one upper.
# * A measured carton lying under another measured carton is demoted to such
#   a lower before the scene is built (demote_resting_lowers): it cannot be
#   picked first, and its possible body is the support body.
# * A lower without a reliable face stays an ordinary neighbour.
# No spread limit, no single-column or single-lower requirement.
# ---------------------------------------------------------------------------

def resting_policy(geometry):
    value=(geometry or {}).get('resting_contact_policy')
    if value is None or (isinstance(value,dict) and value.get('mode')=='DISABLED'):return None
    if (not isinstance(value,dict) or value.get('mode')!='GENERAL_RESTING_CONTACT' or
        not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('RESTING_CONTACT_POLICY_INVALID')
    beside=value.get('lower_top_beside')
    if beside is not None and (beside!='SUPPORT_SURFACE' or not isinstance(value.get('lower_top_beside_basis'),str)
                               or not value['lower_top_beside_basis'].strip()):
        raise ValueError('RESTING_CONTACT_LOWER_TOP_BESIDE_INVALID')
    return dict(value)


def _measured_corners(box):
    from .geometry import corners
    m=box.get('measured_box') or box
    return corners(m['pose'],m['size_m'])


# User decision 2026-12-09 ("修这两处包络（下层顶边、并排侧边）"; field job 9bfd2c65 frames 49d029d7 / 7fae1edd and job
# 86949658 frame 3c51a1f4). Two reasons kept a lower carton under a measured upper a measured obstacle, so that its hidden top
# edge, completed at the carton type, reached 15-34 mm into the carton resting on it (GEOMETRY_UNCERTAINTY_OVERLAP_AT_REST)
# and the target order listed bottom-row cartons under the middle layer:
#   * a lone face (only its front measured: depth_measured False, 1 mm placeholder thickness) has a measured footprint 1-4 mm
#     deep: the horizontal footprint overlap > 3 mm never held for the carton standing on it a few cm behind its front;
#   * the measured boxes lean 2-5 deg (the 2.25 deg systematic roll of 12-08 and more): the lower's highest corner stood
#     8-15 mm above the upper's lowest corner although at the upper's centre the lower's top face is 4-20 mm below the
#     upper's bottom face (the 4 mm SUPPORT_ABOVE_M test compared opposite corners).
# ``geometry.resting_lower_policy {mode: LONE_FACE_ENVELOPE_FOOTPRINT_HEIGHTS_AT_UPPER_CENTRE, basis}`` (absent = unchanged):
# a lone face's footprint is its collision envelope's (the carton type's depth behind the face), and the lower's top face
# and the upper's bottom face are compared at the upper's measured centre (each face's own plane); the tolerances
# (SUPPORT_ABOVE_M 4 mm, SUPPORT_BELOW_M 15 mm against the lower's envelope top, the 3 mm footprint overlap) are unchanged.
# The target order's "carton resting on top" test uses the same footprint (continuous job).
RESTING_LOWER_MODE='LONE_FACE_ENVELOPE_FOOTPRINT_HEIGHTS_AT_UPPER_CENTRE'


def resting_lower_policy(geometry):
    value=(geometry or {}).get('resting_lower_policy')
    if value is None or (isinstance(value,dict) and value.get('mode')=='DISABLED'):return None
    if not isinstance(value,dict) or value.get('mode')!=RESTING_LOWER_MODE or not str(value.get('basis','')).strip():
        raise ValueError('RESTING_LOWER_POLICY_INVALID: {mode: '+RESTING_LOWER_MODE+', basis}')
    out=dict(mode=RESTING_LOWER_MODE,basis=str(value['basis']))
    side=value.get('side_by_side_top_difference_m')
    if side is not None:
        # side_by_side_top_difference_m (user 2026-12-18 "按这个改", field job d2897573 round 9, tree 20261218-f09c4b1:
        # three bottom cartons seen by their top faces only, tops at the same height, were chained as resting on each
        # other because a lone top face's measured bottom is its top): two measured cartons whose tops differ by less
        # than this are side by side, never one resting on the other (the smallest carton type is 113 mm tall).
        if (isinstance(side,bool) or not isinstance(side,(int,float)) or not 0<float(side)<=0.1
            or not str(value.get('side_by_side_basis','')).strip()):
            raise ValueError('RESTING_LOWER_SIDE_BY_SIDE_INVALID: side_by_side_top_difference_m in (0, 0.1] with side_by_side_basis')
        out.update(side_by_side_top_difference_m=float(side),side_by_side_basis=str(value['side_by_side_basis']))
    return out


def side_by_side_tops(setting,upper_top,lower_top):
    """True when resting_lower_policy.side_by_side_top_difference_m says the two tops are one layer."""
    side=(setting or {}).get('side_by_side_top_difference_m')
    return side is not None and abs(float(upper_top)-float(lower_top))<side


def lone_face(box):
    """Only the front face measured (no side): the measured depth is the 1 mm placeholder."""
    return (box.get('quality') or {}).get('depth_measured') is False


def resting_footprint_corners(box,setting):
    """Corners whose horizontal footprint the resting tests use: the measured box, or for a lone face under
    resting_lower_policy the collision envelope."""
    if setting is None or not lone_face(box):return _measured_corners(box)
    return np.asarray((box.get('collision_envelope') or box)['corners_m'],float)


def face_height(box,xy,top):
    """Height of the measured box's top (or bottom) face plane at the horizontal point xy (its own tilt)."""
    m=box.get('measured_box') or box
    T=np.asarray(m['pose'],float);h=np.asarray(m['size_m'],float)/2
    v=int(np.argmax(abs(T[2,:3])));axis=T[:3,v]*np.sign(T[2,v])
    p0=T[:3,3]+axis*h[v]*(1. if top else -1.)
    return float(p0[2]-(axis[0]*(xy[0]-p0[0])+axis[1]*(xy[1]-p0[1]))/axis[2])


def demote_resting_lowers(boxes,rejected,geometry):
    """Move measured cartons that lie under another measured carton to the
    unresolved list (reason RESTING_UNDER_RESOLVED_UPPER), keeping their face."""
    from .site_scene import SUPPORT_ABOVE_M,SUPPORT_BELOW_M,MEASURED_EXTENT_PAD_M
    if resting_policy(geometry) is None or len(boxes)<2:return boxes,rejected
    footprint=resting_lower_policy(geometry)
    demoted={}
    for lower in boxes:
        lc=_measured_corners(lower);envelope_top=float(np.asarray(lower['corners_m'])[:,2].max())
        lxy=resting_footprint_corners(lower,footprint)[:,:2]
        for upper in boxes:
            if upper is lower or upper['detection_index'] in demoted:continue
            uc=_measured_corners(upper);bottom=float(uc[:,2].min());lower_top=float(lc[:,2].max())
            if side_by_side_tops(footprint,uc[:,2].max(),lower_top):continue
            if footprint is not None:
                centre=np.asarray((upper.get('measured_box') or upper)['pose'],float)[:2,3]
                bottom=face_height(upper,centre,False);lower_top=face_height(lower,centre,True)
            overlap=np.all(np.minimum(lxy.max(0),uc[:,:2].max(0))-np.maximum(lxy.min(0),uc[:,:2].min(0))>MEASURED_EXTENT_PAD_M)
            if (overlap and lower_top<=bottom+SUPPORT_ABOVE_M and envelope_top>=bottom-SUPPORT_BELOW_M):
                face=dict(lower['faces'][0]);quality=lower.get('quality') or {}
                demoted[lower['detection_index']]=dict(detection_index=lower['detection_index'],reason='RESTING_UNDER_RESOLVED_UPPER',
                    evidence=dict(observed_face=face,resting_under=upper['id'],demoted_box_id=lower['id'],
                        demoted_measured_box=lower.get('measured_box'),demoted_envelope={k:lower[k] for k in ('pose','size_m')},
                        measurement_failure='RESTING_UNDER_RESOLVED_UPPER',measured_face_size_m=quality.get('measured_face_size_m'),
                        rule='LOWER_CANNOT_BE_PICKED_BEFORE_ITS_UPPER_ITS_POSSIBLE_BODY_IS_THE_SUPPORT_BODY',
                        **({} if footprint is None else dict(resting_lower=dict(footprint,
                            footprint='COLLISION_ENVELOPE' if lone_face(lower) else 'MEASURED_BOX',
                            lower_top_at_upper_centre_m=lower_top,upper_bottom_at_centre_m=bottom)))))
                break
    if not demoted:return boxes,rejected
    return ([b for b in boxes if b['detection_index'] not in demoted],
            sorted(list(rejected)+list(demoted.values()),key=lambda r:r['detection_index']))


def general_supports(observation,result,boxes,unresolved,site,world_points,valid,outside_ignored,setting,front_setting=None):
    from .site_scene import TARGET_PIXEL_BAND_PX,TARGET_PLANE_BAND_M,SUPPORT_MIN_POINTS,SUPPORT_BELOW_M,SUPPORT_ABOVE_M,MEASURED_EXTENT_PAD_M
    from .measured_envelope import BOUNDARY_PIXEL_FOOTPRINTS,DEPTH_NOISE_ALLOWANCE_M
    effective,counting=effective_instances(result.masks,outside_ignored)
    uppers=[b for b in boxes if b['detection_index'] in effective]
    candidates=[u for u in unresolved if u['detection_index'] in effective]
    labelled=np.zeros(valid.shape,bool)
    for m in result.masks:labelled|=np.asarray(m,bool)
    bodies={};records=[]
    def bottom_of(b):
        return float(_measured_corners(b)[:,2].min())
    for upper in sorted(uppers,key=lambda b:(-bottom_of(b),b['detection_index'])):
        def note(reason,lower=None,**detail):
            records.append(dict(status='NOT_APPLIED',reason=reason,rule='GENERAL_RESTING_CONTACT',upper_id=upper['id'],
                                lower_index=None if lower is None else lower['detection_index'],**detail))
        kind=(upper.get('uncertainty') or {}).get('kind')
        # Same eligibility as the confirmed stack: a measured box, with or
        # without measured boundary intervals (only those are clipped).
        if ((upper.get('uncertainty') and kind!='MEASURED_BOUNDARY_INTERVALS') or
            (upper.get('quality') or {}).get('all_dimensions_source') not in UPPER_MEASURED_SOURCES):
            note('MEASURED_UPPER_BOTTOM_REQUIRED');continue
        T,R,half,axis,side,normal=_measured_frame(upper)
        if normal[2]<np.cos(np.deg2rad(10)):note('UPPER_BOTTOM_NOT_WITHIN_EXISTING_SUPPORT_ORIENTATION_RANGE');continue
        upper_mask=np.asarray(result.masks[upper['detection_index']],bool).copy()
        fit=upper.get('instance_fit') or {}
        if fit.get('used')=='DIFFERENCE_MASK':
            for child in fit.get('excluded',[]):upper_mask&=~np.asarray(result.masks[child['detection_index']],bool)
        band=cv2.dilate(upper_mask.astype('uint8'),np.ones((2*TARGET_PIXEL_BAND_PX+1,)*2,'uint8')).astype(bool)
        local=(world_points-T[:3,3])@R;planar=[i for i in range(3) if i!=axis]
        measured_bottom=float(normal@T[:3,3]-half[axis]);distance=world_points@normal-measured_bottom
        under,footprint=under_upper_footprint(upper,local,R,half,planar)
        bottom_interval=next((i for i in (upper.get('uncertainty') or {}).get('intervals',[])
                              if i['axis']==axis and i['side']==side),None)
        pixel_footprint=float(bottom_interval.get('pixel_footprint_m',0.)) if bottom_interval else 0.
        face_pad=BOUNDARY_PIXEL_FOOTPRINTS*pixel_footprint+DEPTH_NOISE_ALLOWANCE_M
        lowest=(float(bottom_interval['measured_m']) if bottom_interval else side*half[axis])
        selected=dict(upper_visible_face_bottom_bound=float(normal@(T[:3,3]+R[:,axis]*(lowest+side*face_pad))))
        if bottom_interval and bottom_interval['method']=='COPLANAR_SEAM_MASK_RGB_EDGE_POLICY':
            selected['seam_line_minus_uncertainty']=float(normal@(T[:3,3]+R[:,axis]*bottom_interval['outer_m']))
        offset=min(selected.values())
        estimates=dict(upper_measured_bottom=measured_bottom,**selected)
        chosen=[]
        for lower in candidates:
            # User decision 2026-11-26 ("按此实现"): a lower carrying
            # several measured uppers gets one support body per upper (keyed by
            # lower index and upper id); the planner keeps, per target, only the
            # target's own body under it (shared_lower_world).
            if (lower['detection_index'],upper['id']) in bodies:continue
            lower_mask=np.asarray(result.masks[lower['detection_index']],bool)&~upper_mask
            interface=int((lower_mask&band&valid&under&(distance>=-SUPPORT_BELOW_M)&
                           (distance<=SUPPORT_ABOVE_M+SUPPORT_BELOW_M)).sum())
            if interface<SUPPORT_MIN_POINTS:
                # Recorded (was silent before 2026-11-26): which lower missed
                # the interface count, and with which footprint.
                note('INTERFACE_POINTS_BELOW_MINIMUM',lower,interface_points=interface,required_points=SUPPORT_MIN_POINTS,
                     footprint=footprint);continue
            face=(lower.get('evidence') or {}).get('observed_face')
            if not face:note('LOWER_WITHOUT_OBSERVED_FACE_REMAINS_NEIGHBOR',lower,interface_points=interface);continue
            front=np.asarray(face['normal'],float)
            # The complete possible body extends inward of the lower's front
            # face to the workspace limits. A face that is not upright (e.g. the
            # lower's top seen from above) cannot bound it away from the robot
            # (replay 8af1e4ef: a top face gave a body reaching base_link): the
            # front bound is then the vertical plane, normal to the upper's face
            # direction, through the lower's frontmost observed return (a carton
            # does not reach toward the camera past its visible front edge).
            upright=abs(normal@front)<=np.sin(np.deg2rad(10))
            front_bound=dict(kind='LOWER_OBSERVED_FRONT_FACE_PLANE')
            on_face=abs((world_points-np.asarray(face['center_m']))@front)<=TARGET_PLANE_BAND_M
            lower_face=lower_mask&valid&on_face;lower_estimates=dict(estimates)
            if int(lower_face.sum())>=SUPPORT_MIN_POINTS:
                lower_estimates['lower_visible_top']=float(np.percentile(world_points[lower_face]@normal,LOWER_TOP_QUANTILE))
            if lower_estimates.get('lower_visible_top',-np.inf)-measured_bottom>SUPPORT_ABOVE_M:
                note('OBSERVED_LOWER_SURFACE_CONFLICTS_WITH_STACK_RELATION',lower,estimates=lower_estimates);continue
            support=np.asarray(face['center_m'])+np.asarray(face['support_points_uv_m'])@np.asarray([face['u'],face['v']])
            signed=support@normal-offset
            # An upright lower face must reach below the plane. A lower seen
            # only from above is its top, i.e. the support surface itself (field
            # 9707b9cc, 2 mm above the conservative plane); its conflict test is
            # the lower-visible-top check above.
            if upright and signed.min()>=0:
                note('OBSERVED_LOWER_SURFACE_CONFLICTS_WITH_STACK_RELATION',lower,min_below_plane_m=float(signed.min()));continue
            d2=world_points@normal-offset
            joint=lower_mask&band&valid&under&(d2>=-SUPPORT_BELOW_M)&(d2<=SUPPORT_ABOVE_M+measured_bottom-offset)
            if int(joint.sum())<SUPPORT_MIN_POINTS:
                note('NO_SAME_FRAME_SUPPORT_INTERFACE',lower,interface_points=int(joint.sum()));continue
            lo,hi=np.asarray(site['workspace_bounds_m'],float)
            A=list(np.eye(3))+list(-np.eye(3));b=list(hi)+list(-lo)
            if upright:
                A+=[front,normal];b+=[float(front@np.asarray(face['center_m'])+TARGET_PLANE_BAND_M),offset]
            else:
                toward=R[:,2]-normal*(normal@R[:,2])
                if np.linalg.norm(toward)<.5:
                    note('LOWER_FACE_NOT_COMPATIBLE_WITH_STACK_SUPPORT_PLANE',lower,interface_points=interface);continue
                toward/=np.linalg.norm(toward)
                returns=world_points[np.asarray(result.masks[lower['detection_index']],bool)&valid]
                limit=float((returns@toward).max())+TARGET_PLANE_BAND_M
                A+=[toward,normal,front];b+=[limit,offset,float(front@np.asarray(face['center_m'])+TARGET_PLANE_BAND_M)]
                front_bound=dict(kind='FRONTMOST_OBSERVED_LOWER_RETURN_ALONG_UPPER_FACE_DIRECTION',normal_world=toward.tolist(),
                                 offset_m=limit,lower_face_plane_also_bounds=True)
            try:vertices=intersect_vertices(A,b)
            except ValueError as error:note(str(error),lower);continue
            x=(front if upright else toward);x=x-normal*(normal@x);x/=np.linalg.norm(x)
            frame=np.column_stack((x,np.cross(normal,x),normal));v=vertices@frame
            vlow,vhigh=v.min(0),v.max(0);vhigh[2]=offset
            pose=np.eye(4);pose[:3,:3]=frame;pose[:3,3]=frame@((vlow+vhigh)/2)
            body=dict(id=f"rgbd_resting_support_{lower['detection_index']}_for_{upper['id']}",
                category='confirmed_stack_support',pose=pose.tolist(),size=(vhigh-vlow).tolist(),
                supports_target_id=upper['id'],detection_index=lower['detection_index'],geometry_uncertain=True,
                support_plane=dict(normal_world=normal.tolist(),offset_m=offset),
                support_basis=setting['basis'],observation_id=observation.frame.observation_id)
            record=dict(status='APPLIED',rule='GENERAL_RESTING_CONTACT',upper_id=upper['id'],lower_index=lower['detection_index'],
                object_id=body['id'],basis=setting['basis'],plane=body['support_plane'],
                plane_source='UPPER_VISIBLE_FACE_BOTTOM_DIRECT_BOUND_OR_SEAM_GENERAL_RESTING_CONTACT',
                seam_band_ownership=dict(rule='RETURNS_INSIDE_UPPER_ENVELOPE_BETWEEN_PLANE_AND_UPPER_MEASURED_BOTTOM_ARE_UPPER',
                    basis=SEAM_BAND_OWNERSHIP_BASIS,upper_index=upper['detection_index'],lower_index=lower['detection_index'],
                    plane_m=offset,upper_measured_bottom_m=measured_bottom,band_top_m=measured_bottom+SUPPORT_ABOVE_M,
                    normal_world=normal.tolist(),image_band_px=TARGET_PIXEL_BAND_PX),
                estimates=lower_estimates,selected_m=offset,selected_from=sorted(selected),upper_visible_face_pad_m=face_pad,
                spread_m=float(max(lower_estimates.values())-min(lower_estimates.values())),spread_limit_m=None,
                interface_points=int(joint.sum()),interface_gap_m=[float(-d2[joint].max()),float(-d2[joint].min())],footprint=footprint,
                lower_front_max_above_plane_m=float(signed.max()),instances=counting,
                hidden_depth_measured=False,full_dimensions_m=None,carton_end_at_workspace_boundary_assumed=False,
                complete_static_domain_vertices=vertices.tolist(),support_penetration_limit_m=.0004,front_bound=front_bound,
                contact_permission_scope='THIS_TARGET_PAYLOAD_DURING_DETACH_ONLY_NO_ROBOT_OR_TOOL_EXCEPTION')
            apply_support_front(body,record,upper,A,b,vertices,normal,offset,front_setting,front_bound['kind'])
            chosen.append((lower,body,record,lower_mask))
        if not chosen:
            note('NO_UNRESOLVED_INSTANCE_UNDER_UPPER_OBSERVED_SUPPORT_RULE_APPLIES');continue
        if kind!='MEASURED_BOUNDARY_INTERVALS':
            for lower,body,record,_ in chosen:bodies[(lower['detection_index'],upper['id'])]=(body,record);records.append(record)
            continue
        try:clip_upper_bottom(upper,offset,dict(object_ids=[c[1]['id'] for c in chosen],estimates=estimates,
                                                rule='GENERAL_RESTING_CONTACT'))
        except ValueError as error:
            for lower,_,_,_ in chosen:note(str(error),lower)
            continue
        lowers_mask=np.zeros(valid.shape,bool)
        for _,_,_,m in chosen:lowers_mask|=m
        local=(world_points-T[:3,3])@R;lateral=[i for i in (0,1) if i!=axis]
        u=upper['uncertainty'];lo=np.asarray(u['lower_m']);hi=np.asarray(u['upper_m'])
        height=world_points@normal
        owned=(valid&band&(upper_mask|lowers_mask|~labelled)&(height>=offset)&(height<=measured_bottom+SUPPORT_ABOVE_M)&
               np.all((local[...,lateral]>=lo[lateral])&(local[...,lateral]<=hi[lateral]),axis=-1)&(local[...,2]>=lo[2]))
        extension=contain_seam_band_front(upper,world_points,owned,dict(object_ids=[c[1]['id'] for c in chosen]))
        for lower,body,record,_ in chosen:
            record['upper_envelope_bottom_set_to_plane']=True;record['seam_band_front_extension']=extension
            bodies[(lower['detection_index'],upper['id'])]=(body,record);records.append(record)
    return bodies,records


def lower_indices(bodies):
    """Detection indices of the lowers represented by support bodies (any key form)."""
    return {body['detection_index'] for body,_ in bodies.values()}


def shared_lower_world(world,target,boxes,planes,setting=None):
    """The planning world of ``target`` where a lower carries several measured uppers.

    User decision 2026-11-26 ("按此实现"): every upper resting on the same
    lower has its own support body (and interface / beside pieces). While
    ``target`` is searched, its own body is its support plane (unchanged
    rule); a body or piece of the same lower bound to another measured upper
    B is kept only on B's side - of the target's adjacent contact plane facing
    B when they touch, otherwise of the target envelope's lateral side facing
    B - and never reaches under the target. Where it reaches that boundary it
    is the target's adjacent contact there, exactly like a touching
    neighbour (2026-11-24 rule, adjacent_contact._clip_to_plane): only the
    attached payload, only at detach, may touch it, no corner more than
    0.4 mm past the plane; robot and tool keep the full clearance. Farther
    pieces stay ordinary obstacles. Returns (world, records); the input world
    itself when nothing applies.
    """
    from .adjacent_contact import _vertices,_sides,_clip_to_plane,separating_side
    own={o['detection_index'] for o in world if o.get('category')=='confirmed_stack_support'
         and o.get('supports_target_id')==target['id'] and 'detection_index' in o}
    others={b['id']:b for b in boxes if b['id']!=target['id']}
    if not own or not others:return world,[]
    T=rigid(target['pose']);half=np.asarray(target['size_m'],float)/2;centre=T[:3,3]
    vertical,sides=_sides(T);axis=sides[0][0]
    mine=[p for p in planes or () if p['target_id']==target['id']]
    basis='User decision 2026-11-26 "按此实现" (shared lower carton)'
    contact=dict(setting or {},basis=(setting or {}).get('basis') or basis)
    def boundary(upper):
        c=np.asarray(upper['corners_m'],float).mean(0)
        # shared_lower_side (user 2026-12-23): a top-bound target takes the side that really faces the other upper.
        found=separating_side(T,half,upper['corners_m']) if (setting or {}).get('shared_lower_side') else None
        for plane in mine:
            if found is not None and (plane['axis'],plane['side'])!=(found[0],int(found[1])):continue
            if float(np.asarray(plane['normal_world'],float)@c)<plane['offset_m']:return plane,'ADJACENT_CONTACT_PLANE'
        a,sign=(axis,1. if float(T[:3,axis]@(c-centre))>=0 else -1.) if found is None else found[:2]
        n=-sign*T[:3,a];point=centre+T[:3,a]*sign*half[a]
        return (dict(target_id=target['id'],axis=a,side=int(sign),normal_world=n.tolist(),offset_m=float(n@point)),
                'TARGET_ENVELOPE_LATERAL_SIDE' if found is None else 'TARGET_ENVELOPE_SIDE_FACING_THE_OTHER_UPPER')
    out=[];records=[]
    for o in world:
        upper=others.get(o.get('supports_target_id'))
        if (o.get('category')!='confirmed_stack_support' or upper is None or o.get('detection_index') not in own):
            out.append(o);continue
        plane,source=boundary(upper);n=np.asarray(plane['normal_world'],float);d=float(plane['offset_m'])
        v=_vertices(o)
        record=dict(object_id=o['id'],lower_index=o['detection_index'],bound_to=upper['id'],target=target['id'],
                    boundary=source,normal_world=n.tolist(),offset_m=d,beyond_boundary_m=float((v@n).max())-d)
        if float((v@n).min())>=d:
            records.append(dict(record,result='REMOVED_ENTIRELY_ON_TARGET_SIDE'));continue
        clipped=_clip_to_plane(o,plane,target,o['id']+'_adj_for_'+target['id'],contact)
        if clipped is None:
            # Farther than the band on the other upper's side, or not beside
            # the target envelope on the other two axes: an ordinary obstacle.
            out.append(o);continue
        obj=dict(clipped[0],detection_index=o['detection_index'],shared_lower_clip=dict(record,basis=basis))
        out.append(obj);records.append(dict(record,result='ADJACENT_CONTACT_ON_OTHER_UPPER_SIDE',object=obj['id'],
                                            clipped_m=clipped[1]['clipped_m'],extended_m=clipped[1]['extended_m']))
    if not records:return world,[]
    return out,records
