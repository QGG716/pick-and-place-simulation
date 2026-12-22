"""Task-local RGB-D collision scene in confirmed base coordinates.

Unknown voxels are occupied unless explicitly cleared by the user's field
confirmation. Neither that policy nor measured clear volumes erase observed
obstacles. A separate hash-bound user-confirmed artefact list may exclude
unclaimed returns only inside its named original volumes. No simulation world
is imported.

Near a reconstructed target, coarse grid cells are not allowed to manufacture
volume that was never measured: the target's own observed plane (including
pixels SAM missed at its border) belongs to the target envelope, mixed depth
pixels at the target's depth breaks are sensor artefacts, and remaining real
points use their measured extent instead of a whole 40 mm cell. The surface
observed directly below a target becomes one explicit support object whose
top is bound to the envelope bottom, so the existing detach-only payload/support
rule can apply; it never exempts robot or tool links.
"""
from itertools import product
import json
from pathlib import Path
import cv2
import numpy as np
from ..coordinates import rigid
from ..detection import metric_points
from .geometry import transform, obb_overlap_depth
from .. import timing

# Target-local scene rules (metres / pixels). Plane band is several times the
# recorded RANSAC RMS; the pixel band only reaches SAM border misses.
TARGET_PLANE_BAND_M=.004
TARGET_PIXEL_BAND_PX=15
ENVELOPE_CONTAINMENT_M=.002
FLYING_DEPTH_JUMP_M=.012
NEAR_TARGET_M=.06
MEASURED_EXTENT_PAD_M=.003
SUPPORT_BELOW_M=.015
SUPPORT_ABOVE_M=.004
SUPPORT_MIN_POINTS=30
SUPPORT_MIN_THICKNESS_M=.005
# A near-target run whose measured-extent box reaches a target's vicinity
# envelope is re-emitted as boxes over these sub-cells, each covering only
# its own measured points (+ pad), so one 4 cm cell's L-shaped point set no
# longer fills the empty corner that reaches into the envelope.
NEAR_TARGET_SUBCELL_M=.01
# Refinement changes representation, never the native pair clearance. Include
# separated runs too: an L-shaped cloud's bounding box can manufacture a tiny
# positive gap without intersecting the payload. Retain every point and pad.
# Every near-target run (within NEAR_TARGET_M of an envelope) is refined: the
# tool's off-face cups hang over neighbours there, and a whole world-aligned
# cell overshoots a rotated face by up to ~25 mm (field 7fc259a5: lips of the
# lower cup row against a coarse cell of the lower carton, real gap ~15 mm).
NEAR_TARGET_REFINE_GAP_M=NEAR_TARGET_M


def user_cleared_unknown(c):
    policy=c.get('unknown_policy')
    if policy=='OCCUPIED':return False
    if policy=='USER_CONFIRMED_CLEAR':
        basis=c.get('unknown_clearance_basis')
        if isinstance(basis,str) and basis.strip():return True
        raise ValueError('UNKNOWN_CLEARANCE_FIELD_BASIS_REQUIRED')
    raise ValueError('UNKNOWN_SPACE_POLICY_INVALID')


def target_envelope_points_assigned(c):
    """Whether unclaimed measured points inside a target's own envelope join the target.

    OBSTACLE (default) keeps them as world obstacles. TARGET_USER_CONFIRMED
    assigns them to the target only with a recorded field basis: the user has
    confirmed such points as false obstacles (e.g. box-edge pixels just outside
    the SAM mask). Points outside the envelope are never affected.
    """
    policy=c.get('target_envelope_points','OBSTACLE')
    if policy=='OBSTACLE':return False
    if policy=='TARGET_USER_CONFIRMED':
        basis=c.get('target_envelope_points_basis');margin=c.get('target_envelope_points_margin_m',0.)
        if not isinstance(basis,str) or not basis.strip():raise ValueError('TARGET_ENVELOPE_POINTS_FIELD_BASIS_REQUIRED')
        if not isinstance(margin,(int,float)) or not 0<=margin<=.02:raise ValueError('TARGET_ENVELOPE_POINTS_MARGIN_INVALID')
        return True
    raise ValueError('TARGET_ENVELOPE_POINTS_POLICY_INVALID')


def load_site(path):
    c=json.loads(Path(path).read_text())
    if c.get('schema')!='eco65_real_site_v1' or c.get('frame')!='base_link':
        raise ValueError('REAL_SITE_BASE_LINK_CONFIG_REQUIRED')
    lo,hi=np.asarray(c['workspace_bounds_m'],float)
    cell=float(c['voxel_m'])
    if (lo.shape!=(3,) or not np.isfinite([lo,hi]).all() or np.any(hi<=lo)
            or not .005<=cell<=.08 or np.prod(np.ceil((hi-lo)/cell))>300000):
        raise ValueError('INVALID_BOUNDED_SITE_WORKSPACE')
    user_cleared_unknown(c);target_envelope_points_assigned(c)
    from .pointcloud_artifacts import load_manifest
    load_manifest(c)
    ids=set()
    for b in c.get('fixed_obstacles',[]):
        if b['id'] in ids or not b.get('measurement_basis'):raise ValueError('SITE_OBSTACLE_ID_OR_MEASUREMENT_REQUIRED')
        ids.add(b['id']);rigid(b['pose'])
        if np.asarray(b['size_m']).shape!=(3,) or not np.isfinite(b['size_m']).all() or min(b['size_m'])<=0:
            raise ValueError('INVALID_SITE_BOX_SIZE')
    for r in c.get('measured_clear_regions',[]):
        a,b=np.asarray(r['bounds_m'],float)
        if not r.get('measurement_basis') or not np.isfinite([a,b]).all() or np.any(a>=b):
            raise ValueError('BLIND_CLEAR_VOLUME_REQUIRES_FIELD_MEASUREMENT')
    receiver=c.get('receiver')
    if receiver:
        if not receiver.get('support_ids') or not set(receiver['support_ids'])<=ids or not receiver.get('measurement_basis'):
            raise ValueError('RECEIVER_MUST_BIND_MEASURED_SITE_SUPPORT')
        a,b=np.asarray(receiver['bounds_m'],float)
        if not np.isfinite([a,b]).all() or np.any(a>=b) or not 0<=receiver.get('margin_m',.003)<.1:
            raise ValueError('INVALID_RECEIVER_BOUNDS')
    c['config_path']=str(Path(path).resolve())
    return c


def _box(ident,lo,hi,category):
    T=np.eye(4);T[:3,3]=(lo+hi)/2
    return dict(id=ident,pose=T.tolist(),size=(hi-lo).tolist(),category=category)


import contextvars as _contextvars
# scene_build_implementation PYTHON_FAST (round 4 task 2.3): {(id(points), pose bytes): local} for one build_scene call.
_LOCAL_CACHE=_contextvars.ContextVar('scene_envelope_local_cache',default=None)


def _envelope_local(box,points):
    cache=_LOCAL_CACHE.get()
    if cache is not None:
        pose=np.asarray(box['pose'],float)
        key=(id(points),points.shape,pose.tobytes())
        hit=cache.get(key)
        if hit is not None and hit[0] is points:return hit[1]
        local=transform(np.linalg.inv(pose),points.reshape(-1,3)).reshape(points.shape)
        local.setflags(write=False)   # shared by later callers: never modified in place
        cache[key]=(points,local)
        return local
    return transform(np.linalg.inv(np.asarray(box['pose'],float)),points.reshape(-1,3)).reshape(points.shape)


SILHOUETTE_ARTIFACT_PX=14   # same outer limit as the 7-14 px fattening band
SILHOUETTE_ARTIFACT_BASIS='USER_DECISION_2026_11_21_SILHOUETTE_FRONT_DEPTH_RAMP_IS_STEREO_ARTIFACT'


def own_mask_claim_policy(geometry):
    """User decisions 2026-11-23 (general resting contact, tape): a measured
    carton's own SAM mask outranks an overlapping UNRESOLVED instance mask
    (a duplicate parent containing it, a nested sub-part such as a tape or
    label region), and its own-mask returns stay connected across no-return
    pixels of its own mask (tape, grazing top face). Another measured carton's
    mask is never overridden; outside the envelope nothing changes."""
    value=(geometry or {}).get('own_mask_claim_policy')
    if value is None or (isinstance(value,dict) and value.get('mode')=='DISABLED'):return None
    if (not isinstance(value,dict) or value.get('mode')!='OWN_MASK_FIRST_BRIDGE_NO_RETURN' or
        not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('OWN_MASK_CLAIM_POLICY_INVALID')
    return dict(value)


def _target_claims(box,mask,valid,world_points,jump,shared=None,colour=None,no_return=None,face_band_valid=None):
    """Pixels owned by one target, and mixed pixels at its depth breaks.

    Owned: inside the measured box and either in the SAM mask, on
    the target's own observed plane, or on a side plane through a visible patch
    edge, within a small image band around the mask. Other points (neighbors,
    supports, occluders) are retained.
    Flying: depth-discontinuous pixels in the band; a real obstacle keeps its
    depth-continuous interior pixels and therefore its voxel.
    """
    from .measured_envelope import measured_geometry,own_connected_surface
    envelope=box
    box=box.get('observed_side_geometry') or measured_geometry(box)
    half=np.asarray(box['size_m'],float)/2
    contained=np.all(abs(_envelope_local(box,world_points))<=half+ENVELOPE_CONTAINMENT_M,axis=-1)
    kernel=np.ones((2*TARGET_PIXEL_BAND_PX+1,)*2,np.uint8)
    band=cv2.dilate(mask.astype(np.uint8),kernel).astype(bool)
    observed=[f for f in box['faces'] if f.get('observed')]
    visibility_bound=box.get('uncertainty',{}).get('bound_method')=='RGBD_VISIBILITY_INTERVALS'
    on_plane=np.zeros(valid.shape,bool);on_side=np.zeros(valid.shape,bool)
    for face in observed:
        offset=world_points-np.asarray(face['center_m'])
        distance=offset@np.asarray(face['normal'])
        on_plane |= abs(distance)<=TARGET_PLANE_BAND_M
        if visibility_bound:continue  # A partial patch edge is not a side plane.
        # The carton's own side faces: perpendicular planes through the visible
        # patch edges, behind the face, within the other patch extent.
        coords=[offset@np.asarray(face[a]) for a in ('u','v')];half_patch=np.asarray(face['size_m'])/2
        for i in range(2):
            along=abs(coords[1-i])<=half_patch[1-i]+TARGET_PLANE_BAND_M
            on_side |= along&(distance<=TARGET_PLANE_BAND_M)&(abs(abs(coords[i])-half_patch[i])<=TARGET_PLANE_BAND_M)
    # The target's own plane may bulge a few millimetres past the fitted face
    # (cardboard) or continue past SAM's border; both stay within the band.
    loose=np.all(abs(_envelope_local(box,world_points))<=half+TARGET_PLANE_BAND_M,axis=-1)
    in_mask=valid&mask&contained
    surface=valid&band&loose&on_plane&~in_mask
    side=valid&band&contained&on_side&~in_mask&~surface
    # User confirmation 2026-11-20: own-mask returns depth-connected to the
    # measured surface are the carton itself; inside its collision envelope
    # (which conservative_envelope grew to contain them) they are its own.
    own=np.zeros(valid.shape,bool);extra=np.zeros(valid.shape,bool)
    if (envelope.get('uncertainty') or {}).get('kind')=='MEASURED_BOUNDARY_INTERVALS':
        inside=np.all(abs(_envelope_local(envelope,world_points))<=np.asarray(envelope['size_m'],float)/2+1e-9,axis=-1)
        # valid already excludes other instances for these envelopes.
        # Inside the already bounded envelope the own mask needs no depth-jump
        # cut (that cut only keeps background bleed from growing the envelope).
        # shared: pixels also labelled by another instance that carry this
        # carton's own face colour (user decisions 2026-11-20: own returns
        # depth-connected to the faces are the carton; RGB colour separates
        # the carton from its surroundings). Other-coloured pixels stay out.
        extra=np.zeros(valid.shape,bool) if shared is None else np.asarray(shared,bool)
        bridge=np.zeros(valid.shape,bool) if no_return is None else np.asarray(no_return,bool)&mask
        own=((own_connected_surface((valid|extra)&band&~jump,in_mask)|
              (own_connected_surface((valid|extra|bridge)&mask,in_mask)&(valid|extra)))
             &inside&~in_mask&~surface&~side)
    if face_band_valid is not None and (envelope.get('uncertainty') or {}).get('kind')=='MEASURED_BOUNDARY_INTERVALS':
        # own_mask_claim_policy (2026-11-23), silhouette fattening confirmed
        # 2026-11-20 (7-14 px): returns ON the measured front-face plane band,
        # within SILHOUETTE_ARTIFACT_PX of the mask, inside the envelope and not
        # another measured carton's pixel are this carton's face. The envelope
        # itself stays the obstacle/payload, so no collision check is reduced.
        near_mask=cv2.distanceTransform((~mask).astype(np.uint8),cv2.DIST_L2,5)<=SILHOUETTE_ARTIFACT_PX
        local=_envelope_local(box,world_points)
        with np.errstate(invalid='ignore'):on_front=abs(local[...,2]-half[2])<=TARGET_PLANE_BAND_M
        inside_env=np.all(abs(_envelope_local(envelope,world_points))<=np.asarray(envelope['size_m'],float)/2+1e-9,axis=-1)
        face_fat=np.asarray(face_band_valid,bool)&near_mask&on_front&inside_env&~in_mask&~surface&~side&~own
        own=own|face_fat
    # Mixed pixels at depth breaks in the band, including those shared with
    # another instance under the colour/fattening rule above.
    flying=(valid|extra)&band&jump&~in_mask&~surface&~side&~own
    # User decision 2026-11-21 (field 8b97fcd2): at the silhouette the stereo
    # depth can ramp up to ~14 mm IN FRONT of the fitted face, onto pixels the
    # RGB shows as background. Removed only when ALL hold: within 14 px of the
    # mask boundary (either side), more than the 4 mm face band in front of
    # the measured front face, depth-continuous with the measured face (no
    # 12 mm jump), not another instance's pixel, and - outside the mask - not
    # of the carton's own face colour. Anything else stays an obstacle.
    artifact=np.zeros(valid.shape,bool)
    if (envelope.get('uncertainty') or {}).get('kind')=='MEASURED_BOUNDARY_INTERVALS' and colour is not None:
        edge=mask&~cv2.erode(mask.astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool)
        near_edge=cv2.distanceTransform((~edge).astype(np.uint8),cv2.DIST_L2,5)<=SILHOUETTE_ARTIFACT_PX
        local=_envelope_local(box,world_points)
        with np.errstate(invalid='ignore'):front=local[...,2]-half[2]>TARGET_PLANE_BAND_M
        candidate=valid&near_edge&front&(mask|~np.asarray(colour,bool))&~in_mask&~surface&~side&~own
        connected=own_connected_surface((valid&near_edge&~jump)|in_mask,in_mask)
        artifact=candidate&connected&~flying
    flying|=artifact
    return in_mask|surface|side|own,flying,dict(mask_points_claimed=int(in_mask.sum()),
        own_connected_points_claimed=int(own.sum()),
        shared_instance_points_claimed=int((own&extra).sum()),
        silhouette_front_artifact_points_removed=int(artifact.sum()),
        silhouette_front_artifact_basis=SILHOUETTE_ARTIFACT_BASIS if artifact.any() else None,
        border_surface_points_claimed=int(surface.sum()),side_face_points_claimed=int(side.sum()),
        flying_points_removed=int(flying.sum()))


# scene_build_implementation PYTHON_FAST (round 4 task 2.3): every pixel _target_claims can return lies within
# TARGET_PIXEL_BAND_PX (dilated band) or SILHOUETTE_ARTIFACT_PX (near mask / near mask edge) of the mask, and every
# step is pixelwise (the same numpy kernels for a crop at least 2 x 2: checked bitwise), a dilation / distance
# transform whose result inside the crop only depends on pixels inside it when the mask lies at least the band
# away from the crop edge, or a 4-connected component of pixels inside the band. So it runs on the mask's bounding
# box grown by ROI_MARGIN_PX and its outputs go back into full-size arrays (zero elsewhere).
ROI_MARGIN_PX=max(TARGET_PIXEL_BAND_PX,SILHOUETTE_ARTIFACT_PX)+2


def _target_claims_roi(box,mask,valid,world_points,jump,shared=None,colour=None,no_return=None,face_band_valid=None):
    mask=np.asarray(mask,bool);ys,xs=np.nonzero(mask)
    h,w=mask.shape
    if not len(ys):return _target_claims(box,mask,valid,world_points,jump,shared,colour,no_return,face_band_valid)
    y0=max(0,int(ys.min())-ROI_MARGIN_PX);y1=min(h,int(ys.max())+ROI_MARGIN_PX+1)
    x0=max(0,int(xs.min())-ROI_MARGIN_PX);x1=min(w,int(xs.max())+ROI_MARGIN_PX+1)
    if y1-y0<2 or x1-x0<2:return _target_claims(box,mask,valid,world_points,jump,shared,colour,no_return,face_band_valid)
    cut=lambda a:None if a is None else np.asarray(a)[y0:y1,x0:x1]
    owned_c,flying_c,counts=_target_claims(box,cut(mask),cut(valid),np.ascontiguousarray(world_points[y0:y1,x0:x1]),cut(jump),
                                           cut(shared),cut(colour),cut(no_return),cut(face_band_valid))
    owned=np.zeros((h,w),bool);flying=np.zeros((h,w),bool)
    owned[y0:y1,x0:x1]=owned_c;flying[y0:y1,x0:x1]=flying_c
    return owned,flying,counts


def stack_seam_band_claims(boxes,stack_evidence,masks,available,world_points,evidence):
    """Returns of the seam band owned by the upper carton of a confirmed stack.

    Owned: valid, not yet claimed, inside the upper collision envelope (whose
    bottom is the stack support plane), at or below the upper measured bottom
    plus the support window, within the image band around the upper mask, and
    labelled by the upper or the lower instance of that stack or by no
    instance. Everything below the plane stays with the lower carton (its
    support body or ordinary obstacles); other instances are never claimed.
    """
    owned=np.zeros(available.shape,bool)
    labelled=np.zeros(available.shape,bool)
    for mask in masks:labelled|=np.asarray(mask,bool)
    for record in stack_evidence:
        rule=record.get('seam_band_ownership')
        if record.get('status')!='APPLIED' or not rule:continue
        box=next((b for b in boxes if b['id']==record['upper_id']),None)
        if box is None:continue
        upper=np.asarray(masks[rule['upper_index']],bool);lower=np.asarray(masks[rule['lower_index']],bool)
        band=cv2.dilate(upper.astype(np.uint8),np.ones((2*rule['image_band_px']+1,)*2,np.uint8)).astype(bool)
        half=np.asarray(box['size_m'],float)/2
        inside=np.all(abs(_envelope_local(box,world_points))<=half+1e-9,axis=-1)
        height=world_points@np.asarray(rule['normal_world'],float)
        seam=(available&band&inside&(height>=rule['plane_m'])&(height<=rule['band_top_m'])&
              (upper|lower|~labelled)&~owned)
        counts=dict(upper_instance=int((seam&upper).sum()),lower_instance=int((seam&lower&~upper).sum()),
                    unlabelled=int((seam&~labelled).sum()))
        record['seam_band_points_assigned_to_upper']=counts
        for item in evidence:
            if item.get('target_id')==box['id']:item['stack_seam_band_points_claimed']=counts
        owned|=seam
    return owned


def stack_pixels(masks,rule,labelled):
    """Upper-instance or unlabelled pixels within the upper mask's band."""
    upper=np.asarray(masks[rule['upper_index']],bool)
    near=cv2.dilate(upper.astype(np.uint8),np.ones((2*rule['image_band_px']+1,)*2,np.uint8)).astype(bool)
    return (upper|~labelled)&near


BESIDE_SUPPORT_LATERAL_M=NEAR_TARGET_M


def _beside_support_pieces(body,record,boxes,observed,available,lower):
    """User decision 2026-11-24 (general resting contact, lower_top_beside=
    SUPPORT_SURFACE): the supporting lower's top surface continuing beside the
    upper is the support surface, not an obstacle. Returns labelled by that
    lower, behind the upper's measured front-face plane, within
    BESIDE_SUPPORT_LATERAL_M of the upper's measured footprint and between
    SUPPORT_BELOW_M under the support plane and the upper measured bottom plus
    SUPPORT_ABOVE_M (the existing interface band) become 10 mm support pieces
    with their top exactly on the plane. The represented height there is lower
    by at most that band (recorded); robot and tool keep colliding with the
    pieces, only the attached payload at detach uses the support rule."""
    rule=record['seam_band_ownership'];n=np.asarray(rule['normal_world'],float);d=float(rule['plane_m'])
    upper=next((b for b in boxes if b['id']==record['upper_id']),None)
    if upper is None or not len(observed):return [],{}
    M=upper.get('measured_box') or upper
    T=np.asarray(M['pose'],float);half=np.asarray(M['size_m'],float)/2
    local=(observed-T[:3,3])@T[:3,:3]
    vertical=int(np.argmax(abs(T[:3,:3].T@n)));lateral=[i for i in (0,1) if i!=vertical]
    near=np.all(abs(local[:,lateral])<=half[lateral]+BESIDE_SUPPORT_LATERAL_M,axis=1)
    behind=local[:,2]<half[2]                       # behind the measured front-face plane (+Z)
    height=observed@n
    band=(height>=d-SUPPORT_BELOW_M)&(height<=float(rule['band_top_m']))
    chosen=np.flatnonzero(available&lower&near&behind&band)
    if not len(chosen):return [],dict(points=0)
    F=np.asarray(body['pose'],float)[:3,:3]
    pts_all=observed[chosen]@F
    groups=np.floor(pts_all[:,:2]/NEAR_TARGET_SUBCELL_M).astype(int)
    _,which=np.unique(groups,axis=0,return_inverse=True);which=which.ravel();pieces=[]
    for k in range(which.max()+1):
        member=chosen[which==k];pts=pts_all[which==k]
        lo=pts.min(0)-MEASURED_EXTENT_PAD_M;hi=pts.max(0)+MEASURED_EXTENT_PAD_M;hi[2]=d
        lo[2]=min(lo[2],d-SUPPORT_MIN_THICKNESS_M)
        pose=np.eye(4);pose[:3,:3]=F;pose[:3,3]=F@((lo+hi)/2)
        pieces.append((dict(id=f"{body['id']}_beside_{k}",category='confirmed_stack_support',pose=pose.tolist(),
            size=(hi-lo).tolist(),supports_target_id=body['supports_target_id'],detection_index=body['detection_index'],
            geometry_uncertain=True,support_plane=body['support_plane'],support_basis=body['support_basis'],
            observation_id=body['observation_id'],beside_piece_of=body['id']),np.isin(np.arange(len(observed)),member)))
    above=np.maximum(height[chosen]-d,0.)
    return pieces,dict(points=int(len(chosen)),pieces=len(pieces),max_represented_lower_by_m=float(above.max()),
        rule='LOWER_TOP_BESIDE_THE_UPPER_IS_THE_SUPPORT_SURFACE_TOP_AT_PLANE',lateral_m=BESIDE_SUPPORT_LATERAL_M,
        band_m=[-SUPPORT_BELOW_M,float(rule['band_top_m'])-d])


def _interface_support_pieces(body,record,boxes,observed,available,stack):
    """Stack returns directly under the upper envelope, at most SUPPORT_BELOW_M
    below the support plane, that the complete lower body does not enclose
    (its front is one fitted plane). Below the upper visible face is the lower
    (user decision 2026-11-20), so each 10 mm group becomes a support piece of
    the same confirmed support: oriented with the plane, top exactly on it,
    other sides at the measured extent pad. Robot and tool keep colliding
    with it; only the attached payload at detach uses the support rule."""
    rule=record['seam_band_ownership'];n=np.asarray(rule['normal_world'],float);d=float(rule['plane_m'])
    upper=next((b for b in boxes if b['id']==record['upper_id']),None)
    if upper is None or not len(observed):return []
    U=np.asarray(upper['pose'],float);half=np.asarray(upper['size_m'],float)/2
    vertical=int(np.argmax(abs(U[:3,:3].T@n)));lateral=[i for i in range(3) if i!=vertical]
    under=np.all(abs(((observed-U[:3,3])@U[:3,:3])[:,lateral])<=half[lateral],axis=1)
    below=d-observed@n
    chosen=np.flatnonzero(available&stack&under&(below>=0)&(below<=SUPPORT_BELOW_M))
    if not len(chosen):return []
    F=np.asarray(body['pose'],float)[:3,:3]            # x, y in the plane, z = normal
    local=observed[chosen]@F
    groups=np.floor(local[:,:2]/NEAR_TARGET_SUBCELL_M).astype(int)
    _,which=np.unique(groups,axis=0,return_inverse=True);which=which.ravel();pieces=[]
    for k in range(which.max()+1):
        member=chosen[which==k];pts=local[which==k]
        lo=pts.min(0)-MEASURED_EXTENT_PAD_M;hi=pts.max(0)+MEASURED_EXTENT_PAD_M;hi[2]=d
        lo[2]=min(lo[2],d-SUPPORT_MIN_THICKNESS_M)
        pose=np.eye(4);pose[:3,:3]=F;pose[:3,3]=F@((lo+hi)/2)
        piece=dict(id=f"{body['id']}_interface_{k}",category='confirmed_stack_support',pose=pose.tolist(),
            size=(hi-lo).tolist(),supports_target_id=body['supports_target_id'],detection_index=body['detection_index'],
            geometry_uncertain=True,support_plane=body['support_plane'],support_basis=body['support_basis'],
            observation_id=body['observation_id'],interface_piece_of=body['id'])
        mask=np.zeros(len(observed),bool);mask[member]=True;pieces.append((piece,mask))
    return pieces


def _cap_below_stack_plane(member,low,high,planes):
    """Top of a refined observed box whose points all lie under a confirmed
    stack support plane: its extent pad stops at that plane (where the upper
    payload rests), never below its own highest point. Returns the new z top."""
    top=float(high[2])
    for n,d,footprint in planes:
        if not np.all(member@n<=d):continue
        corners=np.array([[x,y] for x in (low[0],high[0]) for y in (low[1],high[1])])
        if not np.any(np.all((corners>=footprint[0])&(corners<=footprint[1]),axis=1)):continue
        plane_z=min((d-n[0]*x-n[1]*y)/n[2] for x,y in corners)
        top=min(top,max(plane_z,float(member[:,2].max())))
    return top


def _support_below(box,observed):
    """Observed surface directly under a target with a horizontal bottom.

    Returns (object, selected_point_mask, evidence) or (None, None, evidence).
    Its top equals the envelope bottom exactly so the native detach rule binds it.
    """
    T=np.asarray(box['pose'],float);R=T[:3,:3];half=np.asarray(box['size_m'],float)/2
    vertical=int(np.argmax(abs(R[2])))
    if abs(R[2,vertical])<np.cos(np.deg2rad(10)) or not len(observed):
        return None,None,dict(support='NONE_NO_HORIZONTAL_BOTTOM_OR_POINTS')
    # Same bottom value the planner uses to bind detach supports.
    bottom=float(np.asarray(box['corners_m'],float)[:,2].min())
    horizontal=[i for i in range(3) if i!=vertical]
    local=(observed-T[:3,3])@R
    near=np.all(abs(local[:,horizontal])<=half[horizontal]+NEAR_TARGET_M,axis=1)
    height=observed[:,2]
    # A plane measured during reconstruction (which already bounded the
    # envelope bottom) sets the window; its top noise band is absorbed.
    plane=(box.get('quality') or {}).get('observed_support_plane')
    level=plane['top_world_m'] if plane else bottom
    above=max(SUPPORT_ABOVE_M,4*plane['noise_m']) if plane else SUPPORT_ABOVE_M
    selected=near&(height>=level-SUPPORT_BELOW_M)&(height<=level+above)
    if selected.sum()<SUPPORT_MIN_POINTS:
        return None,None,dict(support='NONE_INSUFFICIENT_SUPPORT_POINTS',support_points=int(selected.sum()))
    axis=R[:,horizontal[0]].copy();axis[2]=0;axis/=np.linalg.norm(axis)
    frame=np.column_stack((axis,np.cross([0.,0.,1.],axis),[0.,0.,1.]))
    planar=(observed[selected]-T[:3,3])@frame
    lo=planar[:,:2].min(0)-MEASURED_EXTENT_PAD_M;hi=planar[:,:2].max(0)+MEASURED_EXTENT_PAD_M
    lowest=float(height[selected].min())-MEASURED_EXTENT_PAD_M
    thickness=max(bottom-lowest,SUPPORT_MIN_THICKNESS_M)
    pose=np.eye(4);pose[:3,:3]=frame
    pose[:3,3]=T[:3,3]+frame[:,:2]@((lo+hi)/2);pose[2,3]=bottom-thickness/2
    obj=dict(id='rgbd_support_'+box['id'],pose=pose.tolist(),size=[*(hi-lo).tolist(),thickness],category='observed_support')
    return obj,selected,dict(support=obj['id'],support_points=int(selected.sum()),
        points_above_envelope_bottom_clipped=int((height[selected]>bottom).sum()),
        top_world_m=bottom,measured_plane_top_world_m=plane['top_world_m'] if plane else None,
        support_top_below_measured_plane_m=float(plane['top_world_m']-bottom) if plane else None,
        envelope_bottom_tilt_rad=plane.get('tilt_rad') if plane else None,
        basis='OBSERVED_RGBD_SURFACE_BELOW_TARGET_TOP_BOUND_TO_ENVELOPE_BOTTOM')


def _project(points,k):
    from ..reference.camera_geometry import ProjectionInfo,opencv_brown_coefficients
    info=ProjectionInfo('realsense',k['width'],k['height'],k['fx'],k['fy'],k['ppx'],k['ppy'],
                        distortion=tuple(k['coeffs']),distortion_model=k['model'])
    coeff=(0.,)*5 if k['model']=='SYNTHETIC_PINHOLE' else opencv_brown_coefficients(info)
    K=np.array([[k['fx'],0,k['ppx']],[0,k['fy'],k['ppy']],[0,0,1.]])
    uv,_=cv2.projectPoints(points,np.zeros(3),np.zeros(3),K,np.asarray(coeff))
    return uv.reshape(-1,2)


def _voxel_grid(config):
    lo,hi=np.asarray(config['workspace_bounds_m'],float);cell=config['voxel_m']
    shape=np.ceil((hi-lo)/cell).astype(int);axes=[lo[i]+(np.arange(shape[i])+.5)*cell for i in range(3)]
    centers=np.stack(np.meshgrid(*axes,indexing='ij'),-1).reshape(-1,3)
    offsets=np.asarray(list(product((-.5,.5),repeat=3)))*cell
    vertices=centers[:,None,:]+offsets
    return lo,hi,cell,shape,centers,vertices


def _sensor_free(frame,W,centers,vertices,lap):
    C=np.linalg.inv(W)
    camera=transform(C,vertices.reshape(-1,3)).reshape(-1,8,3)
    uv=_project(camera.reshape(-1,3),frame.intrinsics).reshape(-1,8,2)
    lap('voxel_corner_projection',voxels=len(centers))
    # Full projected voxel footprint must have valid, continuous farther depth.
    # Check every pixel in its bounding rectangle via integral min queries;
    # using only 8 corners would miss an intervening obstacle or depth hole.
    h,w=frame.depth.shape;depth=frame.depth.astype(float)*frame.depth_scale_m
    bounds=np.c_[np.floor(uv.min(1)),np.ceil(uv.max(1))].astype(int)
    free=np.zeros(len(centers),bool)
    in_view=(camera[:,:,2].min(1)>.1)&(bounds[:,0]>=0)&(bounds[:,1]>=0)&(bounds[:,2]<w)&(bounds[:,3]<h)
    for i in np.flatnonzero(in_view):
        x0,y0,x1,y1=bounds[i];patch=depth[y0:y1+1,x0:x1+1]
        free[i]=bool(patch.size and patch.min()>camera[i,:,2].max()+.006)
    lap('free_space_voxel_loop',voxels_in_view=int(in_view.sum()))
    return free


# User decision 2026-12-14 "一是1-5都改" (item 5, the criterion change "恢复不出的检测改为点云障碍物，不再整帧作废";
# frame 930c593e of job 38a94eaa ended NO_COMPLETE_PLAN on UNBOUNDED_INSTANCE_GEOMETRY before any search):
# ``geometry.unmodeled_detection_policy {mode: RAY_SPAN_FROM_RING_DEPTH, ring_px, min_ring_points, margin_m, pixel_step,
# basis}`` (absent = unchanged). A detection that is neither a measured box nor otherwise represented and whose mask has
# no valid depth (NO_VALID_SURFACE_UNMODELED, which refuses the whole frame) is represented by its own camera rays:
# every pixel_step-th mask pixel's optical ray, sampled every half voxel from the nearest valid depth of the ring_px
# ring around the mask minus margin_m to its farthest plus the neighbour extrusion depth (the configured maximum
# carton extent); with fewer than min_ring_points ring returns the whole sensor range 0.1-3 m. The samples enter the
# neighbour shadow (static obstacle, not payload; measured boxes, robot-owned and sensor-free cells cut out as for
# every shadow) and the record says NO_DEPTH_RAY_SPAN_REPRESENTED, which counts as represented. It runs after
# no_depth_detection_policy (a ring wholly outside the workspace is outside and never reaches this). Values the
# implementer's.
UNMODELED_RAY_MODE='RAY_SPAN_FROM_RING_DEPTH'


def unmodeled_detection_policy(geometry):
    value=(geometry or {}).get('unmodeled_detection_policy')
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode')!=UNMODELED_RAY_MODE
            or set(value)-{'mode','ring_px','min_ring_points','margin_m','pixel_step','basis'}
            or type(value.get('ring_px',8)) is not int or not 2<=value.get('ring_px',8)<=20
            or type(value.get('min_ring_points',20)) is not int or not 5<=value.get('min_ring_points',20)<=500
            or type(value.get('margin_m',.05)) not in (int,float) or not 0<=value.get('margin_m',.05)<=.3
            or type(value.get('pixel_step',2)) is not int or not 1<=value.get('pixel_step',2)<=8
            or not str(value.get('basis','')).strip()):
        raise ValueError(f'UNMODELED_DETECTION_POLICY_INVALID: {{mode: {UNMODELED_RAY_MODE}, ring_px 2-20, min_ring_points 5-500, '
                         'margin_m 0-0.3, pixel_step 1-8, basis}')
    return dict(mode=UNMODELED_RAY_MODE,ring_px=value.get('ring_px',8),min_ring_points=value.get('min_ring_points',20),
                margin_m=float(value.get('margin_m',.05)),pixel_step=value.get('pixel_step',2),basis=str(value['basis']))


def no_depth_ray_span(frame,mask,points,valid,extent_m,cell,policy):
    """unmodeled_detection_policy: (record, camera-frame samples along the mask's rays)."""
    from ..reference.camera_geometry import ProjectionInfo,opencv_brown_coefficients
    k=frame.intrinsics
    r=policy['ring_px'];mask=np.asarray(mask,bool)
    kernel=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(2*r+1,2*r+1))
    ring=cv2.dilate(mask.astype(np.uint8),kernel).astype(bool)&~mask&valid
    depths=points[ring][:,2]
    if len(depths)>=policy['min_ring_points']:
        near=max(.1,float(depths.min())-policy['margin_m']);far=min(3.,float(depths.max())+extent_m);rule='RING_DEPTH_SPAN'
    else:
        near,far,rule=.1,3.,'NO_RING_DEPTH_WHOLE_SENSOR_RANGE'
    ys,xs=np.nonzero(mask);step=policy['pixel_step']
    keep=(ys%step==0)&(xs%step==0);ys,xs=ys[keep],xs[keep]
    info=ProjectionInfo('realsense',k['width'],k['height'],k['fx'],k['fy'],k['ppx'],k['ppy'],distortion=tuple(k['coeffs']),distortion_model=k['model'])
    coeff=(0.,)*5 if k['model']=='SYNTHETIC_PINHOLE' else opencv_brown_coefficients(info)
    K=np.array([[k['fx'],0,k['ppx']],[0,k['fy'],k['ppy']],[0,0,1.]])
    uv=np.stack((xs,ys),-1).astype(np.float32).reshape(-1,1,2)
    rays=cv2.undistortPoints(uv,K,np.asarray(coeff)).reshape(-1,2) if len(uv) else np.empty((0,2))
    rays=np.concatenate((rays,np.ones((len(rays),1))),1)
    z=np.arange(near,far+cell/4,cell/2)
    samples=(rays[:,None,:]*z[None,:,None]).reshape(-1,3)
    record=dict(rule=rule,mode=policy['mode'],basis=policy['basis'],ring_px=r,ring_valid_points=int(len(depths)),
                min_ring_points=policy['min_ring_points'],optical_depth_m=[near,far],mask_pixels=int(mask.sum()),
                ray_pixels=int(len(rays)),samples=int(len(samples)),margin_m=policy['margin_m'],extrusion_m=extent_m)
    return record,samples


def no_depth_outside_duplicates(masks,valid,boxes,unresolved_cartons,outside_ignored,no_depth_outside):
    """[{detection_index, duplicate_of, mask_iou}]: masks box recovery skipped as duplicates (no box, no record) without
    valid depth whose IoU with a detection judged outside by the no-depth rule reaches DUPLICATE_MASK_IOU."""
    from .perception import DUPLICATE_MASK_IOU
    out=[]
    if not no_depth_outside:return out
    accounted={b['detection_index'] for b in boxes}|{item['detection_index'] for item in unresolved_cartons}|set(outside_ignored)
    for j,mask_j in enumerate(masks):
        mask_j=np.asarray(mask_j,bool)
        if j in accounted or (mask_j&valid).any():continue
        for i in no_depth_outside:
            mask_i=np.asarray(masks[i],bool)
            iou=np.count_nonzero(mask_j&mask_i)/max(1,np.count_nonzero(mask_j|mask_i))
            if iou>=DUPLICATE_MASK_IOU:
                out.append(dict(detection_index=j,duplicate_of=i,mask_iou=float(iou)));break
    return out


def _valid_world_points(frame,W):
    depth=frame.depth.astype(float)*frame.depth_scale_m
    points=metric_points(frame);valid=np.isfinite(points).all(-1)&(depth>.1)&(depth<3.)
    world_points=transform(W,points.reshape(-1,3)).reshape(points.shape)
    return depth,points,valid,world_points


PRECOMPUTE_SCHEMA='eco65_site_scene_precompute_v1'


def precompute_identity(frame,world_camera,q_capture,config):
    """What a precomputed mask-independent scene part is bound to."""
    return dict(schema=PRECOMPUTE_SCHEMA,observation_id=frame.observation_id,
        q_capture=[float(x) for x in q_capture],world_camera=np.asarray(rigid(world_camera),float).tolist(),
        workspace_bounds_m=np.asarray(config['workspace_bounds_m'],float).tolist(),voxel_m=float(config['voxel_m']))


def precompute_scene(frame,world_camera,q_capture,config,self_filter=None):
    """scene_build=SPLIT_PARALLEL (2026-11-25): the part of build_scene that no
    segmentation mask can change, computed by the identical functions.

    sensor_free: per voxel, the projected footprint has farther valid depth.
    self_pixels: per pixel, a valid return lies inside a robot solid at q_capture
    (RobotSelfFilter.contains is pointwise; build_scene reads it for exactly the
    returns it used to pass). self_cells: per voxel, all 8 corners inside one
    robot solid. No obstacle is decided here.
    """
    lap=timing.Laps('scene_precompute.')
    _,_,_,_,centers,vertices=_voxel_grid(config);W=rigid(world_camera)
    sensor_free=_sensor_free(frame,W,centers,vertices,lap)
    _,_,valid,world_points=_valid_world_points(frame,W)
    self_pixels=np.zeros(valid.shape,bool);self_cells=np.zeros(len(centers),bool)
    if self_filter is not None:
        self_pixels[valid]=self_filter.contains(world_points[valid],q_capture)
        lap('self_filter_points',points=int(valid.sum()))
        self_cells=self_filter.contains(vertices.reshape(-1,3),q_capture,group_size=8)
        lap('self_filter_voxel_corners',corners=int(vertices.reshape(-1,3).shape[0]))
    return dict(identity=precompute_identity(frame,world_camera,q_capture,config),
        self_filter_applied=self_filter is not None,sensor_free=sensor_free,self_pixels=self_pixels,self_cells=self_cells)


def scene_build_implementation(config):
    """scene_build_implementation (round 3 task 5.5; absent = PYTHON, unchanged): PYTHON_VECTORIZED finds
    the occupied voxel column runs of every grid at once and emits them in the loop's order (same objects).
    PYTHON_FAST (round 4 task 2.3): PYTHON_VECTORIZED plus repeated whole-image work done once - the
    face-local coordinates of one carton pose (_envelope_local) are computed once per build_scene and
    reused (the same function of the same arrays; callers never modify them), and the in-grid test of the
    world points, which does not depend on the mask, leaves the per-mask loop. Same objects, same order."""
    value=(config or {}).get('scene_build_implementation','PYTHON')
    if value not in ('PYTHON','PYTHON_VECTORIZED','PYTHON_FAST'):
        raise ValueError('SCENE_BUILD_IMPLEMENTATION_INVALID: PYTHON|PYTHON_VECTORIZED|PYTHON_FAST')
    return value


def build_scene(observation,result,boxes,config,self_filter=None,neighbor_depth_m=None,unresolved_cartons=(),geometry=None,precomputed=None):
    fast=scene_build_implementation(config)=='PYTHON_FAST'
    token=_LOCAL_CACHE.set({} if fast else None)
    try:return _build_scene(observation,result,boxes,config,self_filter,neighbor_depth_m,unresolved_cartons,geometry,precomputed,fast)
    finally:_LOCAL_CACHE.reset(token)


def _build_scene(observation,result,boxes,config,self_filter,neighbor_depth_m,unresolved_cartons,geometry,precomputed,fast):
    lap=timing.Laps('scene.')  # measurement only; no-op unless ECO65_TIMING=1
    cleared_unknown=user_cleared_unknown(config)
    frame=observation.frame
    if result.observation_id!=frame.observation_id:raise ValueError('SCENE_FRAME_MISMATCH')
    lo,hi,cell,shape,centers,vertices=_voxel_grid(config)
    W=rigid(observation.world_camera)
    if precomputed is not None:
        # Bound to this frame, pose, q_capture and grid; and the self filter
        # used there must be the one this scene would use.
        if precomputed.get('identity')!=precompute_identity(frame,observation.world_camera,observation.q_capture,config):
            raise ValueError('SCENE_PRECOMPUTE_MISMATCH')
        if precomputed.get('self_filter_applied')!=(self_filter is not None):raise ValueError('SCENE_PRECOMPUTE_SELF_FILTER_MISMATCH')
        free=np.array(precomputed['sensor_free'],bool,copy=True)
        if free.shape!=(len(centers),):raise ValueError('SCENE_PRECOMPUTE_MISMATCH')
    else:free=_sensor_free(frame,W,centers,vertices,lap)
    sensor_free=free.copy()
    for region in config.get('measured_clear_regions',[]):
        a,b=np.asarray(region['bounds_m'])
        free |= np.all(centers-cell/2>=a,axis=1)&np.all(centers+cell/2<=b,axis=1)
    # Apart from the separately recorded named artefact exception below, every
    # valid depth not owned by a reconstructed target remains an obstacle,
    # including unreconstructed detections and unlabelled tables/floors/objects.
    # A failed/unexplained depth outside the full envelope stays an obstacle even
    # if SAM labelled it as the target; off-plane depth inside it also stays.
    lap('measured_clear_regions')
    depth,points,valid,world_points=_valid_world_points(frame,W)
    outside_ignored=[]
    in_grid=np.all((world_points>=lo)&(world_points<=hi),axis=-1) if fast else None
    for i,mask in enumerate(result.masks):
        selected=np.asarray(mask,bool)&valid
        inside=in_grid if fast else np.all((world_points>=lo)&(world_points<=hi),axis=-1)
        if selected.any() and not (selected&inside).any():
            outside_ignored.append(i);valid&=~np.asarray(mask,bool)
    # no_depth_detection_policy (user decision 2026-12-14): a detection without mask depth that box recovery took as
    # outside the workspace by the ring around it (its record carries the rule) is ignored here too.
    from .perception import NO_DEPTH_RING_MODE
    no_depth_outside=[]
    for item in unresolved_cartons:
        if (item.get('reason')=='OUTSIDE_WORKSPACE_IGNORED' and (item.get('evidence') or {}).get('rule')==NO_DEPTH_RING_MODE
                and item['detection_index'] not in outside_ignored):
            outside_ignored.append(item['detection_index']);no_depth_outside.append(item['detection_index'])
    # Bug fix (field 2026-12-15, tree 20261215-5ae519e job 7bc31ae9): box recovery skips, without a record, a mask that
    # overlaps an earlier one by DUPLICATE_MASK_IOU (the same object detected twice, e.g. "box" twice on one red bag).
    # A skipped duplicate without valid depth of a detection judged outside by the no-depth rule is outside as well;
    # before, it reached the unmodeled-detection rule as a whole-range camera-ray obstacle across the approach.
    outside_duplicates=no_depth_outside_duplicates(result.masks,valid,boxes,unresolved_cartons,outside_ignored,no_depth_outside)
    outside_ignored.extend(item['detection_index'] for item in outside_duplicates)
    z=np.where(valid,depth,0.).astype(np.float32);square=np.ones((3,3),np.uint8)
    jump=(cv2.dilate(z,square)-cv2.erode(z,square))>FLYING_DEPTH_JUMP_M
    lap('points_and_depth_jumps')
    # A confirmed stack sets the upper envelope bottom (in place) before any
    # point is claimed, so claims, supports and the planner use one bottom.
    from .stack_support import infer_supports,support_solids,support_front_policy
    front_setting=support_front_policy(geometry)
    stack_bodies,stack_evidence=infer_supports(observation,result,boxes,unresolved_cartons,config,geometry,
        world_points,valid,outside_ignored)
    from .measured_envelope import missing_boundary_policy,match_type_to_support,support_reach_toward_camera
    if ((missing_boundary_policy(geometry) or {}).get('carton_types') or {}).get('support_bound_match') is not None:
        for box in boxes:
            if (box.get('uncertainty') or {}).get('kind')!='MEASURED_BOUNDARY_INTERVALS':continue
            lowers=[result.masks[r['lower_index']] for r in stack_evidence
                    if r.get('status')=='APPLIED' and r.get('upper_id')==box['id']]
            match_type_to_support(box,geometry,support_reach_toward_camera(box,lowers,world_points,valid,
                                                                           np.asarray(observation.world_camera,float)[:3,3]))
    claimed=np.zeros(valid.shape,bool);flying=np.zeros(valid.shape,bool);evidence=[]
    own_first=own_mask_claim_policy(geometry);resolved={b['detection_index'] for b in boxes}
    no_return=~(np.isfinite(points).all(-1)&(points[...,2]>.1)) if own_first else None
    for box in boxes:
        claim_valid=valid;shared=None;colour=None
        # A visibility envelope may enclose an occluder. Only this instance's
        # observed plane/mask owns its pixels, never other segmented instances
        # (except carton-coloured, depth-connected own surface, see below).
        if box.get('uncertainty'):
            others=np.zeros(valid.shape,bool);own_mask=np.asarray(result.masks[box['detection_index']],bool)
            for index,mask in enumerate(result.masks):
                if index==box['detection_index']:continue
                m=np.asarray(mask,bool)
                if own_first and index not in resolved:m=m&~own_mask
                others|=m
            claim_valid=valid&~others
            if (box.get('uncertainty') or {}).get('kind')=='MEASURED_BOUNDARY_INTERVALS':
                from .rgb_color_boundary import carton_coloured
                from .stereo_shadow import MAX_FATTENING_PX
                own_mask=np.asarray(result.masks[box['detection_index']],bool)
                colour=carton_coloured(frame.rgb,own_mask)
                # Stereo fattening: another instance's pixels within 6 px of
                # this mask carrying this carton's continuous depth (field
                # 9b51a37e: 344 black-object pixels 1-5 px off the side).
                near=cv2.distanceTransform((~own_mask).astype(np.uint8),cv2.DIST_L2,5)<=MAX_FATTENING_PX
                shared=valid&others&(near|(colour if colour is not None else False))
        face_band_valid=None
        if own_first and box.get('uncertainty'):
            resolved_others=np.zeros(valid.shape,bool)
            for other in boxes:
                if other is not box:resolved_others|=np.asarray(result.masks[other['detection_index']],bool)
            face_band_valid=valid&~resolved_others&~claimed
        owned,mixed,counts=(_target_claims_roi if fast else _target_claims)(box,np.asarray(result.masks[box['detection_index']],bool),claim_valid,world_points,jump,shared,
                                          colour if box.get('uncertainty') else None,no_return,face_band_valid)
        claimed|=owned;flying|=mixed;evidence.append(dict(target_id=box['id'],**counts))
    # User decision 2026-11-20: in a confirmed stack the upper carton's
    # visible face decides the seam band (stack_support.infer_supports).
    claimed|=stack_seam_band_claims(boxes,stack_evidence,result.masks,valid&~claimed,world_points,evidence)
    flying&=~claimed
    assign_envelope=target_envelope_points_assigned(config)
    if assign_envelope:
        # User-confirmed: what is left inside a target's measured box is
        # that target (edge pixels SAM missed), not a separate world solid.
        margin=float(config.get('target_envelope_points_margin_m',0.))
        for box,record in zip(boxes,evidence):
            if box.get('uncertainty',{}).get('bound_method')=='RGBD_VISIBILITY_INTERVALS':
                record['envelope_points_assigned_user_confirmed']=0
                record['envelope_point_assignment']='NOT_APPLICABLE_TO_SIZE_FREE_POSSIBLE_VOLUME'
                continue
            from .measured_envelope import measured_geometry
            other_masks=np.zeros(valid.shape,bool)
            own_mask=np.asarray(result.masks[box['detection_index']],bool)
            for index,mask in enumerate(result.masks):
                if index==box['detection_index']:continue
                m=np.asarray(mask,bool)
                if own_first and index not in resolved:m=m&~own_mask
                other_masks|=m
            box=measured_geometry(box)
            half=np.asarray(box['size_m'],float)/2+margin
            # The margin never reaches below the envelope bottom: the surface the
            # target stands on stays a measured support, never part of the target.
            bottom=float(np.asarray(box['corners_m'],float)[:,2].min())
            inside=(valid&~claimed&~flying&~other_masks&(world_points[...,2]>=bottom)&
                    np.all(abs(_envelope_local(box,world_points))<=half,axis=-1))
            claimed|=inside;record['envelope_points_assigned_user_confirmed']=int(inside.sum())
    lap('target_point_claims',targets=len(boxes))
    # Adjacent contact planes (user decision 2026-11-24): trim each target's
    # lateral sides at a touching neighbour before any shadow or voxel is
    # built, so every later step uses the trimmed envelope.
    from .adjacent_contact import policy as adjacent_policy,neighbour_returns,contact_planes,tag_neighbours
    adjacent=adjacent_policy(geometry);adjacent_planes=[];adjacent_records=[]
    if adjacent:
        face_band=SILHOUETTE_ARTIFACT_PX if own_first else None
        for box in boxes:
            if not box.get('measured_box'):continue
            planes,info=contact_planes(box,world_points,
                neighbour_returns(box,world_points,valid&~jump,result.masks,boxes,face_band),adjacent)
            adjacent_planes+=planes;adjacent_records.append(dict(target_id=box['id'],**info))
    from .edge_mixed_pixels import policy as mixed_policy,mixed_pixels
    mixed_setting=mixed_policy(geometry)
    if mixed_setting:
        faces={r['detection_index']:(np.asarray(result.masks[r['detection_index']],bool),(r.get('evidence') or {}).get('observed_face'))
               for r in unresolved_cartons if (r.get('evidence') or {}).get('observed_face')}
        for b in boxes:
            if b.get('faces'):faces.setdefault(b['detection_index'],(np.asarray(result.masks[b['detection_index']],bool),b['faces'][0]))
        for box,record in zip(boxes,evidence):
            if (box.get('uncertainty') or {}).get('kind')!='MEASURED_BOUNDARY_INTERVALS':continue
            own={k:v for k,v in faces.items() if k!=box['detection_index']}
            removed=mixed_pixels(box,np.asarray(result.masks[box['detection_index']],bool),points,world_points,valid,
                                 ~claimed&~flying,own)
            flying|=removed;ys,xs=np.nonzero(removed)
            record['edge_mixed_pixels_removed']=dict(count=int(removed.sum()),basis=mixed_setting['basis'],
                image_bounds_xyxy=[int(xs.min()),int(ys.min()),int(xs.max()),int(ys.max())] if len(xs) else None,
                world_bounds_m=[world_points[removed].min(0).tolist(),world_points[removed].max(0).tolist()] if len(xs) else None)
    from .pointcloud_artifacts import exclude_upper_returns
    eligible=valid&~claimed&~flying
    protected_support=np.zeros(valid.shape,bool)
    if config.get('upper_carton_pointcloud_artifacts',{}).get('mode','KEEP')!='KEEP':
        support_pixels=np.flatnonzero(eligible);support_points=world_points[eligible]
        for box in boxes:
            _,selected,_=_support_below(box,support_points)
            if selected is not None:protected_support.flat[support_pixels[selected]]=True
    ignored_artifacts,artifact_evidence=exclude_upper_returns(world_points,eligible,
        result.masks,boxes,unresolved_cartons,config,support_above_m=SUPPORT_ABOVE_M,
        protected_support=protected_support)
    artifact_evidence['observation_id']=frame.observation_id
    observed_pixels=np.flatnonzero(valid&~claimed&~flying&~ignored_artifacts)
    observed=world_points.reshape(-1,3)[observed_pixels]
    removed_self=0;owned_cells=np.zeros(len(centers),bool)
    if self_filter is not None:
        owned=(precomputed['self_pixels'].reshape(-1)[observed_pixels] if precomputed is not None
               else self_filter.contains(observed,observation.q_capture))
        removed_self=int(owned.sum());observed=observed[~owned];observed_pixels=observed_pixels[~owned]
        lap('self_filter_points',points=len(owned))
        # A voxel is owned only when ALL corners are inside actual robot solids.
        # Partial/uncertain cells remain occupied unless field evidence covers them.
        owned_cells=(np.array(precomputed['self_cells'],bool,copy=True) if precomputed is not None
                     else self_filter.contains(vertices.reshape(-1,3),observation.q_capture,group_size=8))
        free |= owned_cells
        lap('self_filter_voxel_corners',corners=int(vertices.reshape(-1,3).shape[0]))
    for fixed in config.get('fixed_obstacles',[]):
        local=transform(np.linalg.inv(fixed['pose']),observed)
        keep=~np.all(abs(local)<=np.asarray(fixed['size_m'])/2+1e-9,axis=1)
        observed=observed[keep];observed_pixels=observed_pixels[keep]
    indices=np.floor((observed-lo)/cell).astype(int)
    inside=np.all(indices>=0,axis=1)&np.all(indices<shape,axis=1)
    observed=observed[inside];indices=indices[inside];observed_pixels=observed_pixels[inside]
    occupancy=(~free).reshape(tuple(shape));measured=np.zeros_like(occupancy)
    if len(indices):measured[tuple(indices.T)]=True
    occupancy |= measured
    # User-confirmed blind clearance affects ONLY unobserved cells. Real depth
    # obstacles, fixed measurements, target envelopes and boundaries remain.
    unknown=occupancy & ~measured
    # A detected but unreconstructed neighbour is evidence of a carton, so the
    # volume hidden behind its visible surface is not "unobserved clear space".
    # Under user-confirmed clearance, keep (full cells) each of its unclaimed
    # depth rays extended by one conservative carton depth. Reconstructed target
    # envelopes, robot-owned cells and sensor-proven free cells are excluded.
    lap('fixed_obstacles_indexing_occupancy')
    shadow=np.zeros(tuple(shape),bool);unreconstructed=[];extrusion_records=[]
    if neighbor_depth_m:
        from .stack_support import lower_indices
        reconstructed={b['detection_index'] for b in boxes}|lower_indices(stack_bodies)
        unreconstructed=[i for i in range(len(result.masks)) if i not in reconstructed and i not in outside_ignored]
        pick=np.zeros(valid.shape,bool)
        filtered_surfaces=[];span_cells=[]
        unmodeled_policy=unmodeled_detection_policy(geometry)
        for i in unreconstructed:
            mask=np.asarray(result.masks[i],bool);pick|=mask
            raw=mask&valid;selected=raw&~claimed&~flying&~jump
            surface=points[selected]
            if self_filter is not None and len(surface):
                surface=surface[~(precomputed['self_pixels'][selected] if precomputed is not None
                                  else self_filter.contains(transform(W,surface),observation.q_capture))]
            status=('NEIGHBOR_SHADOW_REPRESENTED' if cleared_unknown else 'OCCUPIED_UNKNOWN_REPRESENTED')
            if not len(surface):status='ALL_SURFACE_POINTS_OWNED_OR_FLYING' if raw.any() else 'NO_VALID_SURFACE_UNMODELED'
            ray_span=None
            if status=='NO_VALID_SURFACE_UNMODELED' and unmodeled_policy is not None:
                # unmodeled_detection_policy (user decision 2026-12-14): the mask's own camera rays over the depth
                # span of its ring (or the whole sensor range without a ring) become possible occupancy.
                ray_span,span_points=no_depth_ray_span(frame,mask,points,valid,float(neighbor_depth_m),cell,unmodeled_policy)
                status='NO_DEPTH_RAY_SPAN_REPRESENTED';surface=span_points
            extrusion_records.append(dict(detection_index=i,status=status,valid_surface_points=int(raw.sum()),
                filtered_surface_points=len(surface),depth_m=float(neighbor_depth_m),
                direction='CAMERA_OPTICAL_RAY_AWAY_FROM_CAMERA',user_clearance_applied=False,
                basis='USER_2026_11_19_MAX_CARTON_EXTENT_STATIC_NEIGHBOR_SHADOW_NOT_PAYLOAD',
                **({} if ray_span is None else dict(ray_span=ray_span))))
            if ray_span is not None:span_cells.append(span_points);continue
            filtered_surfaces.append(surface)
        surface=np.concatenate(filtered_surfaces) if filtered_surfaces else np.empty((0,3))
        if len(surface):
            rays=surface/np.linalg.norm(surface,axis=1,keepdims=True)
            steps=np.arange(cell/2,float(neighbor_depth_m)+cell/2,cell/2)
            samples=transform(W,(surface[:,None,:]+rays[:,None,:]*steps[None,:,None]).reshape(-1,3))
            for box in boxes:
                half=np.asarray(box['size_m'],float)/2
                samples=samples[~np.all(abs(transform(np.linalg.inv(np.asarray(box['pose'],float)),samples))<=half,axis=1)]
            cells_hit=np.floor((samples-lo)/cell).astype(int)
            cells_hit=cells_hit[np.all(cells_hit>=0,axis=1)&np.all(cells_hit<shape,axis=1)]
            if len(cells_hit):shadow[tuple(cells_hit.T)]=True
        for span_points in span_cells:
            # Already camera-frame samples along the rays (no further extrusion); measured boxes cut out as above.
            samples=transform(W,span_points)
            for box in boxes:
                half=np.asarray(box['size_m'],float)/2
                samples=samples[~np.all(abs(transform(np.linalg.inv(np.asarray(box['pose'],float)),samples))<=half,axis=1)]
            cells_hit=np.floor((samples-lo)/cell).astype(int)
            cells_hit=cells_hit[np.all(cells_hit>=0,axis=1)&np.all(cells_hit<shape,axis=1)]
            if len(cells_hit):shadow[tuple(cells_hit.T)]=True
        shadow &= (~sensor_free&~owned_cells).reshape(tuple(shape))&~measured
        if not cleared_unknown:
            unknown|=shadow  # explicit neighbor evidence overrides clear regions
            shadow[:]=False
    lap('neighbor_shadow')
    # A detected carton is not covered by the user's unknown-space clearance.
    # Its possible body remains an obstacle even when its exact dimensions are
    # unknown. Clip only this STATIC occupancy query to the enforced workspace;
    # never reuse the clipped volume as a payload size or an attachment.
    unresolved_grids=[];unresolved_records=[]
    if unresolved_cartons:
        from .visibility_geometry import possible_static_cells
        for item in unresolved_cartons:
            if item['detection_index'] in outside_ignored:continue
            index=item['detection_index']
            # Several uppers may rest on one lower (one body each, 2026-11-26): their union.
            lower_bodies=[body for body,_ in stack_bodies.values() if body['detection_index']==index]
            if lower_bodies:
                possible=np.zeros(len(vertices),bool)
                # support_front_policy (2026-12-07): a body's two parts (support_solids), else the body.
                for body in (solid for b in lower_bodies for solid in support_solids(b)):
                    local=(vertices-np.asarray(body['pose'])[:3,3])@np.asarray(body['pose'])[:3,:3]
                    half=np.asarray(body['size'])/2
                    possible|=np.all(local.max(1)>=-half,axis=1)&np.all(local.min(1)<=half,axis=1)
                # This grid accounts for occupied volume but is not emitted:
                # one oriented full-volume box preserves the exact top plane.
                unresolved_grids.append((f'accounted_stack_{index}',possible.reshape(tuple(shape))))
                unresolved_records.append(dict(detection_index=index,possible_voxels=int(possible.sum()),
                    object_id=lower_bodies[0]['id'],object_ids=[o['id'] for b in lower_bodies for o in support_solids(b)],representation_complete=True,
                    scope='STATIC_OBSTACLE_INTERSECTION_WITH_ENFORCED_WORKSPACE_NOT_PAYLOAD',
                    sensor_free_cells_excluded=False,user_clearance_applied=False,
                    carton_end_at_workspace_boundary_assumed=False,reliable_face=True))
                continue
            if neighbor_depth_m:continue
            possible=possible_static_cells(vertices,W,item.get('evidence') or {})&~sensor_free
            grid=possible.reshape(tuple(shape));index=item['detection_index']
            unresolved_grids.append((f'carton_possible_{index}',grid))
            unresolved_records.append(dict(detection_index=index,possible_voxels=int(possible.sum()),
                object_id_prefix=f'rgbd_carton_possible_{index}_',
                scope='STATIC_OBSTACLE_INTERSECTION_WITH_ENFORCED_WORKSPACE_NOT_PAYLOAD',
                sensor_free_cells_excluded=True,user_clearance_applied=False,
                carton_end_at_workspace_boundary_assumed=False,
                reliable_face=bool((item.get('evidence') or {}).get('observed_face'))))
    world=[dict(id=b['id'],pose=b['pose'],size=b['size_m'],category='measured_fixed') for b in config.get('fixed_obstacles',[])]
    world.extend(solid for body,_ in stack_bodies.values() for solid in support_solids(body))
    from .stack_support import resting_policy
    resting=resting_policy(geometry)
    beside_support=(resting or {}).get('lower_top_beside_basis') if (resting or {}).get('lower_top_beside')=='SUPPORT_SURFACE' else None
    # Supports are explicit objects; their points leave the voxel cloud but the
    # cells stay measured, so they never turn into unknown space.
    represented=np.zeros(len(observed),bool);supports=[]
    labelled=np.zeros(valid.shape,bool)
    for mask in result.masks:labelled|=np.asarray(mask,bool)
    for body,record in stack_bodies.values():
        index=body['detection_index']
        # Returns already enclosed by the lower's complete static body (below
        # the support plane) are represented by it: the lower instance, and
        # (user decision 2026-11-20: below the upper visible face is the lower)
        # the upper instance's and unlabelled returns there. Other detected
        # instances and points outside that body remain ordinary obstacles.
        # Keep measured occupancy above; no represented cell becomes free.
        rule=record.get('seam_band_ownership') or {}
        local=transform(np.linalg.inv(body['pose']),observed)
        inside=np.all(abs(local)<=np.asarray(body['size'])/2+1e-9,axis=1)
        lower_inside=None
        if body.get('support_parts'):
            # support_front_policy (2026-12-07): the interface band counts only returns inside the two
            # parts. The lower instance's own returns in the removed front lean: with an ALIGNED front
            # (lower front bound within the tolerance of the upper face) they stay represented by the
            # support - the user's premise "上层箱子和下层支撑体沿在x轴最大值处是对齐的" (the lower does not
            # reach past the upper's face; its returns there are its face seen at that depth); with
            # LOWER_FRONT_NOT_ALIGNED they stay ordinary observed obstacles. Both recorded.
            original=inside;inside=np.zeros(len(observed),bool)
            for solid in support_solids(body):
                inside|=np.all(abs(transform(np.linalg.inv(solid['pose']),observed))<=np.asarray(solid['size'])/2+1e-9,axis=1)
            lower_mask=np.asarray(result.masks[index],bool).ravel()[observed_pixels]
            left=original&~inside&lower_mask
            aligned=bool((record.get('support_front') or {}).get('aligned'))
            lower_inside=original if aligned else inside
            front=record.get('support_front') or {}
            fw=np.asarray(front['front_normal_world'],float)
            ahead=(observed[left]@fw-front['front_plane_offset_m']) if left.any() else np.zeros(0)
            n=np.asarray(record['plane']['normal_world'],float)
            below=(record['plane']['offset_m']-observed[left]@n) if left.any() else np.zeros(0)
            lateral=((observed[left]-np.asarray(front['upper_front_point_m'],float))@np.cross([0.,0.,1.],fw)) if left.any() else np.zeros(0)
            bands=[]
            for lo_,hi_ in ((0.,.015),(.015,.10),(.10,np.inf)):
                k=(below>=lo_)&(below<hi_)
                bands.append(dict(below_plane_m=[lo_,None if not np.isfinite(hi_) else hi_],points=int(k.sum()),
                    max_in_front_m=float(ahead[k].max()) if k.any() else None,
                    lateral_from_upper_m=[float(lateral[k].min()),float(lateral[k].max())] if k.any() else None))
            front['lower_returns_in_removed_front_lean']=dict(points=int(left.sum()),
                max_in_front_of_front_plane_m=float(ahead.max()) if len(ahead) else None,by_depth_below_plane=bands,
                treatment=('REPRESENTED_BY_THE_ALIGNED_SUPPORT_USER_PREMISE_LOWER_FRONT_ALIGNED_WITH_UPPER_FACE' if aligned
                           else 'KEPT_AS_OBSERVED_OBSTACLES_LOWER_FRONT_NOT_ALIGNED'),
                basis=('User statement 2026-12-07 "在真实场景中，上层箱子和下层支撑体沿在x轴最大值处是对齐的" (field premise, '
                       'not sensor evidence)') if aligned else None)
        selected=np.asarray(result.masks[index],bool).ravel()[observed_pixels]&(inside if lower_inside is None else lower_inside)
        if 'upper_index' in rule:
            # Only the interface band: <= SUPPORT_BELOW_M under the plane and
            # within the upper mask's pixel band. Deeper unlabelled objects
            # keep their own collider.
            upper=np.asarray(result.masks[rule['upper_index']],bool)
            near=cv2.dilate(upper.astype(np.uint8),np.ones((2*rule['image_band_px']+1,)*2,np.uint8)).astype(bool)
            stack=((upper|~labelled)&near).ravel()[observed_pixels]
            depth_below=rule['plane_m']-observed@np.asarray(rule['normal_world'],float)
            band=stack&inside&(depth_below<=SUPPORT_BELOW_M)&~selected
            record['interface_band_points_represented']=dict(count=int(band.sum()),
                labels='UPPER_INSTANCE_OR_UNLABELLED',max_below_plane_m=SUPPORT_BELOW_M,
                basis=rule.get('basis'))
            represented|=band
        represented|=selected;record['observed_instance_points_represented']=int(selected.sum())
        supports.extend(solid['id'] for solid in support_solids(body))
        if 'upper_index' in rule:
            pieces=_interface_support_pieces(body,record,boxes,observed,~represented,
                (np.asarray(result.masks[index],bool)|stack_pixels(result.masks,rule,labelled)).ravel()[observed_pixels])
            for piece,members in pieces:
                world.append(piece);supports.append(piece['id']);represented|=members
            record['interface_support_pieces']=dict(count=len(pieces),points=int(sum(m.sum() for _,m in pieces)),
                rule='STACK_RETURNS_UNDER_THE_UPPER_ENVELOPE_WITHIN_SUPPORT_BELOW_M_TOP_AT_PLANE',basis=rule.get('basis'))
            if record.get('rule')=='GENERAL_RESTING_CONTACT' and beside_support:
                pieces,info=_beside_support_pieces(body,record,boxes,observed,~represented,
                    np.asarray(result.masks[index],bool).ravel()[observed_pixels])
                for piece,members in pieces:
                    world.append(piece);supports.append(piece['id']);represented|=members
                record['beside_support_pieces']=dict(info,basis=beside_support)
    for box,record in zip(boxes,evidence):
        visibility_bound=box.get('uncertainty',{}).get('bound_method')=='RGBD_VISIBILITY_INTERVALS'
        support,selected,info=(_support_below(box,observed[~represented]) if len(observed) and not visibility_bound
            else (None,None,dict(support='NONE_NO_MEASURED_BOTTOM' if visibility_bound else 'NONE_NO_POINTS')))
        record.update(info)
        if support is not None and front_setting is not None and box.get('measured_box'):
            # support_front_policy (task 2026-12-07 section 1.2): the observed support under the target ends at
            # the vertical plane through its measured bottom-front edge when it reaches past it by no more than
            # the tolerance; the returns it represents stay represented (user premise, as for the lower body).
            from .stack_support import upper_front_line,front_cut_record,cut_box_front
            line=upper_front_line(box,[0.,0.,1.],float(info['top_world_m']))
            if line is not None:
                fw,P,_=line;h=float(fw@P);T=np.asarray(support['pose'],float)
                reach=float(T[:3,3]@fw+np.sum(np.abs(T[:3,:3].T@fw)*np.asarray(support['size'],float)/2))
                if reach>h+1e-9:
                    front=front_cut_record(front_setting,fw,P,h,reach,'OBSERVED_SUPPORT')
                    if front['aligned']:
                        cut,amount=cut_box_front(support,fw,h)
                        if cut is None:front.update(applied=False,reason='WHOLE_SUPPORT_IN_FRONT_OF_THE_FRONT_PLANE')
                        else:support=dict(cut,support_front=dict(front,applied=True,cut_m=amount));front.update(applied=True,cut_m=amount)
                    else:front['applied']=False
                    record['observed_support_front']=front
        if support is not None:
            keep=np.flatnonzero(~represented);represented[keep[selected]]=True
            world.append(support);supports.append(support['id'])
    lap('observed_supports')
    # site_layout.rgbd_depth_policy=STEP_PARTS_REPLACE_RGBD (user decision
    # 2026-11-27 "由 STEP 代替"): returns not claimed by a target, a stack or a
    # measured support that lie inside a kept STEP part box (+ margin) build no
    # voxel; that part's CAD box is added as the obstacle by the layout merge.
    layout_removed=0
    volumes=config.get('layout_replaced_volumes') or []
    if volumes and len(observed):
        inside=np.zeros(len(observed),bool)
        for v in volumes:
            P=np.asarray(v['pose'],float);half=np.asarray(v['half_m'],float)
            reach=float(np.linalg.norm(half))
            maybe=np.flatnonzero(~inside&(np.linalg.norm(observed-P[:3,3],axis=1)<=reach))
            if len(maybe):inside[maybe]=np.all(abs((observed[maybe]-P[:3,3])@P[:3,:3])<=half,axis=1)
        drop=inside&~represented;represented|=drop;layout_removed=int(drop.sum())
        lap('layout_replaced_depth',points=layout_removed)
    near=np.zeros(len(observed),bool)
    for box in boxes:
        half=np.asarray(box['size_m'],float)/2
        near|=np.all(abs(transform(np.linalg.inv(np.asarray(box['pose'],float)),observed))<=half+NEAR_TARGET_M,axis=1)
    cells=np.prod(shape);linear=np.ravel_multi_index(indices.T,tuple(shape)) if len(indices) else np.zeros(0,int)
    rest=~represented;emit=np.zeros(cells,bool);emit[linear[rest]]=True
    tight=np.zeros(cells,bool);tight[linear[rest&near]]=True
    low=np.full((cells,3),np.inf);high=np.full((cells,3),-np.inf)
    np.minimum.at(low,linear[rest],observed[rest]);np.maximum.at(high,linear[rest],observed[rest])
    # Points of every near-target cell, for sub-cell refinement below.
    cell_points={}
    if len(linear):
        chosen=np.flatnonzero(rest&tight[linear])
        chosen=chosen[np.argsort(linear[chosen],kind='stable')]
        keys,starts=np.unique(linear[chosen],return_index=True)
        for key,group in zip(keys,np.split(chosen,starts[1:])):cell_points[int(key)]=observed[group]
    envelopes=[(np.asarray(b['pose'],float),np.asarray(b['size_m'],float)/2) for b in boxes]
    # Confirmed stack planes with the upper envelope's xy footprint (for pads).
    stack_planes=[]
    for _,record in stack_bodies.values():
        upper_box=next((b for b in boxes if b['id']==record.get('upper_id')),None)
        if upper_box is None:continue
        c=np.asarray(upper_box['corners_m'],float)
        stack_planes.append((np.asarray(record['plane']['normal_world'],float),float(record['plane']['offset_m']),
                             (c[:,:2].min(0)-NEAR_TARGET_M,c[:,:2].max(0)+NEAR_TARGET_M)))
    from .convex_clip import box_solid,subtract_solids,mesh
    shadow_owned=[box_solid(T,2*h) for T,h in envelopes]
    if self_filter is not None and hasattr(self_filter,'world_solids'):
        shadow_owned+=self_filter.world_solids(observation.q_capture)
    shadow_clipped_pieces=0
    refined_runs=0;refined_boxes=0
    emit=emit.reshape(tuple(shape));tight=tight.reshape(tuple(shape))
    low=low.reshape(*shape,3);high=high.reshape(*shape,3);tight_runs=0;camera_side_runs=0;camera_origin=W[:3,3]
    lap('cell_extents_and_near_target_points')
    grids=[('observed',emit)]
    if not cleared_unknown:grids.append(('unknown',unknown))
    else:grids.append(('neighbor_shadow',shadow))
    grids.extend((kind,grid) for kind,grid in unresolved_grids if not kind.startswith('accounted_stack_'))
    counters=dict(tight=0,camera_side=0,refined_runs=0,refined_boxes=0,shadow_clipped=0)
    vectorized=scene_build_implementation(config) in ('PYTHON_VECTORIZED','PYTHON_FAST')
    def column_run(ix,iy,kind,a,b):
        # One run of consecutive occupied cells along Z with identical ownership (the loop body of
        # before round 3; the counters are kept in ``counters``).
        lower=lo+np.array([ix,iy,a])*cell;upper=lo+np.array([ix+1,iy+1,b])*cell
        if kind=='observed' and tight[ix,iy,a:b].any():
            # Near a target: measured extent only, never the whole cell.
            lower=np.maximum(lower,low[ix,iy,a:b].min(0)-MEASURED_EXTENT_PAD_M)
            upper=np.minimum(upper,high[ix,iy,a:b].max(0)+MEASURED_EXTENT_PAD_M);counters['tight']+=1
            run=np.eye(4);run[:3,3]=(lower+upper)/2
            if any(obb_overlap_depth(run,(upper-lower)/2,T,h)>=-NEAR_TARGET_REFINE_GAP_M for T,h in envelopes):
                pts=np.concatenate([cell_points[k] for k in (np.ravel_multi_index((ix,iy,z),tuple(shape)) for z in range(a,b)) if k in cell_points])
                groups=np.floor((pts-lower)/NEAR_TARGET_SUBCELL_M).astype(int)
                _,which=np.unique(groups,axis=0,return_inverse=True);which=which.ravel()
                for j in range(which.max()+1):
                    member=pts[which==j]
                    top=np.minimum(upper,member.max(0)+MEASURED_EXTENT_PAD_M)
                    top[2]=_cap_below_stack_plane(member,np.maximum(lower,member.min(0)-MEASURED_EXTENT_PAD_M),top,stack_planes)
                    world.append(_box(f'rgbd_{kind}_{ix}_{iy}_{a}_s{j}',np.maximum(lower,member.min(0)-MEASURED_EXTENT_PAD_M),
                                      top,kind))
                counters['refined_runs']+=1;counters['refined_boxes']+=int(which.max())+1
                return
        elif kind=='observed' and cleared_unknown:
            # Camera-facing sides only: between the camera and the
            # first measured return lies ray-traversed space or space
            # the user confirmed clear; no surface was measured there.
            # The far side (object interior) keeps the whole cell.
            near_side=low[ix,iy,a:b].min(0)-MEASURED_EXTENT_PAD_M;far_side=high[ix,iy,a:b].max(0)+MEASURED_EXTENT_PAD_M
            before=(lower.copy(),upper.copy())
            lower=np.where(camera_origin<lower,np.maximum(lower,near_side),lower)
            upper=np.where(camera_origin>upper,np.minimum(upper,far_side),upper)
            counters['camera_side']+=int(np.any(lower!=before[0]) or np.any(upper!=before[1]))
        category='unresolved_carton_volume' if kind.startswith('carton_possible_') else kind
        obj=_box(f'rgbd_{kind}_{ix}_{iy}_{a}',lower,upper,category)
        if kind=='neighbor_shadow' and shadow_owned:
            vertices=np.array(list(product(*zip(lower,upper))))
            if vectorized:
                if 'bounds' not in counters:
                    from .convex_clip import solid_bounds
                    counters['bounds']=solid_bounds(shadow_owned)
                pieces=subtract_solids(vertices,shadow_owned,counters['bounds'])
            else:pieces=subtract_solids(vertices,shadow_owned)
            if len(pieces)==1 and np.array_equal(pieces[0],vertices):world.append(obj)
            else:
                for k,part in enumerate(pieces):
                    world.append(dict(id=obj['id']+f'_clip{k}',pose=np.eye(4).tolist(),
                        convex_mesh=mesh(part),category=kind,support_contact_qualified=False))
                counters['shadow_clipped']+=len(pieces)
            return
        if category=='unresolved_carton_volume':
            obj.update(geometry_uncertain=True,detection_index=int(kind.removeprefix('carton_possible_')),
                support_contact_qualified=False)
        world.append(obj)
    if vectorized:
        # Round 3 5.5: every run found at once per grid (the same starts and ends), visited in the
        # loop's order (ix, iy, grid, z), each by the same column_run: the same objects in the same order.
        runs=[]
        for k,(kind,grid) in enumerate(grids):
            padded=np.zeros((shape[0],shape[1],shape[2]+2),np.int8);padded[:,:,1:-1]=grid
            edges=np.diff(padded,axis=2)
            starts=np.argwhere(edges==1);ends=np.argwhere(edges==-1)
            runs+=[(int(x[0]),int(x[1]),k,x[2],e[2]) for x,e in zip(starts,ends)]
        runs.sort(key=lambda r:(r[0],r[1],r[2]))
        for ix,iy,k,a,b in runs:column_run(ix,iy,grids[k][0],a,b)
    else:
        for ix in range(shape[0]):
            for iy in range(shape[1]):
                # Merge consecutive occupied cells along Z with identical ownership.
                for kind,grid in grids:
                    row=grid[ix,iy];edges=np.diff(np.r_[False,row,False].astype(int))
                    for a,b in zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)):column_run(ix,iy,kind,a,b)
    tight_runs,camera_side_runs,refined_runs,refined_boxes,shadow_clipped_pieces=(counters['tight'],counters['camera_side'],
        counters['refined_runs'],counters['refined_boxes'],counters['shadow_clipped'])
    lap('voxel_column_merge',objects=len(world))
    # Finite boundary walls keep paths inside the region actually classified.
    for axis in range(3):
        for sign in (0,1):
            a=lo.copy();b=hi.copy();a[axis]=(lo if sign==0 else hi)[axis]-.04*(sign==0);b[axis]=a[axis]+.04
            world.append(_box(f'site_boundary_{axis}_{sign}',a,b,'workspace_boundary'))
    lap('workspace_boundaries')
    adjacent_objects=tag_neighbours(world,boxes,adjacent_planes,adjacent) if adjacent_planes else []
    possible_union=np.zeros(tuple(shape),bool)
    for _,grid in unresolved_grids:possible_union|=grid
    return dict(schema='eco65_real_rgbd_scene_v1',frame='base_link',world=world,
        observation_id=frame.observation_id,q_capture=list(observation.q_capture),T_base_camera=W.tolist(),
        unknown_policy=config['unknown_policy'],unknown_voxels=int(unknown.sum()),
        unknown_collision_voxels=0 if cleared_unknown else int(unknown.sum()),
        user_confirmed_clear_unknown_voxels=int((unknown&~shadow&~possible_union).sum()) if cleared_unknown else 0,
        unreconstructed_detections=unreconstructed,neighbor_shadow_voxels=int(shadow.sum()),
        outside_workspace_ignored=outside_ignored,unresolved_neighbor_extrusion=extrusion_records,
        **({'outside_workspace_duplicates':outside_duplicates} if outside_duplicates else {}),
        neighbor_shadow_clipped_pieces=shadow_clipped_pieces,
        unresolved_carton_obstacles=unresolved_records,
        confirmed_stack_support=stack_evidence,
        adjacent_contact=dict(policy=adjacent,targets=adjacent_records,planes=adjacent_planes,objects=adjacent_objects) if adjacent else None,
        neighbor_shadow_depth_m=float(neighbor_depth_m) if cleared_unknown and neighbor_depth_m else None,
        target_envelope_points=config.get('target_envelope_points','OBSTACLE'),
        target_envelope_points_basis=config.get('target_envelope_points_basis') if assign_envelope else None,
        target_envelope_points_margin_m=float(config.get('target_envelope_points_margin_m',0.)) if assign_envelope else None,
        target_envelope_points_evidence='USER_FIELD_CONFIRMATION_FALSE_OBSTACLES_NOT_SENSOR_OBSERVATION' if assign_envelope else None,
        unknown_clearance_basis=config.get('unknown_clearance_basis') if cleared_unknown else None,
        unknown_clearance_evidence='USER_FIELD_CONFIRMATION_NOT_SENSOR_OBSERVATION' if cleared_unknown else None,
        observed_voxels=int(measured.sum()),target_local_scene=evidence,observed_supports=supports,
        upper_carton_pointcloud_artifacts=artifact_evidence,
        near_target_measured_extent_runs=tight_runs,near_target_refined_runs=refined_runs,near_target_refined_boxes=refined_boxes,
        near_target_subcell_m=NEAR_TARGET_SUBCELL_M,near_target_refine_gap_m=NEAR_TARGET_REFINE_GAP_M,
        camera_facing_measured_extent_runs=camera_side_runs,
        camera_facing_rule='USER_CONFIRMED_CLEAR_ONLY_CAMERA_SIDE_TO_MEASURED_EXTENT_FAR_SIDE_FULL_CELL' if cleared_unknown else 'NOT_APPLIED_OCCUPIED_POLICY_FULL_CELLS',target_local_rules=dict(plane_band_m=TARGET_PLANE_BAND_M,
            pixel_band_px=TARGET_PIXEL_BAND_PX,flying_depth_jump_m=FLYING_DEPTH_JUMP_M,near_target_m=NEAR_TARGET_M,
            measured_extent_pad_m=MEASURED_EXTENT_PAD_M,support_window_m=[-SUPPORT_BELOW_M,SUPPORT_ABOVE_M]),
        measured_clear_regions=config.get('measured_clear_regions',[]),
        self_returns_removed=removed_self,self_filter_pose='q_capture',
        layout_explained_depth_removed=layout_removed,layout_replaced_volumes=len(volumes),
        imported_simulation_objects=0,hardware_execution='NOT_RUN')
