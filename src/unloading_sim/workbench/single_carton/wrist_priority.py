"""Rank current upper-front poses. Nothing in a reference is an IK seed or a permit."""
import numpy as np

from . import posture
from .detach_priority import LIMITS

KEY = 'upper_front_references'
HIGH = 'OUTWARD_RISE_090MM'


def validate(settings):
    refs = settings[KEY]
    if not isinstance(refs, list) or not refs:
        raise ValueError('INVALID_FRONT_REFERENCES')
    for r in refs:
        if (not isinstance(r, dict) or set(r) != {'source','axis','start_j5_sign','seals','rise_m',*LIMITS}
                or not isinstance(r['source'], str) or not r['source'].strip()
                or r['axis'] != '+Z' or r['seals'] != 9 or r['rise_m'] not in (.01,.09)
                or type(r['start_j5_sign']) is not int or r['start_j5_sign'] not in (-1,1)):
            raise ValueError('INVALID_FRONT_REFERENCE')
        for k,n in [('size_m',3),('center_m',3),('contact_deg',6),('top_m',1)]:
            a = [r[k]] if n == 1 else r[k]
            if (not isinstance(a,list) or len(a)!=n or
                    any(type(x) not in (float,int) or not np.isfinite(x) for x in a)
                    or (k=='size_m' and min(a)<=0)):
                raise ValueError('INVALID_FRONT_REFERENCE_'+k)
        if r['start_j5_sign'] * r['contact_deg'][4] <= 0:
            raise ValueError('INVALID_FRONT_WRIST')


def match(refs, box, q):
    m = box.get('layer_measurement') or {}
    if (not refs or q is None or box.get('grip_face')!='front' or m.get('layer')!='UPPER'
            or m.get('frame')!='base_link' or m.get('bottom_source')!='MEASURED_CORNERS'
            or np.shape(q)!=(6,) or not np.isfinite(q).all() or posture.wrist_flipped(q,q) is None):
        return None
    try:
        b = box['measured_box']
        center = np.asarray(b['pose'],float)[:3,3]
        size = np.asarray(b['size_m'],float)
        top = float(m['top_m'])
        bottom = float(m['bottom_rest_m'])
        if (center.shape!=(3,) or size.shape!=(3,) or not np.all(size>0)
                or not np.isfinite(bottom) or not bottom<top):
            return None
    except (TypeError,ValueError,KeyError,IndexError):
        return None
    features = dict(center_m=center, size_m=size, top_m=top)
    valid = [r for r in refs if r['start_j5_sign']==np.sign(np.sin(q[4])) and
             all(np.max(np.abs(np.asarray(v)-r[k]))<=LIMITS[k] for k,v in features.items())]
    return valid[0] if len(valid)==1 else None


def branch(ref, candidate, contact):
    if not ref or contact is None:
        return False
    single = candidate['contact_search'].get('single_contact') or {}
    angles = np.degrees(contact)
    return bool(single.get('long_side_toward')==ref['axis'] and
                len(candidate['active_ids'])==ref['seals'] and angles.shape==(6,) and
                ref['start_j5_sign']*np.sin(contact[4])>0 and
                np.max(np.abs(angles-ref['contact_deg']))<=LIMITS['contact_deg'])


def promote(site, profiles, q, box, candidate, screen, actual_q, actual):
    """The screened branch can change during native contact or a branch retry."""
    from .planner import (detach_outward_clearances, detach_outward_rise_amount,
                          detach_outward_rise, detach_pull_extent, pull_extent, add_outward_rise)
    ref = match(site['layered_pick'].get(KEY), box, q)
    if not ref:
        return None
    pre = branch(ref,candidate,screen.get('contact_q'))
    final = branch(ref,candidate,actual_q)
    info = dict(source=ref['source'],precheck_match=pre,contact_match=final,
                applied=False,requested_rise_m=ref['rise_m'])
    if not (pre and final and any(k=='OUTWARD' for k,_ in profiles)
            and detach_outward_clearances(site)[0]==.06 and detach_outward_rise_amount(site)==.01):
        return info
    extent = pull_extent(box,candidate,detach_pull_extent(site))[0]
    goal = np.array(actual,copy=True)
    goal[:3,3] += np.asarray(candidate['face']['normal'])*(extent+.06)
    add_outward_rise(goal,actual,box,detach_outward_rise(site),ref['rise_m'])
    if ref['rise_m']==.09:
        profiles.insert(0,(HIGH,goal))  # Leave the original OUTWARD in place, including on re-audit.
    return dict(info,applied=True,extent_m=extent,clearance_m=.06,goal=goal.tolist(),
                goal_delta_m=(goal[:3,3]-actual[:3,3]).tolist())


def risk(q, goal):
    """Raw, unwrapped joint displacement is a lower bound on sent travel."""
    if goal is None:
        return None
    d = np.abs(np.degrees(np.subtract(goal,q)))[3:]
    flip = posture.wrist_flipped(goal,q)
    reason = ('J5_CROSSING' if flip else 'J6_LARGE_TRAVEL' if d[2]>=150 else
              'J4_LARGE_TRAVEL' if d[0]>=180 else None)
    return dict(reason=reason, j5_flip=flip, wrist_deg=d.tolist())


def travel(q, policy):
    q = np.asarray(q,float)
    # The fixed flange/TCP and world/base offsets leave relative rotation angles invariant.
    R = posture._batch_transforms(policy,q)['link_6'][:,:3,:3]
    cos = (np.einsum('ijk,ijk->i',R[1:],R[:-1])-1)*.5
    return dict(joints_deg=np.degrees(np.abs(np.diff(q,axis=0)).sum(axis=0)).tolist(),
                j5_range_deg=np.degrees([q[:,4].min(),q[:,4].max()]).tolist(),
                j5_crossed=bool(np.any(np.sin(q[:,4])*np.sin(q[0,4])<=0)),
                tcp_rotation_deg=float(np.degrees(np.arccos(np.clip(cos,-1,1))).sum()))


def score(segments, policy):
    paths = [np.array([p['q'] for p in s['prepared']['points']]) for s in segments]
    return dict(approach=travel(paths[0],policy),full=travel(np.concatenate(paths),policy),
                duration_s=sum(s['prepared']['send_duration_s'] for s in segments))


def partition(q, result):
    """Keep a screened solution intact. Park only untried branches or a cached first solution."""
    s = result['screen']
    first = s.get('approach_q')
    if first is None:
        return None, []
    now, later = [], []
    for i, goal in enumerate([first, *s.get('pending_branches',())]):
        metric = risk(q,goal)
        if i==0 and s.get('contact_q') is not None:
            contact = risk(q,s['contact_q'])
            if contact['reason']:
                metric = contact
        (later if metric['reason'] else now).append((goal,i==0,metric))
    return now, later


def resolve(planner, q, world, box, item, branches, guard, cancelled):
    """No repeated IK batch, pose registration, or check of an already screened branch."""
    row,c,sub,result = item
    for k,(goal,cached,metric) in enumerate(branches):
        guard()
        if cached:
            screen = result['screen']
        else:
            tool = planner.coordinate_model.tool.matrix
            flange = np.asarray(c['tcp_pose']) @ np.linalg.inv(tool)
            attachment = np.linalg.inv(flange) @ box['pose']
            screen = planner.endpoint_precheck(q,world,box,c,attachment,sub,cancelled,
                branches_override=[goal],label=f'-wrist-{len(row["branch_checks"])}')
        row['branch_checks'].append(dict(approach_q=list(goal),cached=cached,metric=metric,
                                         conclusion=screen['conclusion']))
        if screen['conclusion']=='CLEAR':
            return row,c,sub,dict(result,screen=dict(screen,pending_branches=[x[0] for x in branches[k+1:]]))
    return None
