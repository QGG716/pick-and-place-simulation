"""One receiver list shared across all grip bindings, including the front fallback."""
import numpy as np

from . import release_pose as rp
from .geometry import corners

GAP = .050


def surfaces(height, h, policy):
    """Nominal STEP top centres, without the collision world's ±sensor uncertainty padding."""
    specs = rp.belts(policy)
    configured = {b['id']:b for b in specs['belts']}
    if set(configured) != {'layout_part_356','layout_part_387'}:
        raise ValueError('TRANSVERSE_RECEIVERS_UNVERIFIED')
    found = {}
    for b in height.mechanism.boxes(h):
        if b['id'] not in configured:
            continue
        if b['role'] != 'LIFT_TOP':
            raise ValueError('TRANSVERSE_RECEIVER_NOT_ON_LIFT')
        P = height.T_base_cad @ b['pose']
        verts = corners(P,b['size'])
        high = verts[np.argsort(verts[:,2])[-4:]]
        centre = high.mean(0)
        limits = np.array([high[:,:2].min(0),high[:,:2].max(0)])
        spec = configured[b['id']]
        if (np.ptp(high[:,2]) > .0005 or
                np.max(abs(limits-np.array([spec['x_m'],spec['y_m']]).T)) > .001):
            raise ValueError('TRANSVERSE_RECEIVER_GEOMETRY_MISMATCH')
        found[b['id']] = dict(spec,top_z_m=float(centre[2]),reserve_m=specs['reserve_m'],
                              nominal_top_vertices_m=high.tolist())
    return [found[k] for k in configured]


def transverse(measurement):
    return measurement['layer']=='LOWER' or measurement.get('upper_followup_transverse', False)


def points(bindings, policy, belts, *, compact=False, nearest=False):
    limit = 2 if compact else 3
    if not transverse(bindings[0]['layer_measurement']):
        region = policy['position_region']
        a,b = region['x_m']
        y = float(np.mean(region['y_m']))
        return [dict(xy=[x,y],receiver=None,coordinates='TCP') for x in dict.fromkeys(((a+b)/2,a) if compact else ((a+b)/2,a,b))]
    fits = []
    for belt in belts:
        extent = np.array([belt['x_m'],belt['y_m']])
        xy = extent.mean(1)
        usable = np.ptp(extent,axis=1)-2*belt['reserve_m']
        options = []
        for b in bindings:
            size = np.asarray(b['measured_box']['size_m'])
            # The gripped face is local +Z. With -X suction, the upright carton has its depth along X.
            if b['grip_face']=='top':
                shapes = [size[:2],size[:2][::-1]]
            else:
                j = int(np.argmax(abs(np.asarray(b['measured_box']['pose'])[2,:2])))
                shapes = [size[[2,1-j]]]
            for shape in shapes:
                margin = (usable-shape)/2
                if np.all(margin>=0):
                    options.append(margin)
        if options:
            room = max(options,key=lambda m:(min(m),max(m)))
            fits.append((belt,xy,room))
    if not fits:
        return []
    result = []
    def add(belt,p):
        xy = np.round(p,6).tolist()
        if not any(x['xy']==xy and x['receiver']['id']==belt['id'] for x in result):
            result.append(dict(xy=xy,receiver=belt,coordinates='MEASURED_FOOTPRINT_CENTRE'))
    if bindings[0]['layer_measurement'].get('upper_followup_transverse'):
        # A wrist behind the YZ plate needs lateral space from the base.
        b,xy,room = max(fits, key=lambda f: abs(f[1][1]))
        add(b, xy)
        axis = int(np.argmax(room))
        if room[axis] > .002:
            for sign in (-1, 1):
                if len(result)>=limit:break
                add(b, xy + sign*np.eye(2)[axis]*(room[axis]-.002))
        return result
    if nearest:
        # The same points, the belt beside the carton first: the shorter carried turn (user 2026-12-22).
        y = float(np.asarray(bindings[0]['measured_box']['pose'])[1,3])
        fits.sort(key=lambda f: abs(f[1][1]-y))
    for b,xy,_ in fits:
        if len(result)>=limit:return result
        add(b,xy)
    b,xy,room = max(fits,key=lambda f:(min(f[2]),max(f[2])))
    axis = int(np.argmax(room))
    for sign in (-1,1):
        if len(result)>=limit:
            break
        if room[axis]>.002:
            add(b,xy+sign*np.eye(2)[axis]*(room[axis]-.001))
    return result


def goal_for(box, nominal, actual, point, belt, start_z):
    """Freeze the turn from the nominal grip. Translate using the actual contact attachment."""
    m = box['measured_box']
    P = np.asarray(m['pose'])
    nominal_rel = np.linalg.inv(nominal)@P
    rel = np.linalg.inv(actual)@P
    size = m['size_m']
    yz = belt is not None and box['grip_face']=='front'
    if yz:
        goal,_ = rp.tool_yz_goal(point,nominal,nominal_rel,size,start_z,belt['top_z_m']+GAP)
        turns = [0.]
    else:
        angle = np.arctan2(point[1],point[0])-np.arctan2(nominal[1,3],nominal[0,3])
        goal = rp.oriented_goal([*point,start_z],rp.turned(nominal,angle)[:3,:3])
        turns = rp.edge_turns(goal[:3,:3],nominal_rel[:3,:3])
    for turn in turns:
        g = rp.turned(goal,turn)
        if belt is None:
            return g,rel,dict(mode='TOOL_DOWN',turn_rad=turn)
        # Select ONE rotation by nominal containment, before trying any IK. Never change it on a path retry.
        g[:2,3] = point-(g[:3,:3]@nominal_rel[:3,3])[:2]
        if not rp.footprint_on_belt(g,nominal_rel,size,belt)['inside']:
            continue
        g[:2,3] = point-(g[:3,:3]@rel[:3,3])[:2]
        g[2,3] += belt['top_z_m']+GAP-corners(g@rel,size)[:,2].min()
        fit = rp.footprint_on_belt(g,rel,size,belt)
        if not fit['inside']:
            break
        return g,rel,dict(mode=rp.TOOL_YZ_MODE if yz else 'TOOL_DOWN',turn_rad=turn,footprint=fit)
    return None,rel,dict(reason='CARRIED_CARTON_FOOTPRINT_NOT_INSIDE_THE_TRANSVERSE_BELT')


def yz_seed(model, goal, qe):
    """ECO65 elbow-up seed for a -X release, J5 axis down. Native IK still required."""
    offsets = [j.origin[:3, 3] for j in model.robot.joints]
    base = model.world_from_base @ model.robot.base_transform
    flange = np.linalg.inv(base) @ goal @ np.linalg.inv(model.tool.matrix)
    w = flange[:3, 3] - flange[:3, 2]*offsets[5][1] - offsets[0]
    r2 = w[:2] @ w[:2] - offsets[3][2]**2
    if r2 <= 0:
        return None
    radial = np.sqrt(r2)
    j1 = rp.wrap(np.arctan2(-w[1], -w[0]) + np.arctan2(offsets[3][2], radial))
    x, z = -radial-offsets[1][0], w[2]-offsets[4][1]
    a, b = offsets[2][0], offsets[3][0]
    cos3 = (x*x + z*z - a*a - b*b) / (2*a*b)
    if abs(cos3)>1:
        return None
    j3 = -np.arccos(cos3)
    j2 = np.arctan2(x, z) - np.arctan2(b*np.sin(j3), a+b*cos3)
    return [j1, j2, j3, -np.pi-j2-j3, j1-np.pi/2, qe[5]]


def option(planner,box,nominal,actual,point,belt,qe,sub,tag,client,cancelled,row):
    if (getattr(planner,'site',{}).get('layered_pick') or {}).get('direct_lazy_poses'):
        from .layered_direct import context, reserve_release
        reserve_release(context(planner,box,cancelled),box,nominal,point,belt)
    goal,rel,detail = goal_for(box,nominal,actual,point,belt,planner.release_policy['start_height_m'])
    row['layered_goal'] = detail
    if goal is None:
        row['reason'] = detail['reason']
        return None
    detail['tcp'] = goal.tolist()
    seeds = [list(qe)] + planner.spread_seeds()
    followup = box.get('layer_measurement', {}).get('upper_followup_transverse')
    if followup:
        seed = yz_seed(planner.coordinate_model, goal, qe)
        if seed is not None:
            seeds[-1] = seed
    solutions,_ = planner.endpoint_ik(goal,seeds,sub,'release-region-ik-'+tag,
                                      cancelled,list(qe),client=client)
    detail['ik_solutions'] = len(solutions)
    def rank(solution):
        delta = np.asarray(solution) - qe
        if followup:
            # A continuous -X plate uses constant J2+J3+J4 and J1-J5.
            return (abs(sum(delta[1:4])) + abs(delta[0]-delta[4]), np.sum(abs(delta)))
        return np.sum(abs(delta))
    for q in sorted(solutions, key=rank):
        T = planner.coordinate_model.tcp(q)
        if detail['mode']==rp.TOOL_YZ_MODE:
            check = rp.check_tool_yz(goal,T,rel[:3,:3])
            check['valid'] &= check['carton_vertical_axis_tilt_deg']<=rp.FK_AXIS_TOLERANCE_DEG
        else:
            check = rp.check(goal,T)
            check['edge_alignment'] = rp.edge_check(T,rel[:3,:3])
            check['valid'] &= check['edge_alignment']['valid']
        check.update(lowered_by_m=0.,tool_orientation=detail['mode'])
        if belt:
            f = rp.footprint_on_belt(T,rel,box['measured_box']['size_m'],belt)
            row['belt_footprint'] = check['actual_footprint'] = f
            if not f['inside'] or abs(f['drop_to_belt_m']-GAP)>rp.FK_POSITION_TOLERANCE_M:
                continue
        if check['valid']:
            return np.asarray(q),goal,check
    row['reason'] = 'RELEASE_FK_OR_GAP_FAILED' if len(solutions) else 'NO_RELEASE_IK_INCONCLUSIVE'
    return None
