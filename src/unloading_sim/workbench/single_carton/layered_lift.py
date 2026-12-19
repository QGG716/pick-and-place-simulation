"""Offline preparation. No serial transport, executor, or UI entry point."""
from copy import deepcopy
from dataclasses import dataclass
import numpy as np

from . import lift
from .lift_height import LiftHeight, swept_hit
from .layered_release import GAP
from .geometry import obb_overlap_depth
from .self_filter import RobotSelfFilter
from ...eco65.site_mechanism import FIXED


def simulated_config(config):
    model = config['layered_pick']['lift']
    cal = model.get('calibration') or {}
    if (model['mode']!='SIMULATED_BOARD' or cal.get('mode')!='TWO_POINT' or
            not str(cal.get('basis','')).startswith('SIMULATION_ONLY')):
        raise ValueError('SIMULATED_CALIBRATION_REQUIRED')
    site = deepcopy(config['site_layout'])
    sensor = site['lift']['sensor']
    sensor.pop('calibration_file',None)
    sensor['calibration'] = deepcopy(cal)
    return dict(config,site_layout=site)


def travel(height):
    if not height.calibrated:
        raise ValueError('LIFT_CALIBRATION_INVALID')
    cal = height.sensor['calibration']
    if cal['mode']!='TWO_POINT':
        raise ValueError('LIFT_TWO_POINT_CALIBRATION_REQUIRED')
    p,q = sorted(cal['points'],key=lambda x:x['reading_m'])
    readings = np.array([p['reading_m'],q['reading_m']])
    overall = np.array([p['overall_height_m'],q['overall_height_m']])
    slope = np.diff(overall)[0]/np.diff(readings)[0]
    if not .9<=slope<=1.1 or np.diff(overall)[0]<.05:
        raise ValueError('LIFT_SCALE_UNVERIFIED')
    control = lift.settings(height.config)
    board = np.asarray(control['target_range_mm'])/1000
    safe = np.asarray(height.config['layered_pick']['lift']['safe_overall_m'],float)
    if safe.shape!=(2,) or not np.all(np.isfinite(safe)):
        raise ValueError('LIFT_SAFETY_LIMIT_INVALID')
    datum = height.mechanism.overall_height_cad_m
    margin = height.sensor['uncertainty_m']
    mechanical = np.array(height.range_m)+datum
    spans = np.vstack((safe,mechanical,overall,overall[0]+(board-readings[0])*slope))
    bounds = np.array([spans[:,0].max()+margin,spans[:,1].min()-margin])
    mm = 1000*(readings[0]+(bounds-overall[0])/slope)
    lo,hi = int(np.ceil(mm[0]-1e-8)),int(np.floor(mm[1]+1e-8))
    if lo>=hi:
        raise ValueError('LIFT_NO_USABLE_SPAN')
    limits = [height.canonical(k)['h_m'] for k in (lo,hi)]
    return dict(source='SIMULATED_TWO_POINT_NOT_FIELD_VERIFIED',board_mm=[lo,hi],h_m=limits,
                mechanical_overall_m=mechanical.tolist(),safe_overall_m=safe.tolist(),datum_m=datum,
                sensor_margin_m=margin,calibration=cal,controller_range_mm=control['target_range_mm'])


def target(bottom,low,high):
    if not np.all(np.isfinite([bottom,low,high])) or low>=high:
        raise ValueError('BELT_SURFACE_RANGE_INVALID')
    request = bottom-GAP
    below = request<low-1e-10
    capped = request>high+1e-10
    return dict(bottom_rest_m=bottom,requested_m=request,min_m=low,max_m=high,
                target_m=None if below else float(np.clip(request,low,high)),
                status='BELOW_MINIMUM_PENDING' if below else 'CAPPED_AT_MAXIMUM' if capped else 'IN_RANGE',
                clipped_m=request-high if capped else 0.)


def board_target(height,limits,m):
    lo,hi = limits['board_mm']
    a,b = limits['h_m']
    if not a-1e-8<=m<=b+1e-8:
        raise ValueError('LIFT_TARGET_OUT_OF_RANGE')
    return int(round(lo+(m-a)/(b-a)*(hi-lo)))


def sweep(planner, height, q, start, end, boxes, scene):
    """Conservative interval boxes include the belt hinge, slider extremum and lift interior."""
    u = height.sensor['uncertainty_m']
    lo,hi = min(start,end)-u,max(start,end)+u
    model = RobotSelfFilter(planner.init['parameters']['robot_description'],planner.coordinate_model,conservative_sweep=True)
    solids = model.world_solids(np.asarray(q,float))
    if not solids:
        raise ValueError('SWEEP_ROBOT_SOLIDS_MISSING')
    hit = swept_hit(height.mechanism,height.T_base_cad,lo,hi,solids)
    record = dict(h_interval_m=[lo,hi],robot_solids=len(solids),robot_hit=hit)
    if hit:
        return dict(record,status='SWEEP_ROBOT_BLOCKED')
    # Only external obstacles. Fixed machine parts are the constraints of the one-DOF mechanism.
    objects = [o for o in scene['world'] if o['category'] not in ('workspace_boundary','site_layout_cad')]
    objects += [dict(id=b['id'],pose=b['pose'],size=b['size_m']) for b in boxes]
    for i,o in enumerate(objects):
        if 'convex_mesh' in o:
            vertices = np.asarray(o['convex_mesh']['vertices'])
            T = np.array(o['pose'],float)
            T[:3,3] += T[:3,:3]@((vertices.min(0)+vertices.max(0))/2)
            objects[i] = dict(o,pose=T,size=np.ptp(vertices,axis=0))
    if not objects:
        return dict(record,status='CLEAR',stack_obstacles=0)
    poses = np.asarray([o['pose'] for o in objects])
    halves = np.asarray([o['size'] for o in objects])/2
    bounds = np.einsum('nij,nj->ni',abs(poses[:,:3,:3]),halves)
    gap = planner.site['pair_clearance']['clearance_m']
    for b in height.mechanism.boxes(lo,hi):
        if b['role']==FIXED:
            continue
        T = height.T_base_cad @ b['pose']
        half = np.array(b['size'])/2
        near = np.all(abs(T[:3,3]-poses[:,:3,3])<=bounds+abs(T[:3,:3])@half+gap,axis=1)
        for i in np.flatnonzero(near):
            if obb_overlap_depth(T,half,poses[i],halves[i])>-gap:
                return dict(record,status='SWEEP_STACK_BLOCKED',pair=[b['id'],objects[i]['id']])
    return dict(record,status='CLEAR',stack_obstacles=len(objects))


@dataclass
class Interlocks:
    stationary: bool
    clear: bool
    holding: bool = False
    stopped: bool = False
    active: bool = False

    def prepare(self):
        if self.stopped:
            raise ValueError('CANCELLED')
        if self.active or not self.stationary or self.holding:
            raise ValueError('LIFT_INTERLOCK_ACTIVE_OR_HELD')
        if not self.clear:
            raise ValueError('RECEIVER_NOT_CLEAR')


class FakeBoard:
    """Virtual time, simulated 0x83 feedback. Only an idle preparation can request motion."""
    def __init__(self,mm,control,locks):
        self.mm = self.goal = mm
        self.control,self.locks = control,locks
        self.now = 10.
        self.state,self.result = lift.READY,0
        self.lag = self.offset = 0
        self.stuck = False
        self.events = []
        self.generation = 0

    def query(self):
        raw = bytes([self.state,self.result])+self.mm.to_bytes(2,'big')+self.goal.to_bytes(2,'big')
        r = lift.parse_report(lift.QUERY,raw,self.now-self.lag)
        if not 0<=self.now-r.received_s<=self.control['status_max_age_s']:
            raise ValueError('LIFT_FEEDBACK_STALE')
        if r.result or r.state==lift.FAULT:
            raise ValueError('LIFT_FAULT:'+str(r.result))
        return r

    def settled(self,height):
        rows = []
        for _ in range(3):
            self.now += height.sensor['stationary_window_s']*.55
            r = self.query()
            if r.state!=lift.READY:
                raise ValueError('LIFT_NOT_SETTLED')
            rows.append(r)
        return height.for_frame(rows,r.current_mm,int(self.now*1e9))

    def prepare(self,mm,height,sweep_check,cancelled=lambda:False):
        self.locks.prepare()
        if cancelled():
            raise ValueError('CANCELLED')
        self.generation += 1
        before,_ = self.settled(height)
        lo,hi = travel(height)['board_mm']
        if not lo<=mm<=hi or not lo<=self.mm<=hi:
            raise ValueError('LIFT_TARGET_OUT_OF_RANGE')
        tol = self.control['arrival_tolerance_mm']
        if abs(mm-self.mm)>tol:
            check = sweep_check(before['h_m'],height.canonical(mm)['h_m'])
            self.events.append(check)
            if check['status']!='CLEAR':
                raise ValueError(check['status'])
            self.locks.prepare()
            if cancelled():
                raise ValueError('CANCELLED')
            self.goal,self.state = mm,4
            self.events.append(dict(kind='SIMULATED_MOVE',target_mm=mm))
            began=last=self.now
            try:
                while self.state!=lift.READY:
                    self.locks.prepare()
                    if cancelled():
                        raise ValueError('CANCELLED')
                    self.now+=self.control['poll_moving_s']
                    if self.now-began>=self.control['motion_timeout_s']:
                        raise ValueError('LIFT_MOTION_TIMEOUT')
                    if self.now-last>=self.control['progress_timeout_s']:
                        raise ValueError('LIFT_STALLED')
                    if not self.stuck:
                        delta = self.goal+self.offset-self.mm
                        self.mm+=max(-10,min(10,delta))
                        if abs(delta)<=10:
                            self.state=lift.READY
                        last=self.now
                    self.query()
                if abs(self.mm-mm)>tol:
                    raise ValueError('LIFT_NOT_AT_TARGET')
            except Exception:
                self.events.append(dict(kind='SIMULATED_STOP'))
                self.state=6
                raise
        self.locks.prepare()
        if cancelled():
            raise ValueError('CANCELLED')
        state,feedback=self.settled(height)
        if abs(self.mm-mm)>tol:
            raise ValueError('LIFT_NOT_AT_TARGET')
        return state,feedback

    def confirm(self,height,state,generation):
        if self.locks.stopped:
            raise ValueError('CANCELLED')
        if not self.locks.clear:
            raise ValueError('RECEIVER_NOT_CLEAR')
        fresh,_ = self.settled(height)
        if generation!=self.generation or fresh!=state:
            raise ValueError('HEIGHT_CHANGED_REOBSERVE_REPLAN')
