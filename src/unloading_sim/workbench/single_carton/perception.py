"""Hugging Face detector backends and immutable stopped RGB-D associations."""
from dataclasses import dataclass, asdict
from pathlib import Path
from time import monotonic, monotonic_ns
import json
import time
import numpy as np
from ..contracts import DetectionResult, Source, HOST_SESSION
from ..detection import metric_points
from .. import timing
from .geometry import recover


from .hf_detector_core import carton_nms, MAX_TARGETS  # noqa: F401  (re-exported)


def detection_result(frame,boxes,inference=None):
    """Bind detector boxes to the frame they were computed on."""
    if len(boxes)>MAX_TARGETS:raise ValueError('TOO_MANY_TARGETS_FOR_SINGLE_CARTON_OBSERVATION')
    extra={} if inference is None else dict(inference=inference)
    items=tuple(dict(label=str(b['label']),score=float(b['score']),bbox_xyxy=[float(x) for x in b['bbox_xyxy']],center_m=None,
        frame_id='camera_optical',geometry_kind='DETECTION_ONLY',**extra,
        **({'suppressed_stack_boxes':b['suppressed_stack_boxes']} if b.get('suppressed_stack_boxes') else {})) for b in boxes)
    return DetectionResult(frame.observation_id,frame.stamp.source,monotonic_ns(),items,(),
                           'HF_GROUNDING_DINO_ACTUAL_INFERENCE'+('' if inference is None else '_'+inference['backend']))


def segmentation_result(frame,detection,masks,ious,inference=None):
    """Bind one same-frame mask per detection; shapes and counts are checked."""
    if detection.observation_id!=frame.observation_id:raise ValueError('SAM_FRAME_MISMATCH')
    if len(masks)!=len(detection.detections) or len(ious)!=len(masks):raise ValueError('SAM_RESULT_COUNT_MISMATCH')
    shape=frame.rgb.shape[:2]
    if any(np.asarray(m).shape!=shape or np.asarray(m).dtype!=bool for m in masks):raise ValueError('SAM_MASK_SHAPE_MISMATCH')
    extra={} if inference is None else dict(inference=inference)
    items=tuple(dict(item,geometry_kind='SEGMENTATION_REQUIRES_CUBOID_RECOVERY',sam_predicted_iou=float(iou),**extra)
                for item,iou in zip(detection.detections,ious))
    return DetectionResult(frame.observation_id,frame.stamp.source,monotonic_ns(),items,tuple(masks),
                           'HF_GROUNDING_DINO_SAM_ACTUAL_INFERENCE'+('' if inference is None else '_'+inference['backend']))


class HuggingFaceGroundingSAM:
    """Local in-process inference (CPU or a local CUDA device)."""
    loading_status='正在加载本地模型'
    def __init__(self, dino_directory, sam_directory, device='cpu', prompt='carton . box .',
                 box_threshold=.35, text_threshold=.30, cpu_threads=2, **_):
        from .hf_detector_core import GroundingSamCore
        self.core=GroundingSamCore(dino_directory,sam_directory,device,prompt,box_threshold,text_threshold,cpu_threads)
        self.description=f'本地 {device}'
    def detect_boxes(self,frame):
        return detection_result(frame,self.core.detect(frame.rgb))
    def segment(self,frame,detection):
        if detection.observation_id!=frame.observation_id:raise ValueError('SAM_FRAME_MISMATCH')
        masks,ious=self.core.segment(frame.rgb,[item['bbox_xyxy'] for item in detection.detections])
        return segmentation_result(frame,detection,masks,ious)
    def detect(self,frame):
        return self.segment(frame,self.detect_boxes(frame))


def make_detector(**config):
    """Factory selected by detector.backend; no silent fallback between them."""
    backend=config.get('backend','local')
    if backend=='local':return HuggingFaceGroundingSAM(**config)
    if backend=='remote_ssh':
        from .remote_detector import RemoteGroundingSAM
        return RemoteGroundingSAM(**config)
    raise ValueError('UNKNOWN_DETECTOR_BACKEND:'+str(backend))
make_detector.loading_status='正在加载检测模型'


@dataclass(frozen=True)
class Observation:
    frame: object
    q_start: tuple
    q_capture: tuple
    robot_sample: dict
    stationary_samples: tuple
    generation: int
    world_camera: tuple
    world_tcp_start: tuple
    capture_checks: dict | None = None
    # A carton planned from the previous carton's release pose (continuous job batch.next_carton_start
    # RELEASE_POSE_DIRECT, user decision 2026-12-09): its empty return keeps the batch head's J1.
    return_j1_rad: float | None = None
    # The lift height frozen with this frame (lift_height, user 2026-12-16): the state the static layer is built
    # from, and the board reports behind it. None: no lift on the link, the configured fixed height.
    lift_state: dict | None = None
    lift_evidence: dict | None = None

    def metadata(self):
        f=self.frame
        return dict(observation_id=f.observation_id,serial=f.device_id,rgb_number=f.rgb_number,
            depth_number=f.depth_number,rgb_device_time=asdict(f.rgb_device_time),depth_device_time=asdict(f.depth_device_time),
            stamp=asdict(f.stamp),intrinsics=f.intrinsics,depth_scale_m=f.depth_scale_m,stream=f.stream,
            q_start=self.q_start,q_capture=self.q_capture,robot_sample=self.robot_sample,
            stationary_samples=self.stationary_samples,generation=self.generation,
            T_world_camera=self.world_camera,T_world_tcp_start=self.world_tcp_start,
            capture_checks=self.capture_checks,
            association='HOST_RECEIPT_PROXIMITY_WITH_MEASURED_STATIONARY_WINDOW_NOT_HARDWARE_TRIGGER',
            **({} if self.lift_state is None else dict(lift_state=self.lift_state,lift_evidence=self.lift_evidence)),
            **({} if self.return_j1_rad is None else dict(return_j1_rad=self.return_j1_rad)))


def validate_robot(sample,now,max_age=.1):
    if (not sample or sample.get('source')!='LIVE' or not 0<=now-sample.get('received_s',-1)<=max_age
            or sample.get('alarm',True) or not sample.get('enabled',False)):
        raise ValueError('LIVE_ROBOT_STALE_DISCONNECTED_OR_FAULT')
    q=np.asarray(sample.get('q'),float)
    if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('INVALID_REAL_JOINTS')
    return q


class CaptureRejected(ValueError):
    def __init__(self,reason,evidence):
        super().__init__(reason);self.evidence=dict(evidence)


# The stationary criteria (unchanged values; one definition shared by stationary_checks,
# FreezeGate.seed and the FreezeGate diagnostics, round 2 task 2026-12-05 section 2.5).
STATIONARY_WINDOW_S=.4
STATIONARY_MAX_GAP_S=.1
STATIONARY_RANGE_DEG=.02
STATIONARY_SPEED_DEG_S=.5
# User decision 2026-12-14 "'关节在 0.55 s 内的变化不超过 0.02°'，这个阈值太严格了，要放宽" (field job 89ae9ad9: after the
# empty return the arm ended 0.17 deg off its goal and still converging; the recheck frame waited 4 s and the job
# ended OBSERVATION_TIMEOUT). ``stationary_rule`` {mode: RELAXED_POSITION_RANGE, range_deg, basis} (top level of the
# configuration; absent = 0.02 deg unchanged): the position range of the stationary rule becomes range_deg
# (0.02 < range_deg <= 0.2, the speed bound over the window) for this process - the freeze, standing observation,
# recheck frame and every other stationary_checks caller. Window 0.4 s, history 0.55 s, gap 0.1 s, speed 0.5 deg/s,
# frame age 100 ms and the 30 ms joint/frame pairing stay: with the speed bound the joints move at most 0.015 deg
# between a frame and its paired sample. The start tolerance (0.02 deg) and hard cap (0.5 deg) are not changed; the
# continuous job replans the approach from the live joints when a plan's start is between them (see job.py).
# range_deg 0.1 in the field variant is the implementer's value (stationary encoder jitter <= 0.006 deg).
STATIONARY_RULE_MODE='RELAXED_POSITION_RANGE'
_STATIONARY=dict(range_deg=STATIONARY_RANGE_DEG,setting=None)


def stationary_rule(config):
    value=(config or {}).get('stationary_rule')
    if value is None:return None
    r=value.get('range_deg') if isinstance(value,dict) else None
    if (not isinstance(value,dict) or set(value)-{'mode','range_deg','basis'} or value.get('mode')!=STATIONARY_RULE_MODE
            or type(r) not in (int,float) or not STATIONARY_RANGE_DEG<r<=STATIONARY_SPEED_DEG_S*STATIONARY_WINDOW_S
            or not str(value.get('basis','')).strip()):
        raise ValueError(f'STATIONARY_RULE_INVALID: {{mode: {STATIONARY_RULE_MODE}, range_deg 0.02-0.2, basis}}')
    return dict(mode=STATIONARY_RULE_MODE,range_deg=float(r),basis=str(value['basis']))


def configure_stationary(config):
    """Set this process's stationary position range from ``stationary_rule`` (absent: 0.02 deg). Returns the setting."""
    setting=stationary_rule(config)
    _STATIONARY.update(range_deg=STATIONARY_RANGE_DEG if setting is None else setting['range_deg'],setting=setting)
    return setting


def stationary_range_deg():
    return _STATIONARY['range_deg']


def stationary_checks(history):
    """Use controller-measured speed when present, retaining the position bound.

    Differentiating quantized encoder positions at irregular RPC intervals can
    invent speed spikes on a stationary robot. Missing measured speed still
    uses the conservative finite-difference check, never an assumed zero.
    """
    if len(history)<2:return dict(stationary=False,window_s=0.,samples=len(history))
    values=np.asarray([h['q'] for h in history]);times=np.array([h['received_s'] for h in history])
    dt=np.diff(times)
    if np.any(dt<=0):raise ValueError('NONMONOTONIC_STATIONARY_FEEDBACK')
    measured=all(h.get('velocity_source')=='MEASURED_UDP_SPEED' and
        np.asarray(h.get('velocity')).shape==(6,) and np.isfinite(h['velocity']).all() for h in history)
    speed=float(np.max(abs(np.asarray([h['velocity'] for h in history])))) if measured else float(np.max(abs(np.diff(values,axis=0)/dt[:,None])))
    spread=float(np.max(np.ptp(values,axis=0)));window=float(times[-1]-times[0]);gap=float(dt.max())
    limit=stationary_range_deg()
    return dict(stationary=bool(window>=STATIONARY_WINDOW_S and gap<=STATIONARY_MAX_GAP_S and spread<=np.deg2rad(limit)
                                and speed<=np.deg2rad(STATIONARY_SPEED_DEG_S)),
        **({} if _STATIONARY['setting'] is None else dict(range_limit_deg=limit,range_rule=STATIONARY_RULE_MODE)),
        window_s=window,samples=len(history),max_gap_s=gap,range_deg=float(np.rad2deg(spread)),
        speed_deg_s=float(np.rad2deg(speed)),speed_source='MEASURED_UDP_SPEED' if measured else 'FINITE_DIFFERENCE_OF_ACTUAL_SAMPLES')


def capture_status(d):
    def value(key,scale=1):return '—' if d.get(key) is None else f'{d[key]*scale:.1f}'
    return (f"准备取景 {d.get('elapsed_s',0):.1f}/4.0 s · {d.get('waiting','等待数据')}\n"
            f"停稳窗口 {d.get('window_s',0):.3f}/0.400 s · 位置范围 {d.get('range_deg',0):.4f}/{stationary_range_deg():.4f}° · "
            f"速度 {d.get('speed_deg_s',0):.3f}/0.500°/s ({d.get('speed_source','等待反馈')})\n"
            f"RGB-D 年龄 {value('frame_age_s',1000)}/100 ms · 关节配对差 {value('pair_skew_s',1000)}/30 ms")


class FreezeGate:
    """One poll of the stationary RGB-D/joint association (shared by freeze and
    the standing observation, 2026-11-25): identical criteria and thresholds.

    poll() reads one service snapshot, keeps the 0.55 s stationary history and
    returns an immutable Observation for the backend's current frame when every
    check passes, else None; the reason is in ``diagnostic``. ``not_before_ns``
    rejects frames (and joint samples) received before that host receipt time.
    """
    def __init__(self,backend,service,model,calibration,*,not_before_ns=None):
        if calibration is None or calibration.parent_frame!='link_1':raise ValueError('FIELD_LINK1_CAMERA_CALIBRATION_REQUIRED')
        self.backend,self.service,self.model,self.calibration=backend,service,model,calibration
        self.generation=backend.observation_generation;self.history=[];self.last=None
        self.not_before_ns=not_before_ns;self.diagnostic=dict(waiting='等待新反馈')
        self.first_stationary=None;self.polls=0
    def seed(self,samples):
        """Start the history with joint samples the cycle already received (after_cycle,
        decision Q 2026-12-03); only samples at or after ``not_before_ns`` are kept, and of
        those only the trailing run that is itself at rest by the unchanged position, speed
        and gap bounds (as if this gate had been started when that run began: a gate that
        sees motion is restarted, see StandingObserver). The 0.4 s window is still required."""
        kept=[]
        for sample in samples:
            if self.not_before_ns is not None and sample['received_s']*1e9<self.not_before_ns:continue
            if kept and sample['received_s']<=kept[-1]['received_s']:continue
            kept.append(dict(sample))
        start=len(kept)
        while start>0:
            d=stationary_checks(kept[start-1:])
            if len(kept)-start+1>=2 and not (d['max_gap_s']<=STATIONARY_MAX_GAP_S and d['range_deg']<=stationary_range_deg()
                                             and d['speed_deg_s']<=STATIONARY_SPEED_DEG_S):break
            start-=1
        for sample in kept[start:]:
            self.history.append(sample);self.last=sample['sequence']
        self.seeded=len(self.history)
    def poll(self,clock=monotonic,start=None):
        self.polls+=1
        backend=self.backend
        sample=self.service.snapshot();now=clock();q=validate_robot(sample,now)
        if self.not_before_ns is not None and sample['received_s']*1e9<self.not_before_ns:
            self.diagnostic=dict(waiting='等待新会话关节反馈');return None
        if sample['sequence']!=self.last:
            self.history.append(dict(sample));self.last=sample['sequence']
        self.history=[h for h in self.history if sample['received_s']-h['received_s']<=.55
                      and (self.not_before_ns is None or h['received_s']*1e9>=self.not_before_ns)]
        extra={} if start is None else dict(elapsed_s=clock()-start)
        diagnostic=dict(stationary_checks(self.history),**extra,waiting='等待连续停稳反馈');self.diagnostic=diagnostic
        if diagnostic['stationary']:
            if self.first_stationary is None:self.first_stationary=timing.now()
            diagnostic['waiting']='等待本会话新 RGB-D'
            frame=backend.frame
            if (frame is not None and backend.sample_state(frame.stamp,'camera')=='LIVE_VALID' and frame.stamp.host_session==HOST_SESSION
                    and (self.not_before_ns is None or frame.stamp.received_monotonic_ns>=self.not_before_ns)):
                if frame.stamp.source!=Source.LIVE:raise ValueError('REAL_OBSERVATION_REQUIRED')
                rt,dt=frame.rgb_device_time,frame.depth_device_time
                if (not frame.device_id or frame.rgb_number is None or frame.depth_number is None or
                        rt.value_ms is None or dt.value_ms is None or rt.domain!=dt.domain or
                        abs(rt.value_ms-dt.value_ms)>1000/float(frame.stream.get('fps',30))+1):
                    raise ValueError('UNTRACEABLE_OR_UNPAIRED_RGB_DEPTH_FRAMESET')
                age=(monotonic_ns()-frame.stamp.received_monotonic_ns)/1e9
                paired=min(self.history,key=lambda h:abs(h['received_s']-frame.stamp.received_monotonic_ns/1e9))
                skew=abs(paired['received_s']-frame.stamp.received_monotonic_ns/1e9)
                diagnostic.update(frame_age_s=age,pair_skew_s=skew,waiting='等待帧年龄及关节配对达标',
                                  rgb_number=frame.rgb_number,depth_number=frame.depth_number)
                if not 0<=age<=.10:diagnostic['waiting']='RGB-D 年龄不合格'
                elif skew>.03:diagnostic['waiting']='RGB-D 与关节配对差超过 30 ms'
                else:
                    if self.generation!=backend.observation_generation:raise ValueError('CONNECTION_CHANGED_DURING_CAPTURE')
                    # The scissor lift on the main board: its standing height belongs to the frame (absent: unchanged).
                    lift_state=lift_evidence=None
                    lift_for_frame=getattr(backend,'lift_for_frame',None)
                    if callable(lift_for_frame):
                        lift_state,lift_evidence,waiting=lift_for_frame(frame.stamp.received_monotonic_ns)
                        if waiting:
                            diagnostic['waiting']=waiting;return None
                    capture=tuple(paired['q']);T=self.model.camera(capture,self.calibration)['T_world_camera']
                    return Observation(frame,tuple(q),capture,dict(paired),tuple(self.history),self.generation,
                        tuple(map(tuple,T)),tuple(map(tuple,self.model.tcp(q))),dict(diagnostic,waiting='已锁定'),
                        lift_state=lift_state,lift_evidence=lift_evidence)
        elif diagnostic.get('range_deg',0)>stationary_range_deg():diagnostic['waiting']=f'关节位置变化超过 {stationary_range_deg():g}°'
        elif diagnostic.get('speed_deg_s',0)>STATIONARY_SPEED_DEG_S:diagnostic['waiting']=f'关节速度超过 {STATIONARY_SPEED_DEG_S:g}°/s'
        elif diagnostic.get('max_gap_s',0)>STATIONARY_MAX_GAP_S:diagnostic['waiting']=f'连续关节反馈间隔超过 {STATIONARY_MAX_GAP_S*1000:g} ms'
        return None


def freeze(backend,service,model,calibration,*,cancelled=lambda:False,clock=monotonic,sleep=time.sleep,progress=lambda _:None):
    gate=FreezeGate(backend,service,model,calibration);start=clock();reported=-1.
    # Measurement only: when the stationary window first passed (host monotonic).
    wall_start=timing.now()
    while clock()-start<4:
        if cancelled():raise ValueError('CANCELLED')
        observation=gate.poll(clock,start)
        if observation is not None:
            locked=timing.now();first=gate.first_stationary if gate.first_stationary is not None else locked
            timing.add('freeze.wait_stationary',wall_start,first-wall_start,polls=gate.polls)
            timing.add('freeze.wait_frame_and_pairing',first,locked-first,
                       frame_age_s=gate.diagnostic.get('frame_age_s'),pair_skew_s=gate.diagnostic.get('pair_skew_s'),
                       stationary_window_s=gate.diagnostic.get('window_s'))
            return observation
        if clock()-reported>=.25:
            progress(capture_status(gate.diagnostic));reported=clock()
        sleep(.01)
    diagnostic=gate.diagnostic;diagnostic['elapsed_s']=clock()-start
    raise CaptureRejected('准备观测未完成（停稳取景超时）：\n'+capture_status(diagnostic)+
                          '\nNO_FRESH_STATIONARY_RGBD_JOINT_PAIR_WITHIN_30_MS',diagnostic)


def reconstruct(observation,result,geometry=None,workspace_bounds_m=None,pool=None,options=None):
    f=observation.frame
    if result.source!=Source.LIVE or result.observation_id!=f.observation_id or len(result.masks)!=len(result.detections):
        raise ValueError('SAME_FRAME_REAL_SEGMENTATION_REQUIRED')
    return recover_boxes(f,observation.world_camera,result.detections,result.masks,geometry,workspace_bounds_m,pool=pool,options=options)


def _clipped_fit_mask(masks,i):
    """box_recovery_early_reject (round 3 5.2): the mask measured_instance fits first (the mask minus
    nested instances) has a pixel within 2 px of the image border, the exact test of _recover_measured."""
    from .instance_fit import nested_children
    fit=np.asarray(masks[i],bool)
    children=nested_children(masks,i)
    if children:
        fit=fit.copy()
        for child in children:fit&=~np.asarray(masks[child['detection_index']],bool)
    return bool(fit[:2].any() or fit[-2:].any() or fit[:,:2].any() or fit[:,-2:].any())


def _recover_one(f,points,world_camera,item,masks,i,geometry,policy,options=None):
    """One detection's box: ('BOX', box) or ('REJECTED', reason, evidence). A pure function of its
    inputs (round 2 3.2: the serial loop and the box_recovery_processes children both run it).
    ``options`` (round 3 5.2/5.3, box_recovery_options.options): early reject, implementation."""
    options=options or {};implementation=options.get('implementation','PYTHON')
    from .measured_envelope import IMPLEMENTATION
    from .geometry import ADJACENT_FACE_EDGE,adjacent_face_edge_policy,NONPERPENDICULAR_FACES,nonperpendicular_faces_policy
    token=IMPLEMENTATION.set(implementation);edge=adjacent_face_edge_policy(geometry)
    state=None if edge is None else dict(policy=edge,used=False);edge_token=ADJACENT_FACE_EDGE.set(state)
    try:
        out=_recover_one_body(f,points,world_camera,item,masks,i,geometry,policy,options,implementation)
        if out[0]=='REJECTED' and state is not None and state['used']:
            # adjacent_face_edge_policy never costs a carton: refused with the wider band, recovered as before.
            ADJACENT_FACE_EDGE.set(None)
            out=_recover_one_body(f,points,world_camera,item,masks,i,geometry,policy,options,implementation)
        fitted=nonperpendicular_faces_policy(geometry)
        if (fitted is not None and out[0]=='REJECTED' and
                (out[2] or {}).get('measurement_failure')=='MASK_MIXED_NEIGHBOR_OR_NONCUBOID'):
            # nonperpendicular_faces_policy: only a carton the unchanged recovery refuses gets here; if this
            # fails too the original refusal stands.
            ADJACENT_FACE_EDGE.set(None if edge is None else dict(policy=edge,used=False))
            fitted_token=NONPERPENDICULAR_FACES.set(fitted)
            try:again=_recover_one_body(f,points,world_camera,item,masks,i,geometry,policy,options,implementation)
            finally:NONPERPENDICULAR_FACES.reset(fitted_token)
            if again[0]=='BOX' and (again[1].get('quality') or {}).get('nonperpendicular_faces'):out=again
        return out
    finally:ADJACENT_FACE_EDGE.reset(edge_token);IMPLEMENTATION.reset(token)


def _recover_one_body(f,points,world_camera,item,masks,i,geometry,policy,options,implementation):
    mask=masks[i]
    try:
        with timing.span('reconstruct.box',detection_index=i,mask_pixels=int(np.count_nonzero(mask)) if timing.ENABLED else None):
            if policy=='UNKNOWN_PER_INSTANCE':
                from .observed_surface import observed_surface
                from .geometry import GeometryRejected
                evidence=observed_surface(points,mask,world_camera)
                evidence.update(size_policy=policy,size_policy_basis=geometry['size_policy_basis'])
                raise GeometryRejected('INSTANCE_FULL_EXTENT_UNBOUNDED',evidence)
            elif policy=='MEASURED_PER_INSTANCE':
                # An inactive historical prior can still be present in the
                # field file. Never let it select or fill this route.
                early=None
                if options.get('early_reject') and _clipped_fit_mask(masks,i):
                    # box_recovery_early_reject (round 3 5.2): the measurement cannot succeed; the
                    # unchanged fallback below decides, from observed_surface (which must succeed).
                    from .observed_surface import observed_surface
                    try:early=observed_surface(points,mask,world_camera)
                    except ValueError:early=None
                if early is not None:
                    from .geometry import GeometryRejected
                    from .box_recovery_options import EARLY_RULE
                    evidence=dict(early_reject=dict(status='EARLY_REJECT',rule=EARLY_RULE,basis=options['early_reject']['basis']))
                    evidence.update(early)
                    evidence.update(size_policy=policy,size_policy_basis=geometry['size_policy_basis'],
                        prior_applied=False,full_extent_bounded=False,full_dimensions_m=None,
                        measurement_failure='EARLY_REJECT_MEASUREMENT_SKIPPED:BOX_ENVELOPE_CLIPPED_BY_IMAGE')
                    from .visibility_geometry import bound_visible_carton
                    box,bounds=bound_visible_carton(f,world_camera,evidence,implementation)
                    evidence['visibility_bounds']=bounds
                    if box is None:raise GeometryRejected('HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD',evidence)
                if early is None:
                  try:
                      from .measured_envelope import max_carton_extent,single_face_policy,continuation_policy,missing_boundary_policy,common_edge_policy,image_border_policy,side_cut_policy
                      from .site_scene import own_mask_claim_policy
                      from .instance_fit import measured_instance
                      from .coplanar_seam import policy as seam_policy
                      from .stereo_shadow import policy as shadow_policy
                      from .rgb_color_boundary import policy as colour_policy
                      from .geometry import clipped_side_consistency_policy
                      from .far_edge_length import recovery_options as type_length_options
                      box=measured_instance(points,masks,i,world_camera,rgb=f.rgb,
                          maximum=max_carton_extent(geometry),seam_policy=seam_policy(geometry),
                          bbox=item.get('bbox_xyxy'),shadow_policy=shadow_policy(geometry),
                          colour_policy=colour_policy(geometry),single_face=single_face_policy(geometry),
                          continuation_policy=continuation_policy(geometry),
                          own_mask_first=own_mask_claim_policy(geometry) is not None,
                          missing_policy=missing_boundary_policy(geometry),edge_policy=common_edge_policy(geometry),
                          border_policy=image_border_policy(geometry),side_cut_policy=side_cut_policy(geometry),
                          clipped_side_consistency=clipped_side_consistency_policy(geometry),type_length=type_length_options(geometry))
                  except ValueError as failure:
                      from .observed_surface import observed_surface
                      from .geometry import GeometryRejected
                      evidence=dict(getattr(failure,'evidence',None) or {})
                      try:evidence.update(observed_surface(points,mask,world_camera))
                      except ValueError as patch_error:evidence['observed_surface_error']=str(patch_error)
                      evidence.update(size_policy=policy,size_policy_basis=geometry['size_policy_basis'],
                          prior_applied=False,full_extent_bounded=False,full_dimensions_m=None,
                          measurement_failure=str(failure))
                      box=None
                      if evidence.get('observed_face'):
                          from .visibility_geometry import bound_visible_carton
                          box,bounds=bound_visible_carton(f,world_camera,evidence,implementation)
                          evidence['visibility_bounds']=bounds
                      if box is None:
                          raise GeometryRejected('HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD',evidence) from failure
                box.update(size_policy=policy,size_policy_basis=geometry['size_policy_basis'],prior_applied=False)
            elif geometry and geometry.get('prior_size_m'):
                from .partial_geometry import recover_partial
                box=recover_partial(points,mask,world_camera,rgb=f.rgb,
                    prior=geometry['prior_size_m'],dimension_tolerance_m=geometry.get('dimension_tolerance_m',.008))
            else:box=recover(points,mask,world_camera,rgb=f.rgb)
        box.update(id=f.observation_id+'-carton-'+str(i),detection_index=i,detection=item)
        return ('BOX',box)
    except ValueError as e:return ('REJECTED',str(e),getattr(e,'evidence',None))


def _recover_one_child(frame,world_camera,item,masks,i,geometry,policy,options=None):
    """box_recovery_processes child: the same metric points from the same frame, then _recover_one."""
    return _recover_one(frame,metric_points(frame),world_camera,item,masks,i,geometry,policy,options)


# User decision 2026-12-14 "D按你的意见改" (field job 38a94eaa round 3, frame 182f91af: detection 4, a small white
# object on the floor behind the stack, score 0.26, had no valid depth in its mask - the frame was refused
# UNBOUNDED_INSTANCE_GEOMETRY before any search; the 48 valid returns of an 8 px ring around it lie 1.77-2.3 m away,
# base x ~-1.77 m, outside the workspace). ``geometry.no_depth_detection_policy`` {mode:
# RING_DEPTH_OUTSIDE_WORKSPACE_IS_OUTSIDE, ring_px, min_ring_points, basis} (absent = unchanged): a detection with
# no valid return in its mask (the same validity as the outside-workspace rule: finite, 0.1-3 m) whose ring of
# ring_px pixels around the mask (other detections' pixels included) has at least min_ring_points valid returns,
# every one outside the workspace bounds, is taken as wholly outside the workspace (OUTSIDE_WORKSPACE_IGNORED, no
# obstacle), recorded with its ring evidence. One ring return inside the workspace keeps the old handling. Proposed
# by the implementer as option D and chosen by the user; ring_px 8 and min_ring_points 20 are the implementer's
# values (133 field observations of 2026-12-07..14: this is the only detection without mask depth; a 12 px ring
# reaches 16 returns 0.68 m away). It assumes a detected object without returns stands as far as what surrounds it.
# Its option ``own_far_returns`` {mode: OWN_RETURNS_BEYOND_THE_VALID_RANGE_ALL_OUTSIDE, basis} (absent = unchanged; field
# 2026-12-15, tree 20261215-eeaae8e, jobs aabf23f0 / c92c1a3e / a6fdda0f: a small carton and a red bag on the floor
# 3.3-4.4 m away were detected with every mask pixel returning beyond the 3 m validity cap and so did their rings; they
# became whole-range camera-ray obstacles through the approach): before the ring, a mask whose own returns beyond the
# validity range (finite, z >= 3 m) number at least min_ring_points and cover at least half its pixels, every one outside
# the workspace bounds, is wholly outside the workspace too (same rule and record, ``own_far_returns`` evidence). The
# returns are the object's own measured surface, only used for this decision; 3 m stays the obstacle validity cap. Half
# the mask is the implementer's value.
NO_DEPTH_RING_MODE='RING_DEPTH_OUTSIDE_WORKSPACE_IS_OUTSIDE'
# Box recovery skips a mask overlapping an earlier one by this IoU or more (same object, no record of its own).
DUPLICATE_MASK_IOU=.95
OWN_FAR_RETURNS_MODE='OWN_RETURNS_BEYOND_THE_VALID_RANGE_ALL_OUTSIDE'
OWN_FAR_RETURNS_MIN_MASK_FRACTION=0.5


def no_depth_detection_policy(geometry):
    value=(geometry or {}).get('no_depth_detection_policy')
    if value is None:return None
    ring=value.get('ring_px',8) if isinstance(value,dict) else None
    count=value.get('min_ring_points',20) if isinstance(value,dict) else None
    far=value.get('own_far_returns') if isinstance(value,dict) else None
    if (not isinstance(value,dict) or set(value)-{'mode','ring_px','min_ring_points','basis','own_far_returns'} or value.get('mode')!=NO_DEPTH_RING_MODE
            or type(ring) is not int or not 2<=ring<=20 or type(count) is not int or not 5<=count<=500 or not str(value.get('basis','')).strip()
            or ('own_far_returns' in value and (not isinstance(far,dict) or set(far)!={'mode','basis'}
                                                or far.get('mode')!=OWN_FAR_RETURNS_MODE or not str(far.get('basis','')).strip()))):
        raise ValueError(f'NO_DEPTH_DETECTION_POLICY_INVALID: {{mode: {NO_DEPTH_RING_MODE}, ring_px 2-20, min_ring_points 5-500, basis, '
                         f'own_far_returns (optional) {{mode: {OWN_FAR_RETURNS_MODE}, basis}}}}')
    out=dict(mode=NO_DEPTH_RING_MODE,ring_px=ring,min_ring_points=count,basis=str(value['basis']))
    if far is not None:out['own_far_returns']=dict(mode=OWN_FAR_RETURNS_MODE,basis=str(far['basis']))
    return out


def no_depth_ring_outside(points,world_camera,mask,workspace_bounds_m,policy):
    """no_depth_detection_policy: the evidence dict when the ring of a mask without valid depth lies wholly
    outside the workspace, else None."""
    import cv2
    from .geometry import transform
    r=policy['ring_px']
    mask=np.asarray(mask,bool);lo,hi=np.asarray(workspace_bounds_m)
    far=policy.get('own_far_returns')
    if far is not None:
        own=mask&np.isfinite(points).all(-1)&(points[...,2]>=3.)
        surface=transform(world_camera,points[own])
        inside=int(np.count_nonzero(np.all((surface>=lo)&(surface<=hi),axis=1))) if len(surface) else 0
        if (len(surface)>=policy['min_ring_points'] and len(surface)>=OWN_FAR_RETURNS_MIN_MASK_FRACTION*int(mask.sum())
                and inside==0):
            z=points[own][:,2]
            return dict(rule=NO_DEPTH_RING_MODE,basis=policy['basis'],valid_depth_points=0,
                        own_far_returns=dict(mode=far['mode'],basis=far['basis'],returns=int(len(surface)),mask_pixels=int(mask.sum()),
                                             min_mask_fraction=OWN_FAR_RETURNS_MIN_MASK_FRACTION,returns_inside_workspace=0,
                                             depth_m=[float(z.min()),float(z.max())],
                                             base_x_m=[float(surface[:,0].min()),float(surface[:,0].max())]),
                        workspace_bounds_m=workspace_bounds_m,obstacle_generated=False)
    kernel=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(2*r+1,2*r+1))
    ring=cv2.dilate(mask.astype(np.uint8),kernel).astype(bool)&~mask
    valid=ring&np.isfinite(points).all(-1)&(points[...,2]>.1)&(points[...,2]<3.)
    around=transform(world_camera,points[valid])
    inside=int(np.count_nonzero(np.all((around>=lo)&(around<=hi),axis=1))) if len(around) else 0
    evidence=dict(rule=NO_DEPTH_RING_MODE,basis=policy['basis'],valid_depth_points=0,ring_px=r,ring_pixels=int(ring.sum()),
                  ring_valid_points=int(len(around)),ring_points_inside_workspace=inside,min_ring_points=policy['min_ring_points'],
                  ring_depth_m=None if not len(around) else [float(points[valid][:,2].min()),float(points[valid][:,2].max())],
                  ring_base_x_m=None if not len(around) else [float(around[:,0].min()),float(around[:,0].max())],
                  workspace_bounds_m=workspace_bounds_m,obstacle_generated=False)
    if len(around)>=policy['min_ring_points'] and inside==0:return evidence
    return None


def recover_boxes(f,world_camera,detections,masks,geometry=None,workspace_bounds_m=None,pool=None,options=None):
    """See _recover_boxes; ``options`` (round 3 5.2/5.3) and ECO65_VERIFY_BOX_RECOVERY=1 (the unchanged
    path also run and compared under the D9 carton tolerances, box_recovery_options.compare)."""
    result=_recover_boxes(f,world_camera,detections,masks,geometry,workspace_bounds_m,pool,options)
    if options:
        from . import box_recovery_options as BR
        if BR.verifying():
            reference=_recover_boxes(f,world_camera,detections,masks,geometry,workspace_bounds_m,None,None)
            ok,detail=BR.compare(result,reference);BR.record(ok,detail)
            if not ok:raise RuntimeError('BOX_RECOVERY_MISMATCH:'+str(detail)[:500])
    return result


def _recover_boxes(f,world_camera,detections,masks,geometry=None,workspace_bounds_m=None,pool=None,options=None):
    """Recover boxes from one frame's masks; callers own the frame provenance.

    ``pool`` (box_recovery_processes, round 2 3.2; None = serial, unchanged): a BoxRecoveryPool whose
    children run _recover_one for every kept detection at once; the results are taken in detection
    order and the steps after (duplicates, cuts, demotion) run here exactly as in the serial loop."""
    from .size_policy import size_policy
    policy=size_policy(geometry)
    # round 4 2.1: measurement-only spans (observe.reconstruct.*) splitting the parent's own steps from the
    # children's work; nothing else changes.
    prefilter=timing.span('observe.reconstruct.prefilter');prefilter.__enter__()
    points=metric_points(f);boxes=[];rejected=[];seen=[];work=[]
    no_depth=no_depth_detection_policy(geometry)
    for i,(item,mask) in enumerate(zip(detections,masks)):
        # Also handle old saved observations produced before detector NMS.
        if any(np.count_nonzero(mask&previous)/max(1,np.count_nonzero(mask|previous))>=DUPLICATE_MASK_IOU for previous in seen):continue
        seen.append(mask)
        if workspace_bounds_m is not None:
            from .geometry import transform
            valid=mask&np.isfinite(points).all(-1)&(points[...,2]>.1)&(points[...,2]<3.)
            surface=transform(world_camera,points[valid]);lo,hi=np.asarray(workspace_bounds_m)
            if len(surface) and not np.any(np.all((surface>=lo)&(surface<=hi),axis=1)):
                work.append((i,('REJECTED_OUTSIDE',dict(detection_index=i,reason='OUTSIDE_WORKSPACE_IGNORED',
                    evidence=dict(valid_depth_points=len(surface),all_valid_depth_outside_workspace=True,
                        workspace_bounds_m=workspace_bounds_m,obstacle_generated=False)))))
                continue
            if not len(surface) and no_depth is not None:
                # no_depth_detection_policy (user decision 2026-12-14): judged by the ring around the mask.
                ring=no_depth_ring_outside(points,world_camera,mask,workspace_bounds_m,no_depth)
                if ring is not None:
                    work.append((i,('REJECTED_OUTSIDE',dict(detection_index=i,reason='OUTSIDE_WORKSPACE_IGNORED',evidence=ring))))
                    continue
        work.append((i,None))
    prefilter.__exit__(None,None,None)
    release=None
    if pool is not None:
        pending=[i for i,done in work if done is None]
        with timing.span('observe.reconstruct.dispatch',detections=len(pending)):
            if hasattr(pool,'submit_frame'):futures,release=pool.submit_frame(f,world_camera,detections,masks,pending,geometry,policy,options)
            else:futures={i:pool.submit(f,world_camera,detections[i],masks,i,geometry,policy,options) for i in pending}
    collect=timing.span('observe.reconstruct.collect');collect.__enter__()
    try:
        for i,done in work:
            if done is not None:
                rejected.append(done[1]);continue
            out=futures[i].result() if pool is not None else _recover_one(f,points,world_camera,detections[i],masks,i,geometry,policy,options)
            if out[0]=='BOX':boxes.append(out[1])
            else:rejected.append(dict(detection_index=i,reason=out[1],evidence=out[2]))
    finally:
        if release is not None:
            for x in futures.values():x.cancel()
            import concurrent.futures as _cf
            _cf.wait(list(futures.values()))
            release()
        collect.__exit__(None,None,None)
    from .site_scene import own_mask_claim_policy
    if policy=='MEASURED_PER_INSTANCE' and own_mask_claim_policy(geometry) is not None:
        # Same carton measured twice (field 8af1e4ef); with the own-mask claim
        # policy only, so defaults are unchanged.
        with timing.span('observe.reconstruct.nested_duplicates'):
            boxes,rejected=drop_nested_duplicates(boxes,rejected,points,masks,world_camera)
    from .non_interpenetration import policy as ni_policy,cut_by_other_instances
    setting=ni_policy(geometry) if policy=='MEASURED_PER_INSTANCE' else None
    if setting is not None and boxes:
        from .site_scene import own_mask_claim_policy,SILHOUETTE_ARTIFACT_PX
        with timing.span('observe.reconstruct.cut_by_other_instances',boxes=len(boxes)):
            cut_by_other_instances(boxes,points,masks,world_camera,setting,
                face_band_px=SILHOUETTE_ARTIFACT_PX if own_mask_claim_policy(geometry) is not None else None)
    from .neighbour_seam import policy as seam_neighbour_policy,bound_at_seams
    seam_setting=seam_neighbour_policy(geometry) if policy=='MEASURED_PER_INSTANCE' else None
    if seam_setting is not None and len(boxes)>1:
        # measured_neighbour_seam_policy (user decision 2026-12-09): side-by-side measured cartons end at the seam.
        with timing.span('observe.reconstruct.neighbour_seams',boxes=len(boxes)):bound_at_seams(boxes,seam_setting)
    from .stack_support import demote_resting_lowers
    if policy=='MEASURED_PER_INSTANCE':
        with timing.span('observe.reconstruct.demote_resting_lowers'):boxes,rejected=demote_resting_lowers(boxes,rejected,geometry)
        from .stacked_mask_split import refit_obscured_lowers
        rejected=refit_obscured_lowers(boxes,rejected,masks,points,world_camera,geometry,
            lambda i,fit:_recover_one(f,points,world_camera,detections[i],fit,i,geometry,policy,options))
    return boxes,rejected


NESTED_DUPLICATE_TOLERANCE_M=.01


def _corners_inside(a,b,tolerance):
    from .geometry import corners,rigid,transform
    local=transform(np.linalg.inv(rigid(b['pose'])),corners(a['pose'],a['size_m']))
    return bool(np.all(abs(local)<=np.asarray(b['size_m'],float)/2+tolerance))


def drop_nested_duplicates(boxes,rejected,points=None,masks=None,world_camera=None):
    """Same carton measured twice (field 8af1e4ef, 2026-11-23): a mask that
    contains a smaller detection whose difference could not be fitted falls
    back to its original mask and may then measure the very carton the child
    measured. When both measured boxes coincide (every corner of each inside
    the other within 10 mm) the parent is a synonymous detection of the child
    (deduplication rule of 2026-11-11): the child's box is kept, the parent
    becomes a rejected detection, so its remaining pixels (e.g. a box under
    the carton) stay scene evidence as any unresolved instance."""
    by_index={b['detection_index']:b for b in boxes};drop={}
    for box in boxes:
        fit=box.get('instance_fit') or {}
        if fit.get('used')!='ORIGINAL_MASK_AFTER_DIFFERENCE_FAILED':continue
        mine=box.get('measured_box') or box
        for child in fit.get('excluded',[]):
            other=by_index.get(child['detection_index'])
            if other is None or other['detection_index'] in drop:continue
            theirs=other.get('measured_box') or other
            if _corners_inside(mine,theirs,NESTED_DUPLICATE_TOLERANCE_M) and _corners_inside(theirs,mine,NESTED_DUPLICATE_TOLERANCE_M):
                drop[box['detection_index']]=dict(duplicate_of_detection_index=other['detection_index'],duplicate_of_id=other['id'],
                    rule='EVERY_MEASURED_CORNER_OF_EACH_INSIDE_THE_OTHER',tolerance_m=NESTED_DUPLICATE_TOLERANCE_M,
                    instance_fit=fit,parent_measured_box={k:mine[k] for k in ('pose','size_m')},kept_box_id=other['id'],
                    parent_pixels_retained_as_scene_evidence=True)
                break
    if not drop:return boxes,rejected
    kept=[b for b in boxes if b['detection_index'] not in drop]
    extra=[dict(detection_index=i,reason='DUPLICATE_OF_NESTED_INSTANCE_SAME_MEASURED_BOX',evidence=e) for i,e in drop.items()]
    if points is not None and masks is not None:
        from .observed_surface import observed_surface
        for item in extra:
            # The parent's remaining pixels (e.g. a box under the carton) keep
            # their own observed face for the scene's resting/neighbour rules.
            rest=np.asarray(masks[item['detection_index']],bool)&~np.asarray(masks[item['evidence']['duplicate_of_detection_index']],bool)
            try:item['evidence'].update(observed_surface(points,rest,world_camera),remainder_mask_pixels=int(rest.sum()))
            except ValueError as error:item['evidence']['remainder_observed_surface_error']=str(error)
    return kept,sorted(rejected+extra,key=lambda r:r['detection_index'])


def same_session_start_and_camera(original,current,*,max_joint_rad=np.deg2rad(.01)):
    """Non-scene part of the execute recheck: session, start joints, camera identity."""
    if current.generation!=original.generation:raise ValueError('CONNECTION_OR_CONFIGURATION_CHANGED_REPLAN')
    if np.max(abs(np.asarray(current.q_start)-original.q_start))>max_joint_rad:raise ValueError('START_CHANGED_REPLAN')
    a,b=original.frame,current.frame
    if a.device_id!=b.device_id or a.intrinsics!=b.intrinsics or a.depth_scale_m!=b.depth_scale_m:
        raise ValueError('CAMERA_IDENTITY_CHANGED_REPLAN')


def unchanged(original,current,*,max_joint_rad=np.deg2rad(.01)):
    same_session_start_and_camera(original,current,max_joint_rad=max_joint_rad)
    a,b=original.frame,current.frame
    # The view is stopped at the same q; compare scene depth directly, including
    # surrounding geometry. Never freshen the old exposure timestamp.
    good=(a.depth>0)&(b.depth>0)
    lost=(a.depth>0)&(b.depth==0)
    if lost.sum()/max(1,(a.depth>0).sum())>.01:raise ValueError('SCENE_DEPTH_COVERAGE_LOST_REPLAN')
    if np.mean(good)<.5:raise ValueError('SCENE_RECHECK_INSUFFICIENT_DEPTH')
    change=(abs(a.depth.astype(float)-b.depth)*a.depth_scale_m>.005)&good
    if change.sum()/good.sum()>.01:raise ValueError('TARGET_OR_SCENE_CHANGED_REPLAN')
    # A small newly introduced obstacle must not be diluted by a large stable
    # background. Ignore isolated depth speckles, but reject coherent local
    # changes (including newly missing depth) independently of image fraction.
    import cv2
    _,_,stats,_=cv2.connectedComponentsWithStats((change|lost).astype('uint8'),connectivity=8)
    local_changed=int(stats[1:,cv2.CC_STAT_AREA].max()) if len(stats)>1 else 0
    if local_changed>=9:raise ValueError('LOCAL_SCENE_CHANGED_REPLAN')
    return dict(status='PASS',original_observation_id=a.observation_id,new_observation_id=b.observation_id,
                changed_depth_fraction=float(change.sum()/good.sum()),max_local_changed_pixels=local_changed,
                original_stamp=asdict(a.stamp),new_stamp=asdict(b.stamp))


def target_unchanged(original,current,mask):
    a,b=original.frame,current.frame
    valid=mask&(a.depth>0)&(b.depth>0)
    if valid.sum()<120 or valid.sum()/max(1,(mask&(a.depth>0)).sum())<.95:
        raise ValueError('LOCKED_TARGET_DEPTH_COVERAGE_LOST_REPLAN')
    changed=abs(a.depth.astype(float)*a.depth_scale_m-b.depth.astype(float)*b.depth_scale_m)>.004
    # Colour changes also invalidate a replacement carton at the same depth.
    # This conservative check can reject lighting changes; it never asserts ID
    # from a fresh mask or updates the frozen plan in place.
    appearance=np.mean(abs(a.rgb.astype(float)-b.rgb.astype(float)),axis=-1)>35
    if changed[valid].mean()>.05 or appearance[valid].mean()>.10:
        raise ValueError('LOCKED_TARGET_CHANGED_REPLAN')
