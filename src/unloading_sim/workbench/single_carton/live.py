"""Bounded real vision and independent device supervision. No motion/valve calls."""
from collections import deque
from dataclasses import dataclass
import threading
import time
import cv2
import numpy as np
from ..controlled.ui import ControlledBackend
from ..backend import is_camera
from ..devices import StreamProfile
from .. import timing
from .perception import make_detector


def connection_error(error):
    message=str(error)
    explanations={
        'ROBOT_NETWORK_':'已保存的机器人网络配置未就绪，请检查网络名称、网卡和系统网络权限',
        'ROBOT_ALREADY_OWNED':'机械臂已被其他工作台占用，请先按原会话流程结束操作',
        'SERIAL_IN_USE':'串口已被其他程序占用，请先结束原会话',
        'D435I_CAPTURE_FAILED':'相机已识别，但未取得有效 RGB-D；请检查采集配置、USB 链路及原始原因，然后重试相机',
        'GEMINI335L_CAPTURE_FAILED':'Gemini 335L 已识别，但未取得有效 RGB-D；请检查采集配置、USB 链路及原始原因，然后重试相机',
        'PermissionError':'当前账户没有设备访问权限，请检查串口权限',
        'CONNECTION_FAILED':'无法建立控制器通信，请核对已保存地址、端口和网络',
        'NO_LIVE_UDP_FEEDBACK':'控制器通信已建立，但未收到有效 UDP 关节反馈',
        'UDP_MONITORING_CADENCE_UNSUITABLE':'关节反馈频率或间隔不满足执行监测要求',
        'ModuleNotFoundError':'当前 Python 环境缺少已配置设备的适配器依赖',
        'No such file':'配置的设备路径不存在',
        'EXECUTION_PROCESS_TIMEOUT':'机械臂通信进程未按时回复，停止状态未知；请现场检查',
    }
    prefix=next((text for code,text in explanations.items() if code in message),'设备通信失败，请检查下方原始原因')
    return prefix+'；'+message


@dataclass(frozen=True)
class VisionPacket:
    generation: int
    frame: object
    joint: object
    result: object
    pixels: object


def overlay(frame, result, segmentation):
    if frame.observation_id != result.observation_id:
        raise ValueError('OVERLAY_FRAME_MISMATCH')
    pixels = frame.rgb.copy()
    for i, item in enumerate(result.detections):
        color = (60+(i*53)%170, 220-(i*37)%150, 100+(i*71)%150)
        if segmentation:
            mask = result.masks[i]
            pixels[mask] = (pixels[mask]*.6+np.asarray(color)*.4).astype('uint8')
            contours, _ = cv2.findContours(mask.astype('uint8'), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(pixels, contours, -1, color, 1)
        else:
            x1,y1,x2,y2 = np.round(item['bbox_xyxy']).astype(int)
            cv2.rectangle(pixels, (x1,y1), (x2,y2), color, 2)
            cv2.putText(pixels, f"{i} {item['label']} {item['score']:.3f}",
                        (max(0,x1),max(15,y1-4)),cv2.FONT_HERSHEY_SIMPLEX,.5,color,1)
    pixels.setflags(write=False)
    return pixels



def combined_overlay(frame, result):
    """Live detection boxes and, when present for the same frame, SAM masks in
    one image (observation tab, user request 2026-11-26 "实时检测和分割的结果
    集成到一个框里"). Display only."""
    if frame.observation_id != result.observation_id:
        raise ValueError('OVERLAY_FRAME_MISMATCH')
    pixels = frame.rgb.copy()
    masks = getattr(result, 'masks', None)
    masks = masks if masks is not None and len(masks) == len(result.detections) else ()
    for i, item in enumerate(result.detections):
        color = (60+(i*53)%170, 220-(i*37)%150, 100+(i*71)%150)
        if len(masks):
            mask = np.asarray(masks[i], bool)
            pixels[mask] = (pixels[mask]*.6+np.asarray(color)*.4).astype('uint8')
            contours, _ = cv2.findContours(mask.astype('uint8'), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(pixels, contours, -1, color, 1)
        x1,y1,x2,y2 = np.round(item['bbox_xyxy']).astype(int)
        cv2.rectangle(pixels, (x1,y1), (x2,y2), color, 2)
        cv2.putText(pixels, f"{i} {item['label']} {item['score']:.3f}",
                    (max(0,x1),max(15,y1-4)),cv2.FONT_HERSHEY_SIMPLEX,.5,color,1)
    pixels.setflags(write=False)
    return pixels


def latest_live_packet(outputs, generation):
    """The newest live result of this session: segmentation when it belongs to
    the newest frame, otherwise that frame's detection while SAM still runs."""
    packets = [(stage, outputs.get(stage)) for stage in ('segmentation', 'detection')]
    packets = [(stage, p) for stage, p in packets if p is not None and p.generation == generation]
    if not packets:
        return None, None
    return max(packets, key=lambda sp: (sp[1].frame.rgb_number, sp[0] == 'segmentation'))


class LiveVision:
    """One model owner, current frame + one latest pending frame.

    A task can reserve that one pending slot for an immutable frozen exposure;
    live offers resume as soon as it is consumed. Cancellation never joins GPU.
    Results are two replaceable slots, not an ever-growing UI event queue.
    """
    def __init__(self, config, factory=make_detector):
        self.config=config;self.factory=factory;self.model=None
        self.condition=threading.Condition();self.generation=0;self.pending=None
        self.current=None;self.task_waiter=None;self.closed=False;self.thread=None
        self.outputs={};self.status='等待相机';self.error='';self.dropped=0
        self.stage_status={'detection':'等待相机','segmentation':'等待相机'}
        self.last_offer=None;self.completed=0;self.backend_text=''
        # observation_mode=CONTINUOUS_STANDING: waiters attached to a frame's
        # (live or queued) job by observation id, and the last finished result.
        self.attached={};self.last_result=None
        # live_inference_during_cycle PAUSED (task 2026-12-03 step 4a): display frames
        # are not inferred while a cycle moves; task and standing frames still are.
        self.paused=None
        # Dual Gemini 335L PER_CAMERA_OVERLAP_FUSION (2026-12-07): further cameras whose live
        # frames are inferred too (set by the entry; empty = the unchanged single-camera loop).
        # One latest-frame slot per further camera, served in turn with the primary; their
        # results go to camera_outputs[id], never to the primary's outputs.
        self.side_cameras=set();self.side_pending={};self.camera_outputs={};self.frame_camera={}
        self.last_side_offer={};self.last_side_results={};self.turn_side=False
    FRAME_CAMERA_LIMIT=64
    def _camera_of(self,frame):
        return self.frame_camera.get(frame.observation_id)
    def _remember(self,observation_id,camera):
        """Which further camera a frame came from (lock held); the oldest entries beyond
        FRAME_CAMERA_LIMIT are dropped, never one that is queued or running."""
        self.frame_camera.pop(observation_id,None);self.frame_camera[observation_id]=camera
        busy={job[0].observation_id for job in (self.pending,self.current,*self.side_pending.values()) if job is not None}
        for old in list(self.frame_camera):
            if len(self.frame_camera)<=self.FRAME_CAMERA_LIMIT:break
            if old not in busy and old!=observation_id:del self.frame_camera[old]
    def pause(self,reason):
        with self.condition:
            self.paused=reason
            if self.pending is not None and self.pending[3] is None and self.pending[0].observation_id not in self.attached:
                self.pending=None;self.dropped+=1
            for camera,job in list(self.side_pending.items()):
                if job[0].observation_id not in self.attached:
                    del self.side_pending[camera];self.frame_camera.pop(job[0].observation_id,None);self.dropped+=1
            self.stage_status={stage:reason for stage in self.stage_status}
    def resume(self):
        with self.condition:
            if self.paused is None:return
            self.paused=None;self.last_offer=None
            self.stage_status={stage:'持续运行 · 等待最新帧' for stage in self.stage_status}
            self.condition.notify_all()
    def start(self):
        with self.condition:
            if self.thread:return
            self.thread=threading.Thread(target=self._run,daemon=True,name='continuous-dino-sam')
            self.thread.start()
    def invalidate(self, generation):
        with self.condition:
            self.generation=generation;self.pending=None;self.outputs.clear();self.last_offer=None
            self.side_pending.clear();self.camera_outputs.clear();self.frame_camera.clear()
            self.last_side_offer.clear();self.last_side_results.clear()
            self.stage_status={stage:'新会话 · 等待结果' for stage in self.stage_status}
            if self.task_waiter:
                self.task_waiter['error']='OBSERVATION_INVALIDATED';self.task_waiter['done']=True
            for waiter in self.attached.values():waiter.update(error='OBSERVATION_INVALIDATED',done=True)
            self.last_result=None
            self.condition.notify_all()
    def offer(self,frame,joint,generation,camera=None):
        if camera is not None:return self._offer_side(frame,joint,generation,camera)
        with self.condition:
            if generation!=self.generation or self.closed or self.error:return
            if self.paused is not None:return
            if self.last_offer==frame.observation_id:return
            self.last_offer=frame.observation_id
            if self.pending and (self.pending[3] is not None or self.pending[0].observation_id in self.attached):
                self.dropped+=1;return
            if self.pending:self.dropped+=1
            self.pending=(frame,joint,generation,None);self.condition.notify_all()
    def _offer_side(self,frame,joint,generation,camera):
        """A further camera's live frame (latest wins), only for cameras in side_cameras."""
        with self.condition:
            if camera not in self.side_cameras:return
            if generation!=self.generation or self.closed or self.error or self.paused is not None:return
            if self.last_side_offer.get(camera)==frame.observation_id:return
            self.last_side_offer[camera]=frame.observation_id
            previous=self.side_pending.get(camera)
            if previous is not None:
                if previous[0].observation_id in self.attached:
                    self.dropped+=1;return
                self.frame_camera.pop(previous[0].observation_id,None);self.dropped+=1
            self._remember(frame.observation_id,camera)
            self.side_pending[camera]=(frame,joint,generation,None);self.condition.notify_all()
    def infer_frozen(self,frame,generation,cancelled=lambda:False,*,progress=lambda _:None,camera=None):
        waiter={'done':False};started=time.monotonic();reported=-1.
        with self.condition:
            if generation!=self.generation:raise ValueError('OBSERVATION_INVALIDATED')
            if self.task_waiter:raise ValueError('VISION_TASK_ALREADY_PENDING')
            if self.error:raise RuntimeError(self.error)
            if camera is not None:self._remember(frame.observation_id,camera)
            if timing.ENABLED:waiter['timing_queued_s']=timing.now()
            self.task_waiter=waiter;self.pending=(frame,None,generation,waiter);self.condition.notify_all()
            try:
                while not waiter['done']:
                    if cancelled() or self.closed:raise ValueError('CANCELLED')
                    if self.error:raise RuntimeError(self.error)
                    now=time.monotonic()
                    if now-reported>=.25:
                        stage=self.status if self.current and self.current[3] is waiter else '等待当前帧推理结束后处理已锁定帧'
                        progress(f'起始点已锁定 · 本次 RGB/depth #{frame.rgb_number}/{frame.depth_number}\n'+
                                 f'{stage} · 等待/处理 {now-started:.1f} s\n'+
                                 '复用同一模型；任务图像与关节保持冻结，实时结果不替换任务数据')
                        reported=now
                    self.condition.wait(.02)
                if 'error' in waiter:raise ValueError(waiter['error'])
                return waiter['result']
            finally:
                if self.pending and self.pending[3] is waiter:self.pending=None
                self.task_waiter=None
    def infer_standing(self,frame,generation,cancelled=lambda:False,camera=None):
        """Same-frame detection + SAM for a standing observation (2026-11-25).

        The frame passed the stationary gate when it arrived, so it is usually
        the live job already queued or running: the waiter joins that job (same
        model, same frame) instead of queueing the frame again. Otherwise it is
        queued as the latest frame. A task's frozen frame is never displaced.
        """
        waiter={'done':False};oid=frame.observation_id
        with self.condition:
            if generation!=self.generation:raise ValueError('OBSERVATION_INVALIDATED')
            if self.error:raise RuntimeError(self.error)
            if self.last_result is not None and self.last_result[:2]==(oid,generation):return self.last_result[2]
            side=self.last_side_results.get(camera) if camera is not None else None
            if side is not None and side[:2]==(oid,generation):return side[2]
            if camera is not None:self._remember(oid,camera)
            running=self.current is not None and self.current[0].observation_id==oid and self.current[2]==generation
            queued=(self.pending is not None and self.pending[0].observation_id==oid) or any(
                job[0].observation_id==oid for job in self.side_pending.values())
            if not (running or queued):
                if self.pending is not None and self.pending[3] is not None:raise ValueError('VISION_TASK_ALREADY_PENDING')
                if self.pending is not None:self.dropped+=1
                self.pending=(frame,None,generation,None);self.condition.notify_all()
            self.attached[oid]=waiter
            try:
                while not waiter['done']:
                    if cancelled() or self.closed:raise ValueError('CANCELLED')
                    if self.error:raise RuntimeError(self.error)
                    self.condition.wait(.02)
                if 'error' in waiter:raise ValueError(waiter['error'])
                return waiter['result']
            finally:
                if self.attached.get(oid) is waiter:del self.attached[oid]
    def snapshot(self):
        with self.condition:return dict(self.outputs),self.status,self.error
    def camera_snapshot(self):
        """{camera id: {stage: VisionPacket}} of the further cameras (display only)."""
        with self.condition:return {camera:dict(stages) for camera,stages in self.camera_outputs.items()}
    def retry(self):
        with self.condition:
            self.error='';self.condition.notify_all()
    def _publish(self,stage,frame,joint,generation,result):
        packet=VisionPacket(generation,frame,joint,result,overlay(frame,result,stage=='segmentation'))
        with self.condition:
            if generation!=self.generation or self.closed:return
            camera=self._camera_of(frame)
            if camera is None:self.outputs[stage]=packet
            else:self.camera_outputs.setdefault(camera,{})[stage]=packet
    def _take(self):
        """The next job (lock held): task and attached frames first, then the primary's and the
        further cameras' latest live frames in turn. Without further cameras: the pending slot."""
        if self.pending is not None and (self.pending[3] is not None or self.pending[0].observation_id in self.attached):
            job=self.pending;self.pending=None;return job
        for camera in sorted(self.side_pending):
            if self.side_pending[camera][0].observation_id in self.attached:return self.side_pending.pop(camera)
        if self.pending is not None and (not self.side_pending or not self.turn_side):
            job=self.pending;self.pending=None;self.turn_side=bool(self.side_pending);return job
        camera=sorted(self.side_pending)[0];self.turn_side=False
        return self.side_pending.pop(camera)
    def _run(self):
        while True:
            with self.condition:
                while not self.closed and (self.error or (self.pending is None and not self.side_pending)):self.condition.wait(.1)
                if self.closed:return
                job=self._take();self.current=job
            frame,joint,generation,waiter=job
            # Measurement only: time the frozen task frame; never record live frames.
            measured=timing.ENABLED and waiter is not None
            if measured and 'timing_queued_s' in waiter:
                timing.add('vision.frozen_frame_queue_wait',waiter['timing_queued_s'],timing.now()-waiter['timing_queued_s'])
            scope=(lambda:timing.tags(vision_job='frozen_task')) if measured else timing.suppressed
            try:
                if self.model is None:
                    self.status=getattr(self.factory,'loading_status','正在加载本地模型')
                    with scope(),timing.span('vision.model_load'):self.model=self.factory(**self.config)
                    self.backend_text=getattr(self.model,'description','')
                self.status='检测处理中'
                self.stage_status['detection']='检测处理中';self.stage_status['segmentation']='等待同帧检测'
                with scope(),timing.span('vision.detect'):detected=self.model.detect_boxes(frame)
                self._publish('detection',frame,joint,generation,detected)
                self.stage_status['detection']='检测已完成 · 持续运行'
                with self.condition:
                    if generation!=self.generation:continue
                self.status='SAM 分割处理中'
                self.stage_status['segmentation']='SAM 分割处理中'
                with scope(),timing.span('vision.segment'):segmented=self.model.segment(frame,detected)
                self._publish('segmentation',frame,joint,generation,segmented)
                with self.condition:
                    if waiter and generation==self.generation:
                        waiter.update(done=True,result=segmented)
                    if generation==self.generation:
                        camera=self._camera_of(frame)
                        if camera is None:self.last_result=(frame.observation_id,generation,segmented)
                        else:self.last_side_results[camera]=(frame.observation_id,generation,segmented)
                        attached=self.attached.get(frame.observation_id)
                        if attached is not None:attached.update(done=True,result=segmented)
                    self.completed+=1;self.status='持续运行 · 等待最新帧'+(' · '+self.backend_text if self.backend_text else '')
                    self.stage_status['segmentation']='分割已完成 · 持续运行'
            except Exception as exc:
                with self.condition:
                    if generation==self.generation:
                        self.error=f'{type(exc).__name__}: {exc}';self.status='模型加载 / 推理失败'
                    if waiter:waiter.update(done=True,error=str(exc))
                    attached=self.attached.get(frame.observation_id)
                    if attached is not None:attached.update(done=True,error=str(exc))
            finally:
                with self.condition:
                    self.current=None
                    if frame.observation_id not in self.attached and not (waiter and not waiter.get('done')):
                        self.frame_camera.pop(frame.observation_id,None)
                    self.condition.notify_all()
    def close(self):
        with self.condition:
            self.closed=True;self.pending=None;self.outputs.clear();self.side_pending.clear();self.condition.notify_all()
        # GPU work owns no hardware/Tk handles and may finish in the background.
        # A remote session is closed off the caller's thread, never awaited.
        if hasattr(self.model,'close'):threading.Thread(target=self.model.close,daemon=True,name='detector-close').start()


def camera_display_name(device):
    return getattr(device,'DISPLAY_NAME','D435i')


class SingleBackend(ControlledBackend):
    def __init__(self,*args,extra_cameras=None,camera_labels=None):
        super().__init__(*args,extra_cameras=extra_cameras);self.manager=None;self.vision=None;self.pump=None
        # Dual Gemini 335L (2026-12-06): one auto profile per further camera
        # worker "camera:<id>"; the primary keeps auto_profile.
        self.auto_profiles={};self.auto_cameras=set()
        self.camera_labels=dict(camera_labels or {})
        self.workers['robot'].interval=.02
        self.device_errors={k:'' for k in self.workers}
        self.states={k:'已断开' for k in self.workers};self.endpoints={k:'' for k in self.workers}
        self.ui_events=deque(maxlen=32);self.pump_stop=threading.Event()
        self.auto_profile=StreamProfile(640,480,30);self.auto_camera=False
        self.pump_errors=0
        self.logs.clear();self.log('实机单箱：自动观测；运动与阀门仅由执行按钮启动')
    def start_observation(self,vision):
        self.vision=vision;vision.invalidate(self.observation_generation);vision.start()
        self.pump=threading.Thread(target=self._pump,daemon=True,name='live-device-handoff');self.pump.start()
    def command(self,device,action,*args):
        # Reconnecting a LOST vacuum link is allowed while a load may be held
        # (user report 2026-12-01): it writes no valve and is the only way to
        # see the gripper pressure and release again. Everything else stays refused.
        relink=(device=='vacuum' and action=='connect' and self.manager is not None
                and not getattr(self.manager.vacuum,'connected',True))
        if self.manager and not relink and (self.manager.active or self.manager.vacuum.holding or
                (self.manager.cycle and self.manager.cycle.state=='STOP_UNCONFIRMED')):
            raise ValueError('任务正在运行、可能持箱或停止未确认；不得切换设备')
        if action=='connect':
            self.states[device]='连接中';self.device_errors[device]=''
            self.endpoints[device]=':'.join(map(str,args)) or (
                camera_display_name(self.workers[device].device)+' 自动唯一设备' if is_camera(device) else '')
            if device=='camera':self.auto_camera=True
            elif is_camera(device):self.auto_cameras.add(device)
        return super().command(device,action,*args)
    def invalidate_device(self,device):
        super().invalidate_device(device)
        # Revoke the association session, not just the last visible result.
        # Every device must contribute a receipt newer than this transition.
        cutoff=time.monotonic_ns()
        self.frame=self.joint=self.pressure=self.detections=None;self.joint_history.clear();self.frames={}
        self.sample_cutoff={name:cutoff for name in self.workers}
        # A camera transition revokes observations (and the task monitor stops
        # any running cycle), but it says nothing about the vacuum link: keep
        # its current gripper pressure valid, so a load that may still be held
        # after that stop stays continuously pressure-monitored.
        if not is_camera(device):
            owner=getattr(self.workers['vacuum'].device,'owner',None)
            if owner is not None:owner.min_received_s=cutoff/1e9
        if self.vision:self.vision.invalidate(self.observation_generation)
    def sample_state(self,stamp,device):
        if stamp.received_monotonic_ns<self.sample_cutoff[device]:return 'WAITING_CURRENT_SESSION'
        return super().sample_state(stamp,device)
    def _pump(self):
        state=dict(previous={k:False for k in self.workers},last_frame=None)
        while not self.pump_stop.wait(.005):
            # One malformed event or display failure must not end device
            # supervision; the error is logged and the next cycle continues.
            try:self._pump_once(state)
            except Exception as e:
                self.pump_errors+=1
                try:self.log(f'设备事件处理异常（已继续）：{type(e).__name__}: {e}')
                except Exception:pass
    def _pump_once(self,state):
        previous=state['previous']
        events=super().poll()
        for name,kind,value in events:
            if kind=='sample':continue
            self.ui_events.append((name,kind,value))
            if kind=='error':
                self.device_errors[name]=connection_error(value);self.states[name]='连接失败'
            elif kind=='state':
                action=value['action']
                self.states[name]='已连接' if action in {'connect','start'} else '已断开'
                if is_camera(name) and action=='connect' and (self.auto_camera if name=='camera' else name in self.auto_cameras):
                    camera=self.workers[name].device;profile=self.auto_profile if name=='camera' else self.auto_profiles[name]
                    usb=getattr(camera,'usb_type','UNKNOWN')
                    self.endpoints[name]=(f"{camera_display_name(camera)} {getattr(camera,'serial','') or self.endpoints[name]}"
                        f" · {usb if str(usb).upper().startswith('USB') else 'USB '+str(usb)}")
                    if profile not in value['value']:
                        p=profile
                        self.device_errors[name]=f'{p.width}×{p.height}@{p.fps}fps 无可用 RGB-D 配对；请在相机配置中选择设备或明确修改采集配置'
                        self.states[name]='连接失败';self.log(self.device_errors[name])
                    else:
                        # Use the same lifecycle invalidation as a manual restart.
                        try:self.command(name,'start',profile)
                        except Exception as e:
                            self.device_errors[name]=str(e);self.states[name]='连接失败'
        for name,w in self.workers.items():
            connected=w.device.connected
            if previous[name] and not connected:
                self.invalidate_device(name)
                self.states[name]='已断开'
                if name=='vacuum':self.device_errors[name]=connection_error(w.device.owner.last_error)
            previous[name]=connected
        frame=self.frame
        if self.vision and frame is not None and frame is not state['last_frame']:
            state['last_frame']=frame
            self.vision.offer(frame,self.joint_for_frame(frame),self.observation_generation)
        # PER_CAMERA_OVERLAP_FUSION: the further cameras' live frames too (display only).
        if self.vision and getattr(self.vision,'side_cameras',None):
            seen=state.setdefault('last_side_frames',{})
            for camera,side in list(self.frames.items()):
                if camera in self.vision.side_cameras and side is not None and side is not seen.get(camera):
                    seen[camera]=side
                    self.vision.offer(side,self.joint_for_frame(side),self.observation_generation,camera=camera)
    def poll(self):
        if self.pump is None:return super().poll()
        events=[]
        while self.ui_events:
            try:events.append(self.ui_events.popleft())
            except IndexError:break
        return events
    def camera_workers(self):
        return tuple(name for name in self.workers if is_camera(name))
    def device_state(self,name):
        # With further cameras, "camera" means every camera of the rig: valid only
        # when each one is (2026-12-06; any camera fault already revokes the session).
        if name=='camera' and len(self.camera_workers())>1:
            for camera in self.camera_workers():
                state=self._device_state(camera)
                if state!='数据有效':return f"{self.camera_labels.get(camera,camera)}：{state}"
            return '数据有效'
        return self._device_state(name)
    def worker_state(self,name):
        """State of one device worker ("camera:<id>" included), never aggregated."""
        return self._device_state(name)
    def _device_state(self,name):
        w=self.workers[name];state=self.states[name]
        if w.busy:return '连接中'
        if self.device_errors[name] and not w.device.connected:return '连接失败'
        if not w.device.connected:return '已断开'
        if state=='连接失败':return state
        sample=(self.frame if name=='camera' else self.frames.get(name.split(':',1)[1]) if is_camera(name)
                else self.joint if name=='robot' else w.device.gauges().get(1))
        if sample is None or sample.stamp.received_monotonic_ns<self.sample_cutoff[name]:return '等待数据'
        limit=.1 if name=='robot' else self.manager.config['vacuum']['max_age_s'] if name=='vacuum' and self.manager else 1.
        return '数据有效' if sample.stamp.age_s() is not None and sample.stamp.age_s()<=limit else '数据过期'
    def close(self):
        self.pump_stop.set()
        if self.vision:self.vision.close()
        if self.pump:self.pump.join(.2)
        super().close()
