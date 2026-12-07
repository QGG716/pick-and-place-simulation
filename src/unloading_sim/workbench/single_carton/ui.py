"""Ubuntu explicit visual single-carton entry. Automatic observation; motion requires an operator click."""
import argparse
import json
from pathlib import Path
from queue import Queue,Empty
import threading
import time
import tkinter as tk
from tkinter import ttk
import cv2
import numpy as np
from PIL import Image,ImageTk
from ..ui import Workbench,load_mapping,ROOT
from .network import NetworkedRobotView
from ..stable_ui import StableStringVar, fixed_text, constrain_labels
from .live import SingleBackend, LiveVision, combined_overlay, latest_live_packet
from .result_window import ResultWindow
from ..controlled.service import ExecutionService
from ..controlled.trajectory import Authority
from ..devices import D435iObserver,StreamProfile
from ..backend import is_camera
from . import cameras as camera_rig
from ..coordinates import Extrinsics,CoordinateModel,Installation,apply_field_correction
from ..ui import URDF,URDF_SHA
from .config import load,issues,observation_mode
from .planner import SinglePlanner
from .vacuum import VacuumOwner,VacuumView
from .vacuum_test import VacuumBenchTest
from .runtime import TaskManager
from .geometry import transform
from .size_policy import size_policy_notice


def project_camera(points,intrinsics):
    """Same Brown distortion convention as RGB-D deprojection."""
    from ..reference.camera_geometry import ProjectionInfo,opencv_brown_coefficients
    k=intrinsics
    info=ProjectionInfo('realsense',k['width'],k['height'],k['fx'],k['fy'],k['ppx'],k['ppy'],
                        distortion=tuple(k['coeffs']),distortion_model=k['model'])
    coefficients=(0.,)*5 if k['model']=='SYNTHETIC_PINHOLE' else opencv_brown_coefficients(info)
    K=np.array([[k['fx'],0,k['ppx']],[0,k['fy'],k['ppy']],[0,0,1.]])
    uv,_=cv2.projectPoints(np.asarray(points,float),np.zeros(3),np.zeros(3),K,np.asarray(coefficients))
    return uv.reshape(-1,2)

LABELS=dict(IDLE='待机',OBSERVING='停稳观测 / 推理',GEOMETRY_UNRESOLVED='接触面已保留，带载范围未定',VISION_READY_SCENE_PENDING='双相机视觉已完成（场景未融合，不能规划）',TARGET_READY='观测已冻结，选择目标后规划',PLANNING='规划与完整路径检查',
    PLAN_READY='计划就绪',APPROACH='接近',CONTACT='接触',ESTABLISH_VACUUM='建立真空',GRIP_FAILED_RELEASE='吸附未成功：已记录，释放后空载走完流程',ATTACHMENT_CONFIRMED='吸附已确认',
    DETACH='脱离原位置',RETURN_LOADED='带载返回本次 q_start',RELEASE='释放并等待压力确认',COMPLETE='完成',
    TRANSFER_LOADED='带载转运到释放点',DETACH_TRANSFER_LOADED='直线脱垛并带载转运到释放点（一段，不停车）',WITHDRAW_EMPTY='空载退离已释放箱',RETURN_EMPTY='空载返回观测起点',
    STOPPING='正在停止，等待实测确认',FAILED='失败',CANCELLED='已取消',STOP_UNCONFIRMED='停止未确认',
    WAIT_RECEIVER_CLEAR='等待落箱位清空（静止持箱，持箱监视照常）')


class SingleWorkbench(Workbench):
    # Device state stays in the always-visible top bar; the connection boxes
    # start folded so the three observation images get the height (2026-11-26).
    DEVICE_PANEL_FOLDED=True
    LIVE_DETECTION_PANE=True
    def safe(self,function,*args):
        try:return function(*args)
        except Exception as exc:
            self.backend.log(f'ERROR {type(exc).__name__}: {exc}')
            self.notice.set(str(exc))
            if hasattr(self,'details'):self.details.set(str(exc))
    def __init__(self,root,backend,planner,service,vacuum,config,model,calibration,*,auto_start=True):
        self.jobs=Queue();self.config_single=config;self.previewed=False;self.closing_single=False;self.feedback_pending=False
        self.service=service;self.planner=planner;self.last_status={}
        self.restart_required=False;self.job_pending=False;self.job_started=0.;self.job_label='';self.job_serial=0
        super().__init__(root,backend,installation=config['execution']['installation'])
        self.model=model;self.calibration=calibration
        self.manager=TaskManager(backend,service,vacuum,planner,model,calibration,config,lambda k,v:self.jobs.put((k,v)))
        backend.manager=self.manager
        self.robot_host.set(config['execution']['host']);self.robot_port.set(str(config['execution']['port']))
        self.serial_port.set(config['serial_port'])
        self.camera_serial.set(config.get('camera',{}).get('serial',''))
        root.title('ECO65-B · 视觉单箱抓取并返回释放 · 实机模式')
        # Use the whole screen when the window manager allows (larger images).
        try:root.attributes('-zoomed',True)
        except tk.TclError:pass
        labels=[w for w in root.winfo_children() if isinstance(w,ttk.Label)]
        labels[0].configure(text='ECO65-B / 视觉单箱抓取并返回释放')
        labels[1].configure(text='自动连接与持续视觉；仅执行按钮启动运动。吸具 1.5 kg + 箱子 2 kg；统一阀门、被动止回吸盘。软件停止不是硬件急停。')
        self.calibration_text.set('现场确认：link_1 相机；world=base。加载参考原文件，历史标定状态原样保留。')
        tab=ttk.Frame(self.tabs,padding=10);self.task_tab=tab;self.tabs.add(tab,text='视觉单箱任务');self.tabs.select(tab)
        self._build_rig_tab()
        self.task_status=StableStringVar(value='待机 · 设备未连接 · 实机执行 NOT_RUN')
        fixed_text(tab,self.task_status,height=2,pady=4)
        row=ttk.Frame(tab);row.pack(fill='x')
        self.button(row,'重试机械臂',lambda:self.retry_device('robot'))
        self.button(row,'重试真空板',lambda:self.retry_device('vacuum'))
        self.button(row,'相机配置 / 原始预览',lambda:self.tabs.select(self.observe))
        self.button(row,'现场配置',self.open_config)
        self.button(row,'刷新控制器负载（只读）',lambda:self.job('payload',service.check_payload))
        # Vacuum bench test (user request 2026-11-26): operator-clicked valve
        # commands with the unchanged pressure gate; no robot motion.
        self.vacuum_test=VacuumBenchTest(self.manager,config['record_root'])
        self.vacuum_window=None
        self.button(row,'真空实测…',self.open_vacuum_test)
        row=ttk.Frame(tab);row.pack(fill='x',pady=10)
        self.standing_mode=observation_mode(config)['mode']=='CONTINUOUS_STANDING'
        self.observe_button=self.button(row,'立即重新观测' if self.standing_mode else '准备观测 / 锁定起始点',self.observe_clicked)
        ttk.Label(row,text='目标检测编号（空=自动选择）').pack(side='left',padx=5)
        self.target=StableStringVar();ttk.Entry(row,textvariable=self.target,width=5).pack(side='left')
        self.plan_button=self.button(row,'规划所选箱',self.plan_selected);self.plan_button.configure(state='disabled')
        self.preview_button=self.button(row,'查看完整轨迹预览',self.preview)
        self.preview_mode='joints';self.preview_data=None;self.view_angles=[np.deg2rad(-60.),np.deg2rad(25.)];self._drag=None
        self.view_button=self.button(row,'切换为三维 TCP',self.toggle_preview_view)
        self.execute_button=self.button(row,'执行单箱',self.execute_cycle);self.execute_button.configure(state='disabled')
        # Read-only 3D view of the planning environment (user request 2026-11-27).
        self.scene3d=None;self.scene_shown=False
        self.scene_button=self.button(row,'三维仿真环境',self.toggle_scene_view)
        # The only stop control is the always-visible top-bar button (and Esc).
        receiver_notice=('本轮承接区资格核验已按用户要求延期；仍检查完整带箱回程及释放包络，支撑未确认。'
            if config.get('release_policy')=='USER_DEFERRED_RECEIVER_QUALIFICATION' else
            ('实测承接策略：规划前请填写现场 receiver。' if not config.get('site',{}).get('receiver') else '实测承接策略：已加载现场 receiver。'))
        receiver_notice+='\n'+('未观测区域：用户已确认清空；实测障碍与完整箱体仍检查碰撞。'
            if config.get('site',{}).get('unknown_policy')=='USER_CONFIRMED_CLEAR' else '未观测区域：按占用处理。')
        camera_profile=config.get('camera',{})
        camera_text=(f"{camera_profile.get('width',640)}×{camera_profile.get('height',480)}@{camera_profile.get('fps',30)}fps"
                     +('，双相机（感知用主相机）' if camera_rig.rig(config) else ''))
        self.details=StableStringVar(value=f'启动后自动连接三类设备，{camera_text}；检测和分割持续运行。\n'+size_policy_notice(config.get('geometry'))+'\n'+('\n'.join(issues(config)) or receiver_notice))
        self.details_box=fixed_text(tab,self.details,height=4,pady=4)
        self.bound_details=StableStringVar(value='本次起始点、目标和释放位置：尚未锁定')
        self.bound_box=fixed_text(tab,self.bound_details,height=4,pady=4)
        self.health=StableStringVar();self.health_box=fixed_text(tab,self.health,height=4)
        self.preview_label=StableStringVar(value='轨迹预览与实测执行分别显示；预览不是机器人反馈')
        ttk.Label(tab,textvariable=self.preview_label,width=1).pack(side='bottom',fill='x')
        visual=ttk.Frame(tab);visual.pack(fill='both',expand=True,pady=8)
        frozen=ttk.Frame(visual,width=520,height=390);frozen.pack(side='left',fill='y');frozen.pack_propagate(False)
        # Centered image with no padding: click mapping relies on a symmetric offset.
        self.frozen_image=ttk.Label(frozen,text='本次冻结观测、长方体与选中面',width=1,anchor='center',padding=0);self.frozen_image.pack(fill='both',expand=True)
        self._frozen_view=None
        self.frozen_image.bind('<Button-1>',lambda e:self.safe(self.pick_target,e))
        self.canvas=tk.Canvas(visual,width=650,height=260,bg='#142333',highlightthickness=0);self.canvas.pack(side='right',fill='both',expand=True)
        self.canvas.bind('<Configure>',lambda _:self.render_preview())
        self.canvas.bind('<ButtonPress-1>',self._drag_start)
        self.canvas.bind('<B1-Motion>',self._drag_move)
        self.target.trace_add('write',lambda *_:self.draw_observation())
        self.live_vision=LiveVision(config['detector'])
        # PER_CAMERA_OVERLAP_FUSION (2026-12-07): the further cameras' live frames are inferred too.
        if camera_rig.fusion(self.config_single):self.live_vision.side_cameras=set(camera_rig.camera_order(self.config_single)[1:])
        self.result_windows={stage:ResultWindow(root,stage) for stage in ('detection','segmentation')}
        def adjust_controls(parent):
            for child in parent.winfo_children():
                if isinstance(child,ttk.Button):
                    title=child.cget('text')
                    if title in {'加载回放目录','下一条回放','停止回放'}:child.configure(state='disabled')
                    elif title=='停止检测':child.configure(text='持续检测状态',command=lambda:self.notice.set(self.live_vision.status))
                    elif title=='开始检测':child.configure(text='重试视觉',command=self.live_vision.retry)
                    elif title=='连接 / 查询配置':child.configure(text='重试相机',command=lambda:self.safe(self.retry_device,'camera'))
                    elif title=='查看完整场景':child.configure(text='历史仿真查看器（独立）')
                    # This entry's robot link is the execution session and the
                    # serial owner writes valves during a cycle: not read-only.
                    elif title=='只读连接':child.configure(text='连接机械臂（连接本身不运动）')
                    elif title=='只读串口连接':child.configure(text='连接真空板（连接本身不写阀门）')
                adjust_controls(child)
        adjust_controls(self.observe)
        for child in self.coords.winfo_children():
            if isinstance(child,ttk.Label) and 'NativeSceneWorld' in str(child.cget('text')):
                child.configure(text='当前实机坐标采用 base_link。历史仿真查看器请通过独立只读入口打开；不进入实机碰撞场景。',width=1)
        # TCP-based camera recalibration (user request 2026-11-27); read-only,
        # the operator jogs the robot with the teach pendant.
        from .calibration_panel import CalibrationPanel
        self.coordinate_text.configure(height=5)
        self.calibration_panel=CalibrationPanel(self.coords,root,backend,model,config,calibration,self.backend.log,before=self.coordinate_text)
        def calibration_tick():
            if self.closing_single or not root.winfo_exists():return
            try:self.calibration_panel.tick(self.tabs.select()==str(self.coords))
            except Exception as exc:self.calibration_panel.preview_text.set(f'预览错误：{exc}')
            root.after(300,calibration_tick)
        root.after(300,calibration_tick)
        self.frozen_image.bind('<Configure>',lambda _:self.draw_observation())
        livebar=ttk.Frame(root);livebar.pack(side='top',fill='x',before=self.tabs,padx=12);self.livebar=livebar
        style=ttk.Style(root)
        style.configure('Stop.TButton',background='#c62828',foreground='#ffffff',bordercolor='#ff8a80',
                        lightcolor='#d84040',darkcolor='#a01818',font=('DejaVu Sans',11,'bold'),padding=(14,6))
        style.map('Stop.TButton',background=[('disabled','#4a2626'),('pressed','#8e0000'),('active','#e53935')],
                  foreground=[('disabled','#b89a9a')],lightcolor=[('pressed','#8e0000'),('active','#ef5350')],
                  darkcolor=[('pressed','#8e0000'),('active','#c62828')])
        # Always visible on every tab. Stopping is always safe: it never
        # releases a held load, returns home or resumes.
        self.stop_button=ttk.Button(livebar,text='■ 停止（Esc · 不自动释放）',style='Stop.TButton',
                                    command=lambda:self.safe(self.stop_cycle))
        self.stop_button.pack(side='right',padx=(8,0))
        # Operator reset after a confirmed stop (user decision 2026-11-24): a new
        # audited empty path back to q_start; planned first, run only after confirmation.
        self.reset_button=ttk.Button(livebar,text='↺ 复位回起点',command=lambda:self.safe(self.reset_cycle))
        self.reset_button.pack(side='right',padx=(8,0));self.reset_button.configure(state='disabled')
        # Vacuum reset (user request 2026-11-30 "真空系统吸附出问题时，要添加复位按钮"): after a
        # stopped task left "load may be held", release + the unchanged release gate, on confirmation.
        self.vacuum_reset_button=ttk.Button(livebar,text='⟲ 真空复位（释放）',command=lambda:self.safe(self.vacuum_reset))
        self.vacuum_reset_button.pack(side='right',padx=(8,0));self.vacuum_reset_button.configure(state='disabled')
        # Move to the configured observation start (user decision 2026-11-25):
        # planned and audited first, run only after the operator confirms.
        self.move_button=ttk.Button(livebar,text='→ 移到观测起点',command=lambda:self.safe(self.move_to_start))
        self.move_button.pack(side='right',padx=(8,0))
        if not self.config_single.get('observation_start'):self.move_button.configure(state='disabled')
        root.bind_all('<Escape>',lambda _:self.safe(self.stop_cycle))
        self.device_summary=StableStringVar(value='相机：已断开 | 机械臂：已断开 | 真空：已断开')
        ttk.Label(livebar,textvariable=self.device_summary,width=1).pack(side='left',fill='x',expand=True)
        self.button(livebar,'检测窗口',self.result_windows['detection'].open)
        self.button(livebar,'分割窗口',self.result_windows['segmentation'].open)
        self.button(livebar,'重试模型',self.live_vision.retry)
        self.device_details=StableStringVar()
        fixed_text(root,self.device_details,height=3,before=self.tabs,padx=12)
        # Full-width alarm, packed only while the condition holds.
        self.alarm_banner=tk.Label(root,text='',bg='#b71c1c',fg='#ffffff',font=('DejaVu Sans',12,'bold'),
                                   anchor='w',justify='left',width=1,padx=12,pady=6)
        self.banner_state=None
        constrain_labels(root)
        if auto_start:root.after_idle(self.autostart)
        root.after(100,self.update_task)
    def autostart(self):
        camera=self.config_single.get('camera',{})
        self.backend.auto_profile=StreamProfile(camera.get('width',640),camera.get('height',480),camera.get('fps',30))
        for d in camera_rig.secondary_devices(self.config_single):
            self.backend.auto_profiles[camera_rig.worker_name(d)]=StreamProfile(d['width'],d['height'],d['fps'])
        self.backend.start_observation(self.live_vision)
        # CONTINUOUS_STANDING: the standing observation starts with the continuous vision.
        self.manager.start_standing()
        for device in (*self.camera_workers(),'robot','vacuum'):
            self.safe(self.retry_device,device)
    def camera_workers(self):
        return tuple(k for k in self.backend.workers if is_camera(k))
    def device_labels(self):
        labels=getattr(self.backend,'camera_labels',{}) or {}
        return {**{k:labels.get(k,'相机') for k in self.camera_workers()},'robot':'机械臂','vacuum':'真空'}
    def rig_camera_label(self,camera_id):
        """'上相机 ' style prefix of a fused box (empty without a camera id)."""
        return '' if camera_id is None else camera_rig.camera_labels(self.config_single).get(camera_id,camera_id)+' '
    def _build_rig_tab(self):
        """Both cameras of the rig side by side (dual Gemini 335L, 2026-12-06): RGB and
        aligned depth of each, refreshed only while the tab is shown. Display only."""
        self.rig_tab=None;self.rig_images={};self._rig_pixels={};self._rig_photos={};self._rig_shown={}
        if len(self.camera_workers())<2:return
        tab=self.rig_tab=ttk.Frame(self.tabs,padding=8);self.tabs.add(tab,text='双相机')
        self.rig_status=StableStringVar(value='');self.rig_fusion=StableStringVar(value='')
        ttk.Label(tab,textvariable=self.rig_status,width=1).pack(fill='x')
        # PER_CAMERA_OVERLAP_FUSION: the observation's fusion summary on a line of its own.
        if camera_rig.fusion(self.config_single):ttk.Label(tab,textvariable=self.rig_fusion,width=1).pack(fill='x')
        grid=ttk.Frame(tab);grid.pack(fill='both',expand=True)
        labels=self.device_labels()
        for row,worker in enumerate(self.camera_workers()):
            grid.rowconfigure(row,weight=1,uniform='rig')
            for col,(kind,title) in enumerate((('rgb','RGB'),('depth','对齐 RGB 的深度'))):
                grid.columnconfigure(col,weight=1,uniform='rig')
                pane=ttk.LabelFrame(grid,text=f'{labels[worker]} · {title}',padding=3)
                pane.grid(row=row,column=col,sticky='nsew',padx=3,pady=3);pane.pack_propagate(False)
                label=ttk.Label(pane,text='无观测数据',anchor='center',width=1);label.pack(fill='both',expand=True)
                key=(worker,kind);label.bind('<Configure>',lambda _e,k=key:self._fit_rig_image(k))
                self.rig_images[key]=label
    def _fit_rig_image(self,key):
        pixels=self._rig_pixels.get(key)
        if pixels is None:return
        label=self.rig_images[key];w,h=label.winfo_width()-4,label.winfo_height()-4
        if w<16 or h<16:w,h=380,210
        im=Image.fromarray(pixels);scale=min(w/im.width,h/im.height)
        size=(max(1,int(im.width*scale)),max(1,int(im.height*scale)))
        if size!=im.size:im=im.resize(size,Image.BILINEAR)
        self._rig_photos[key]=ImageTk.PhotoImage(im);label.configure(image=self._rig_photos[key],text='')
    def _update_rig_tab(self):
        if self.rig_tab is None or str(self.tabs.select())!=str(self.rig_tab):return
        lines=[];labels=self.device_labels()
        fusion=camera_rig.fusion(self.config_single)
        packets={}
        if fusion and getattr(self,'live_vision',None) is not None:
            # Live detection + segmentation of each camera (the newest result of this session).
            generation=self.backend.observation_generation
            outputs,_,_=self.live_vision.snapshot()
            packets['camera']=latest_live_packet(outputs,generation)[1]
            for camera,stages in self.live_vision.camera_snapshot().items():
                packets['camera:'+camera]=latest_live_packet(stages,generation)[1]
        for worker in self.camera_workers():
            frame=self.backend.frame if worker=='camera' else self.backend.frames.get(worker.split(':',1)[1])
            packet=packets.get(worker)
            lines.append(f"{labels[worker]} · {self.backend.endpoints.get(worker,'')} · {self.backend.worker_state(worker)}"
                         +(f" · #{frame.rgb_number}" if frame is not None else '')
                         +(f" · 推理 #{packet.frame.rgb_number} {len(packet.result.detections)} 个检测" if packet is not None else ''))
            shown=(frame,packet)
            if frame is None or shown==self._rig_shown.get(worker):continue
            self._rig_shown[worker]=shown
            scaled=np.uint8(np.clip(frame.depth*frame.depth_scale_m/2.0,0,1)*255)
            self._rig_pixels[(worker,'rgb')]=np.asarray(packet.pixels if packet is not None else frame.rgb)
            self._rig_pixels[(worker,'depth')]=cv2.applyColorMap(scaled,cv2.COLORMAP_TURBO)[:,:,::-1]
            for kind in ('rgb','depth'):self._fit_rig_image((worker,kind))
        tail=('  ·  每台相机检测、分割、恢复箱体，重叠处融合；场景未融合，不能规划' if fusion else
              '  ·  第一步：感知只用主相机，副相机与主相机同窗冻结并记录')
        record=getattr(self.manager,'camera_fusion',None) if fusion else None
        if fusion:
            from .dual_vision import summary as fusion_summary
            self.rig_fusion.set('本次观测：'+fusion_summary(record,camera_rig.camera_labels(self.config_single)) if record
                                else '本次观测：尚无双相机观测结果')
        self.rig_status.set(' | '.join(lines)+tail)
    def retry_device(self,device):
        worker=self.backend.workers[device]
        if worker.busy:raise ValueError('连接操作仍在进行，请等待当前结果')
        if worker.device.connected:self.backend.command(device,'disconnect')
        if device=='camera':
            self.backend.command('camera','connect',self.camera_serial.get())
        elif is_camera(device):
            spec=next(d for d in camera_rig.secondary_devices(self.config_single) if camera_rig.worker_name(d)==device)
            self.backend.command(device,'connect',spec.get('serial',''))
        elif device=='robot':
            self.backend.command('robot','connect',self.robot_host.get(),int(self.robot_port.get()))
        else:self.backend.command('vacuum','connect',self.serial_port.get())
    def open_config(self):
        # Fixed scrollable editor; apply is a file change, never a device write.
        # Existing in-flight plans are invalidated by source hashes.
        from tkinter.scrolledtext import ScrolledText
        window=tk.Toplevel(self.root);window.title('现场配置（保存后重启应用）');window.geometry('820x620')
        paths=[self.config_single['config_path'],self.config_single.get('site_scene'),self.config_single.get('device_config')]
        paths=[p for p in paths if p]
        selected=StableStringVar(value=paths[0]);combo=ttk.Combobox(window,textvariable=selected,values=paths,state='readonly',width=1)
        combo.pack(fill='x');editor=ScrolledText(window,width=1,height=1,wrap='none');editor.pack(fill='both',expand=True)
        def read(*_):
            editor.delete('1.0','end');editor.insert('end',Path(selected.get()).read_text() if Path(selected.get()).exists() else '{}')
        def save():
            if self.manager.active or self.manager.vacuum.holding:raise ValueError('任务活动或可能持箱时不可修改配置')
            raw=editor.get('1.0','end');json.loads(raw)
            Path(selected.get()).write_text(raw);self.planner.authority.invalidate();self.manager.plan=None
            self.restart_required=True;self.manager.phase='IDLE'
            self.manager.standing_hold='配置已修改，请重启应用'
            self.previewed=False;self.execute_button.configure(state='disabled')
            self.notice.set('配置已保存；请关闭并重启工作台以应用新配置')
        combo.bind('<<ComboboxSelected>>',read);read()
        self.button(window,'保存配置（重启生效）',save)
        self.button(window,'复制全部',lambda:(self.root.clipboard_clear(),self.root.clipboard_append(editor.get('1.0','end'))))

    def job(self,kind,fn):
        if self.restart_required:raise ValueError('配置已更改，请重启应用以重新绑定数据与模型')
        if self.manager.active:raise ValueError('已有活动任务或操作，请勿重复启动')
        self.previewed=False;self.execute_button.configure(state='disabled')
        # UI reservation happens before thread startup to reject double-clicks.
        if getattr(self,'job_pending',False):raise ValueError('操作尚未完成')
        self.job_pending=True;self.job_started=time.monotonic();self.job_serial+=1;serial=self.job_serial
        self.job_label={'observe_done':'准备观测 / 锁定起始点','plan_done':'完整路径规划',
                        'execute_done':'执行前复核','payload':'读取控制器负载','reset_ready':'复位规划','reset_done':'复位 / 移动执行','move_ready':'移到观测起点规划','vacuum_reset_done':'真空复位（释放）'}.get(kind,kind)
        self.observe_button.configure(state='disabled');self.plan_button.configure(state='disabled')
        self.tabs.select(self.task_tab)
        message='已受理：'+self.job_label+' · 正在后台处理'
        self.task_status.set(message);self.details.set(message);self.notice.set(message)
        if kind=='observe_done':
            self.frozen_image.configure(image='',text='正在取景；锁定后先显示原始冻结帧，再更新同帧分割与几何')
            self._photos.pop('frozen',None)
            self.bound_details.set('正在等待停稳取景；本次起始点尚未锁定')
        def run():
            try:self.jobs.put((kind,fn()))
            except Exception as e:self.jobs.put(('error',str(e)))
            # The serial ties the release to this job: a follow-up job started
            # from this job's result (reset/move confirmation) is not released
            # by this job's late marker.
            finally:self.jobs.put(('job_finished',serial))
        threading.Thread(target=run,daemon=True,name='single-carton-ui-job').start()
    def confirmed_job(self,kind,fn):
        """Start the operator-confirmed follow-up of the planning job whose
        result is being handled. That job's function has already returned (its
        result is queued before its finished marker), so its reservation is
        released here; before 2026-11-26 the follow-up was refused with
        '操作尚未完成' and the confirmed reset never ran."""
        self.job_pending=False
        try:self.job(kind,fn)
        except Exception as e:
            self.backend.log(f'ERROR {type(e).__name__}: {e}');self.notice.set(str(e));self.details.set(str(e))
    def observe_clicked(self):
        if not self.standing_mode:return self.job('observe_done',self.manager.observe)
        c=self.manager.cycle
        if c is not None and c.state in ('FAILED','CANCELLED'):
            from tkinter import messagebox
            if not messagebox.askokcancel('重新观测',
                    '重新观测会以当前位置为新起点并清除本次计划，之后不能再复位到本次起点。继续？',parent=self.root):return
        self.manager.request_standing_refresh();self.previewed=False;self.execute_button.configure(state='disabled')
        self.notice.set('已请求立即重新观测；停稳后自动取景、检测分割并构建场景')
    def plan_selected(self):
        target=self.target.get().strip();selected=int(target) if target else None
        self.job('plan_done',lambda:self.manager.prepare_plan(selected))
    def preview(self):
        plan=self.manager.plan
        if plan is None or self.manager.phase!='PLAN_READY':raise ValueError('请先生成完整计划')
        if self.manager.observation.generation!=self.backend.observation_generation:
            raise ValueError('观测会话已失效，请重新准备任务')
        offset=0.;times=[];joints=[];marks=[];segments=[];tcp_error=None
        for s in plan['segments']:
            p=s['package']['prepared'];times.extend(offset+x['t'] for x in p['points']);joints.extend(x['q'] for x in p['points']);marks.append((offset,s['stage']));offset+=p['send_duration_s']
            # Planned TCP path from the same sent points (downsampled to <=~200 per segment).
            points=p['points'];step=max(1,int(np.ceil(len(points)/200)));index=list(range(0,len(points),step))
            if index[-1]!=len(points)-1:index.append(len(points)-1)
            try:xyz=np.array([np.asarray(self.model.tcp(np.asarray(points[i]['q'],float)))[:3,3] for i in index])
            except Exception as e:xyz=None;tcp_error=tcp_error or f'{type(e).__name__}: {e}'
            segments.append(dict(stage=s['stage'],xyz=xyz))
        target_id=plan.get('target',{}).get('id')
        boxes=[(np.asarray(b['corners_m'],float),b.get('id')==target_id) for b in self.manager.boxes if 'corners_m' in b]
        self.preview_data=dict(plan=plan,times=np.asarray(times),joints=np.rad2deg(joints),marks=marks,total=offset,
                               segments=segments,boxes=boxes,tcp_error=tcp_error)
        self.render_preview()
        scales='/'.join(f"{s['package']['prepared']['time_scale']:g}" for s in plan['segments'])
        self.preview_label.set(f'规划预览：4 段运动总时长 {offset:.2f} s；真空等待另计。各段发送时间缩放 ×{scales}（1 = 原生规划速度）')
        # The same plan replayed in the 3D simulation view when it is shown (user request
        # 2026-11-29); display only, the execute conditions below are unchanged.
        if self.scene3d is not None and self.scene_shown:
            try:self.scene3d.play_plan()
            except Exception as e:self.backend.log(f'三维仿真回放不可用：{type(e).__name__}: {e}')
        # update_task enables execution only when every execution condition holds.
        self.previewed=True;self.draw_observation()
    def toggle_scene_view(self):
        """Swap the right-hand preview canvas for the read-only 3D environment view."""
        from .scene_gpu import make_scene_view
        if self.scene3d is None:
            self.scene3d=make_scene_view(self.canvas.master,config=self.config_single,planner=self.planner,model=self.model,
                                        manager=self.manager,backend=self.backend)
        if self.scene_shown:
            self.scene_shown=False;self.scene3d.pack_forget()
            self.frozen_image.master.pack(side='left',fill='y');self.canvas.pack(side='right',fill='both',expand=True)
            self.scene_button.configure(text='三维仿真环境');self.render_preview()
        else:
            # The view takes the whole row; the frozen image returns with the preview.
            self.scene_shown=True;self.canvas.pack_forget();self.frozen_image.master.pack_forget()
            self.scene3d.pack(side='right',fill='both',expand=True)
            self.scene_button.configure(text='返回轨迹预览');self.scene3d.load();self.scene3d.refresh()
            self._scene_tick()
    def _scene_tick(self):
        # Robot pose follows the live joints while the view is shown (never during a drag).
        v=self.scene3d
        if v is None or self.closing_single or not self.scene_shown:return
        try:v.refresh()
        except Exception as e:self.preview_label.set(f'三维仿真环境显示错误：{e}')
        self.root.after(200,self._scene_tick)
    def toggle_preview_view(self):
        self.preview_mode='3d' if self.preview_mode=='joints' else 'joints'
        self.view_button.configure(text='切换为关节曲线' if self.preview_mode=='3d' else '切换为三维 TCP')
        self.render_preview()
    def render_preview(self):
        c=self.canvas;c.delete('all');data=self.preview_data
        if data is None:return
        if data['plan'] is not self.manager.plan:
            c.create_text(12,12,anchor='nw',fill='#a3b6c6',text='轨迹预览已过期：计划已变化，请重新查看完整轨迹预览');return
        if self.preview_mode=='3d':self._draw_tcp_3d(data)
        else:self._draw_joint_curves(data)
    def _draw_joint_curves(self,data):
        c=self.canvas;t=data['times'];q=data['joints'];offset=data['total']
        w=max(c.winfo_width(),600);h=max(c.winfo_height(),250);lo=q.min()-1;hi=q.max()+1
        for j,color in enumerate(('#ffbf69','#66dce6','#9be564','#df80ff','#ff7080','#ffffff')):
            xy=np.c_[20+(w-40)*t/t[-1],h-25-(h-60)*(q[:,j]-lo)/(hi-lo)][::max(1,len(t)//900)]
            c.create_line(*xy.ravel(),fill=color,width=2)
        for t0,name in data['marks']:c.create_text(30+(w-80)*t0/offset,15,text=name,fill='#fff',anchor='nw')
    SEGMENT_COLORS=('#ffbf69','#66dce6','#9be564','#ff7080')
    # START_RELEASE_SEPARATE (2026-11-22): withdraw and return_empty.
    EXTRA_SEGMENT_COLORS=('#c39bff','#f5f5a0')
    def _view_basis(self):
        az,el=self.view_angles
        right=np.array([-np.sin(az),np.cos(az),0.])
        up=np.array([-np.sin(el)*np.cos(az),-np.sin(el)*np.sin(az),np.cos(el)])
        return right,up
    def _draw_tcp_3d(self,data):
        """Orthographic view of the planned base_link TCP path; not robot feedback."""
        c=self.canvas;w=max(c.winfo_width(),600);h=max(c.winfo_height(),250)
        title='三维 TCP 预览 · 规划结果，不是机器人反馈 · base_link（m）· 拖动旋转'
        if data['tcp_error'] or any(s['xyz'] is None or not len(s['xyz']) for s in data['segments']):
            c.create_text(12,12,anchor='nw',fill='#ff8a80',text='三维 TCP 预览不可用：'+str(data['tcp_error']));return
        right,up=self._view_basis()
        paths=[s['xyz'] for s in data['segments']]
        cloud=np.vstack(paths+[b for b,_ in data['boxes']]+[np.zeros((1,3))])
        span=float(np.max(np.ptp(cloud,axis=0)));axis_len=max(.05,.15*span)
        cloud=np.vstack([cloud,np.eye(3)*axis_len])
        uv=np.c_[cloud@right,cloud@up];lo=uv.min(0);hi=uv.max(0);size=np.maximum(hi-lo,1e-6);mid=(lo+hi)/2
        margin=40;scale=min((w-2*margin)/size[0],(h-2*margin-20)/size[1])
        def screen(p):
            p=np.atleast_2d(np.asarray(p,float));s=np.c_[p@right,p@up]
            return np.c_[w/2+(s[:,0]-mid[0])*scale,h/2+10-(s[:,1]-mid[1])*scale]
        origin=screen(np.zeros(3))[0]
        for k,(name,color) in enumerate((('X','#ff5252'),('Y','#69f0ae'),('Z','#448aff'))):
            end=screen(np.eye(3)[k]*axis_len)[0]
            c.create_line(*origin,*end,fill=color,width=2,arrow='last');c.create_text(*end,text=name,fill=color,anchor='sw')
        c.create_text(*origin,text='base',fill='#a3b6c6',anchor='ne')
        for corners,selected in data['boxes']:
            xy=screen(corners)
            for a in range(8):
                for b in range(a+1,8):
                    if (a^b) in (1,2,4):c.create_line(*xy[a],*xy[b],fill='#ffc814' if selected else '#5f8a74',width=2 if selected else 1)
        # Short segments overlap on screen, so names go in a legend and each
        # segment end gets a dot of its color instead of an on-path label.
        for k,(s,color) in enumerate(zip(data['segments'],self.SEGMENT_COLORS+self.EXTRA_SEGMENT_COLORS)):
            xy=screen(s['xyz'])
            if len(xy)>1:c.create_line(*xy.ravel(),fill=color,width=2)
            end=xy[-1];c.create_oval(end[0]-3,end[1]-3,end[0]+3,end[1]+3,fill=color,outline='')
            y=34+16*k;c.create_rectangle(14,y-4,32,y+4,fill=color,outline='')
            c.create_text(38,y,text=s['stage'],fill=color,anchor='w')
        start=screen(paths[0][0])[0];c.create_oval(start[0]-5,start[1]-5,start[0]+5,start[1]+5,outline='#ffffff',width=2)
        c.create_text(start[0]+8,start[1]+8,text='q_start',fill='#ffffff',anchor='nw')
        c.create_text(12,10,anchor='nw',fill='#e2edf5',text=title)
        c.create_text(w-12,h-10,anchor='se',fill='#a3b6c6',
                      text=f'方位 {np.rad2deg(self.view_angles[0]):.0f}° · 俯仰 {np.rad2deg(self.view_angles[1]):.0f}° · 黄色线框=目标箱包络')
    def _drag_start(self,event):self._drag=(event.x,event.y,*self.view_angles)
    def _drag_move(self,event):
        if self.preview_mode!='3d' or self._drag is None:return
        x0,y0,az,el=self._drag
        self.view_angles=[az-(event.x-x0)*.01,float(np.clip(el+(event.y-y0)*.01,-np.pi/2+.05,np.pi/2-.05))]
        self.render_preview()
    def pick_target(self,event):
        """Choose the target by clicking a recovered box on the frozen frame."""
        m=self.manager
        if self.job_pending or m.active:raise ValueError('有任务或操作进行中，不能更改目标')
        if m.phase!='TARGET_READY' or m.observation is None:raise ValueError('请先完成观测；目标就绪后再在冻结帧上点选箱体')
        if m.observation.generation!=self.backend.observation_generation:raise ValueError('观测会话已失效，请重新准备任务')
        view=self._frozen_view;result=m.result;f=m.observation.frame
        if view is None or view['observation_id']!=f.observation_id or result is None or result.observation_id!=f.observation_id:
            raise ValueError('冻结帧与本次检测结果尚未显示，请稍候再点选')
        (W,H),(w,h)=view['source'],view['shown']
        # The image is centered in the label; undo the offset, then the thumbnail scale.
        ox=(self.frozen_image.winfo_width()-w)/2;oy=(self.frozen_image.winfo_height()-h)/2
        u=int(np.floor((event.x-ox)*W/w));v=int(np.floor((event.y-oy)*H/h))
        if not (0<=u<W and 0<=v<H):raise ValueError('点击位置不在冻结帧图像内')
        hits=[i for i,mask in enumerate(result.masks) if np.asarray(mask)[v,u]]
        recovered={b.get('detection_index') for b in m.boxes}
        usable=[i for i in hits if i in recovered]
        if not hits:raise ValueError(f'该位置（像素 {u},{v}）没有检测到箱体；请点在箱体的分割区域内')
        if not usable:raise ValueError('检测编号 '+'/'.join(map(str,hits))+' 未恢复为可信箱体几何，不能作为目标；请选择带线框的箱体')
        if len(usable)>1:raise ValueError('该位置有多个箱体掩码重叠（编号 '+'/'.join(map(str,usable))+'），请点在不重叠处或在编号框中输入')
        self.target.set(str(usable[0]))
        self.notice.set(f'已选择目标：检测编号 {usable[0]}（像素 {u},{v}）；点击“规划所选箱”开始规划')
        return usable[0]
    def update_banner(self):
        m=self.manager;c=m.cycle
        if c is not None and c.state=='STOP_UNCONFIRMED':
            text=('⚠\u00a0停止未确认：未收到机械臂实测停止反馈。软件停止不是硬件急停，如有危险请立即按现场急停。'
                  '系统不会自动释放、回原点或重试；连接保持，请现场确认机械臂状态并处置。')
            if m.vacuum.holding:text+='\n吸具可能仍持箱，阀门保持当前状态。'
        elif m.vacuum.holding and self.vacuum_test.owns():
            text=('⚠\u00a0真空实测：吸具处于吸附状态（或未确认释放），阀门保持当前状态。'
                  '其它任务与观测暂停；在“真空实测”窗口做释放测试。')
        elif m.vacuum.holding and not m.active:
            text=('⚠\u00a0吸具可能仍持箱：任务已停止，阀门保持当前状态，不会自动释放。'
                  '软件停止不是硬件急停；请现场确认并人工处置箱体后再继续。')
        else:text=None
        if text==self.banner_state:return
        self.banner_state=text
        if text is None:self.alarm_banner.pack_forget();return
        self.alarm_banner.configure(text=text,wraplength=max(200,self.root.winfo_width()-60))
        if not self.alarm_banner.winfo_manager():self.alarm_banner.pack(fill='x',after=self.livebar,padx=12,pady=(4,0))
    def execute_cycle(self):
        if not self.previewed and not getattr(self,'preview_optional',False):raise ValueError('请先查看本次完整轨迹预览')
        blockers=getattr(self,'execute_blockers',['执行条件尚未刷新'])
        if blockers:raise ValueError('尚未满足执行条件：'+'、'.join(blockers))
        self.job('execute_done',self.manager.execute)
    def vacuum_reset(self):
        from tkinter import messagebox
        m=self.manager;blockers=m.vacuum_reset_blockers()
        if blockers:raise ValueError('不能真空复位：'+'、'.join(blockers))
        text=('任务已停止，吸具被视为“可能持箱”。真空复位将发送释放指令，并按释放门限确认压力回升'
              f"（≥ {m.config['vacuum']['release_above_kpa']:g} kPa，保持 {m.config['vacuum']['release_dwell_s']:g} s）。\n"
              '机械臂不会运动。若吸盘上确有箱子，释放后箱子会脱开：请先到现场确认箱子不会掉落伤人或损坏。\n确认现在释放？')
        if not messagebox.askokcancel('确认真空复位',text,parent=self.root):
            self.details.set('已取消真空复位，未发送阀门指令。');return
        self.job('vacuum_reset_done',m.vacuum_reset)
    def reset_cycle(self):
        m=self.manager
        if not (m.cycle and m.cycle.state in {'FAILED','CANCELLED'}):raise ValueError('仅在停止已确认（失败/已取消）后可复位')
        self.job('reset_ready',m.reset_plan)
    def move_to_start(self):
        m=self.manager
        if m.active:raise ValueError('操作进行中，不能移动')
        self.job('move_ready',m.move_plan)
    def stop_cycle(self):
        self.manager.stop();self.previewed=False;self.execute_button.configure(state='disabled')
        self.details.set('已请求软件停止。保持阀门状态，继续核对实际停止反馈；不会自动返回或释放。\n'
                         '停止确认后（且未持箱）可点“↺ 复位回起点”：先规划并审计，确认后才运动。若按了硬件急停，请先在控制器上恢复使能。'
                         '注意：重新“准备观测”会以当前位置为新起点并清除本次计划，之后不能再复位到本次起点。')
    def draw_observation(self):
        m=self.manager
        obs,result,boxes,plan=m.observation,m.result,m.boxes,m.plan
        if obs is None:return
        f=obs.frame;pixels=f.rgb.copy()
        matched=result is not None and result.observation_id==f.observation_id
        # Highlight the planned target, or before planning the operator's pick.
        # Plan fields are read only for a matched result, as before.
        picked=None
        if not matched:pass
        elif plan is not None:picked=plan['target'].get('detection_index')
        else:
            text=self.target.get().strip();picked=int(text) if text.isdigit() else None
        for i,mask in enumerate(result.masks if matched else ()):
            chosen=i==picked
            tint=np.array([255,150,20]) if chosen else np.array([30,180,250])
            pixels[mask]=(pixels[mask]*(.45 if chosen else .65)+tint*(.55 if chosen else .35)).astype('uint8')
            if chosen:
                contours,_=cv2.findContours(np.asarray(mask).astype('uint8'),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(pixels,contours,-1,(255,240,60),2)
            b=result.detections[i]['bbox_xyxy'];x,y=int(b[0]),int(b[1]);cv2.putText(pixels,str(i),(x,y),cv2.FONT_HERSHEY_SIMPLEX,.7,(255,220,50),2)
        camera_world=np.linalg.inv(np.asarray(obs.world_camera))
        for box in boxes if matched else ():
            # Display only (user request 2026-11-26 "按实测的来，不要放大"): the
            # measured box; the enlarged collision envelope is unchanged in planning.
            p=transform(camera_world,(box.get('measured_box') or box)['corners_m'])
            if np.any(p[:,2]<=0):continue
            uv=project_camera(p,f.intrinsics).astype(int)
            # A fused box of a further camera keeps that camera's detection index: the operator's
            # pick (a primary index) never selects it.
            primary=(camera_rig.camera_order(self.config_single) or [None])[0]
            selected=(box['id']==plan['target']['id']) if plan is not None else (box.get('detection_index')==picked
                and box.get('camera_id',primary)==primary)
            color=(255,200,20) if selected else (60,255,120)
            for a in range(8):
                for b in range(a+1,8):
                    if (a^b) in (1,2,4):cv2.line(pixels,tuple(uv[a]),tuple(uv[b]),color,2)
            if selected and plan is not None:
                face=plan['candidate']['face'];c=np.asarray(face['center_m']);p=transform(camera_world,[c,c+.04*np.asarray(face['normal'])]);uv=project_camera(p,f.intrinsics).astype(int)
                cv2.arrowedLine(pixels,tuple(uv[0]),tuple(uv[1]),(255,70,60),3)
        im=Image.fromarray(pixels);im.thumbnail((max(1,self.frozen_image.winfo_width()),max(1,self.frozen_image.winfo_height())))
        # Retained for click mapping: source size and the displayed thumbnail size.
        self._frozen_view=dict(observation_id=f.observation_id,source=(pixels.shape[1],pixels.shape[0]),shown=(im.width,im.height))
        photo=ImageTk.PhotoImage(im);self._photos['frozen']=photo;self.frozen_image.configure(image=photo,text='')
    def update_task(self):
        """Periodic Tk callback: an exception must never stop the refresh loop."""
        if self._closed:return
        try:self._update_task_once()
        except Exception as exc:
            message=f'ERROR 任务界面刷新 {type(exc).__name__}: {exc}'
            if message!=getattr(self,'_task_refresh_error',None):
                self._task_refresh_error=message
                try:self.backend.log(message);self.notice.set(message)
                except Exception:pass
        else:self._task_refresh_error=None
        finally:
            # close_done destroys the root and sets _closed: no reschedule then.
            if not self._closed:self.root.after(100,self.update_task)
    def _draw_live_pane(self,outputs):
        """Observation tab, third pane: the newest live detection boxes with
        the same frame's SAM masks once available (display only)."""
        stage,packet=latest_live_packet(outputs,self.backend.observation_generation)
        pane=self.images['detection'].master
        if packet is None:
            if getattr(self,'_live_pane_packet',False) is not None:
                self._live_pane_packet=None;self._image_pixels.pop('detection',None)
                self.clear_image('detection','等待实时检测结果')
                pane.configure(text='实时检测与分割 · 等待结果')
            return
        if packet is getattr(self,'_live_pane_packet',None):return
        self._live_pane_packet=packet
        self.image('detection',combined_overlay(packet.frame,packet.result))
        f=packet.frame;n=len(packet.result.detections)
        pane.configure(text=f"实时检测与分割 · RGB #{f.rgb_number} · {n} 个目标 · "+
                       ('框 + 同帧分割' if stage=='segmentation' else '检测框（同帧分割处理中）'))
    def _update_task_once(self):
        self.update_banner()
        outputs,vision_status,vision_error=self.live_vision.snapshot()
        for stage,window in self.result_windows.items():
            packet=outputs.get(stage)
            if packet and packet.generation!=self.backend.observation_generation:packet=None
            window.update(packet,self.live_vision.stage_status[stage]+' · '+vision_status,vision_error)
        self._draw_live_pane(outputs)
        segmentation=outputs.get('segmentation')
        if segmentation and segmentation.generation==self.backend.observation_generation:
            self.original_detection_frame=segmentation.frame;self.original_detection_joint=segmentation.joint
            self.backend.detections=segmentation.result
        labels=self.device_labels();state=getattr(self.backend,'worker_state',self.backend.device_state)
        self.device_summary.set(' | '.join(labels[k]+'：'+state(k) for k in labels))
        self._update_rig_tab()
        network=getattr(self.backend.workers['robot'].device,'network',None)
        self.device_details.set('\n'.join(labels[k]+' · '+self.backend.endpoints[k]+' · '+
            ('通信已连接' if self.backend.workers[k].device.connected else '通信未连接')+' · '+state(k)+' · '+
            ((network.status+' · ') if k=='robot' and network else '')+self.backend.device_errors[k] for k in labels))
        while True:
            try:kind,value=self.jobs.get_nowait()
            except Empty:break
            if kind=='job_finished':
                if value==self.job_serial:self.job_pending=False
            elif kind=='progress':self.details.set(value);self.notice.set(value)
            elif kind=='error':self.details.set(value);self.notice.set(value);self.backend.log(value)
            elif kind=='capture':
                self.bound_details.set('锁定 q_start（°）：'+str(np.rad2deg(value.q_start).round(3).tolist())+
                    '\n采集 q_capture（°）：'+str(np.rad2deg(value.q_capture).round(3).tolist())+
                    f'\n本次 RGB/depth #{value.frame.rgb_number}/{value.frame.depth_number} · 等待同帧检测 / 分割'+
                    '\n起始 TCP（m）：'+str(np.asarray(value.world_tcp_start)[:3,3].round(5).tolist()))
                self.draw_observation()
            elif kind=='observation':
                obs,result,boxes=value
                self.details.set('本次 q_start（度）：'+' '.join(f'{x:.3f}' for x in np.rad2deg(obs.q_start))+f'\n恢复 {len(boxes)} 个箱体；选择检测编号或留空自动选择。')
                if boxes:
                    measured=self.config_single.get('geometry',{}).get('size_policy')=='MEASURED_PER_INSTANCE'
                    lines=[]
                    for b in boxes:
                        partial=b.get('uncertainty',{}).get('bound_method')=='RGBD_VISIBILITY_INTERVALS'
                        label=('RGB-D 保守包络，非实测箱尺寸' if partial else
                               '逐箱 RGB-D 实测尺寸，不使用先验' if measured else '碰撞包络，含先验不确定性')
                        tag=self.rig_camera_label(b.get('camera_id'))
                        lines.append(tag+str(b['detection_index'])+' → '+str((np.asarray(b.get('measured_size_m',b['size_m']))*1000).round(1).tolist())+' mm · '+label
                                     +('（另一台核对通过）' if (b.get('cross_camera') or {}).get('status')=='PASS' else ''))
                        from .measured_envelope import edge_summary
                        summary=edge_summary(b)
                        if summary:lines.append('    '+summary)
                    self.details.set(self.details.get()+'\n'+'\n'.join(lines))
                fusion=getattr(self.manager,'camera_fusion',None)
                if fusion:
                    from .dual_vision import summary as fusion_summary
                    self.details.set(self.details.get()+'\n双相机：'+fusion_summary(fusion,camera_rig.camera_labels(self.config_single))
                                     +'\n'+self.manager.reason)
                scene=getattr(self.manager,'scene',None) or {}
                artifacts=scene.get('upper_carton_pointcloud_artifacts',{})
                if artifacts.get('status')=='APPLIED':
                    self.details.set(self.details.get()+f"\n按用户指定清单排除点云 {artifacts['ignored_points']} 点（{artifacts['listed_objects']} 个原始范围，无外扩）；非传感器证实空旷，邻箱与支撑结构保留。")
                elif artifacts.get('policy')=='USER_CONFIRMED_NAMED_LIST':
                    reason={'NOT_APPLIED_NO_OBSERVED_UPPER':'尚无可关联的上箱观测',
                        'NOT_APPLIED_AMBIGUOUS_UPPER':'上箱身份不明确',
                        'NOT_APPLIED_UPPER_HAS_NO_MEASURED_BOX':'最高实例尚无实测箱体',
                        'NOT_APPLIED_UPPER_MOVED_OUTSIDE_REFERENCE':'上箱已离开清单对应位置'}.get(artifacts.get('status'),artifacts.get('status'))
                    self.details.set(self.details.get()+f"\n本次未使用点云排除清单：{reason}。")
                if any(r.get('status')=='APPLIED' for r in scene.get('confirmed_stack_support',[])):
                    self.details.set(self.details.get()+'\n下箱：尺寸未测全；按已确认叠放关系保留完整支撑障碍，未假定隐藏空间为空。')
                self.bound_details.set('锁定 q_start（°）：'+str(np.rad2deg(obs.q_start).round(3).tolist())+
                    '\n起始 TCP（m）：'+str(np.asarray(obs.world_tcp_start)[:3,3].round(5).tolist()))
                self.draw_observation()
                self.notice.set(self.details.get())
            elif kind=='plan':
                qualification=('承接区资格核验延期；支撑未确认。' if value['release']['status']=='RECEIVER_QUALIFICATION_DEFERRED_BY_USER'
                               else '承接区域按现场实测配置检查；不代表传感器证实支撑。')
                release_text=('\n带载返回到释放位姿（吸具朝下、吸具位置不变）q_release（°）'+str(np.rad2deg(value['q_release']).round(3).tolist())+'，在此释放；下一轮从这里观测和规划。'
                              if value.get('release_pose') else
                              '\n带载转运到释放点 q_release（°）'+str(np.rad2deg(value['q_release']).round(3).tolist())+'，释放后退离并空载返回 q_start；释放包络已检查。' if value.get('q_release') is not None else '\n返回同一组 q_start；释放包络已检查。')
                self.details.set('目标：'+value['target']['id']+'\n接触 TCP（m）：'+str(np.array(value['candidate']['tcp_pose'])[:3,3].round(5).tolist())+release_text+qualification)
                self.bound_details.set('锁定 q_start（°）：'+str(np.rad2deg(value['q_start']).round(3).tolist())+
                    '\n目标 '+value['target']['id']+' · 接触 TCP（m） '+str(np.asarray(value['candidate']['tcp_pose'])[:3,3].round(5).tolist())+
                    '\n释放箱心（m） '+str(np.asarray(value['release']['pose'])[:3,3].round(5).tolist())+
                    f" · 预计密封 {len(value['candidate']['active_ids'])}/12 杯 · 总阀控制、其余杯被动关闭"+
                    '\n成功条件：实测到位 → 压力稳定吸牢 → 脱离并返回原关节 → 压力稳定释放')
                self.draw_observation()
            elif kind=='payload':self.details.set(json.dumps(value,ensure_ascii=False))
            elif kind=='reset_ready':
                from tkinter import messagebox
                text=(f"复位计划已通过完整碰撞审计：{' → '.join(value['stages'])}，约 {value['duration_s']:.1f} s，"
                      f"当前离起点最大 {value['max_joint_offset_deg']:.2f}°。\n使用本任务冻结时的场景（箱子按规划时的位置）；"
                      "若箱子或周围物体已移动，请取消并人工处置。\n请手持急停。确认现在执行复位？")
                self.details.set(text)
                if messagebox.askokcancel('确认复位回起点',text,parent=self.root):self.confirmed_job('reset_done',self.manager.reset_execute)
                else:self.manager.reset=None;self.details.set('已取消复位，未发送任何运动。')
            elif kind=='move_ready':
                from tkinter import messagebox
                goal='  '.join(f'{v:.1f}' for v in value['goal_deg']);now='  '.join(f'{v:.1f}' for v in value['q_now_deg'])
                text=(f"移到观测起点的空载路径已通过完整碰撞审计，约 {value['duration_s']:.1f} s。\n"
                      f"当前关节（°）：{now}\n目标关节（°）：{goal}\n最大关节变化 {value['max_joint_offset_deg']:.1f}°。\n"
                      "使用最近一次观测冻结时的场景；若箱子或周围物体已移动，请取消。\n请手持急停。确认现在移动？")
                self.details.set(text)
                if messagebox.askokcancel('确认移到观测起点',text,parent=self.root):self.confirmed_job('reset_done',self.manager.reset_execute)
                else:self.manager.reset=None;self.details.set('已取消移动，未发送任何运动。')
            elif kind=='reset_done' and value.get('state')=='AT_OBSERVATION_START':
                self.details.set(f"已到观测起点，最大关节偏差 {value['max_error_deg']:.3f}°。请重新“准备观测”。")
            elif kind=='vacuum_reset_done':
                if value['outcome']=='RELEASE_CONFIRMED':
                    text=(f"真空复位完成：阀门后 {value['confirmed_after_valve_s']:.2f} s 确认释放（{value['pressure_kpa']:.1f} kPa），已解除持箱锁定。"
                          '可退出、做真空实测，或点“↺ 复位回起点”。')
                else:
                    text=(f"真空复位未确认：{value['outcome']}"+(f"（最高 {value['extreme_kpa']:.1f} kPa）" if value.get('extreme_kpa') is not None else '')+
                          '。仍视为可能持箱；可检查真空板后再次点“真空复位”。')
                self.details.set(text);self.notice.set(text)
            elif kind=='reset_done':self.details.set(f"已复位到起点，最大关节偏差 {value['max_error_deg']:.3f}°。请重新准备观测。")
            elif kind=='feedback':self.last_status=value;self.feedback_pending=False
            elif kind=='vacuum_test':
                self.details.set('真空实测：'+self.vacuum_test.message);self.notice.set(self.details.get())
            elif kind=='result':self.details.set(json.dumps(value,ensure_ascii=False));self.execute_button.configure(state='disabled')
            elif kind=='close_error':self.details.set(value);self.closing_single=False
            elif kind=='close_done':self._closed=True;self.root.destroy();return
        m=self.manager;state=m.cycle.state if m.cycle else m.phase
        stale=m.observation is not None and m.observation.generation!=self.backend.observation_generation
        if stale:
            self.previewed=False;self.execute_button.configure(state='disabled')
        self.reset_button.configure(state='normal' if m.cycle and m.cycle.state in {'FAILED','CANCELLED'} and not m.active
                                    and not m.vacuum.holding and not getattr(self,'job_pending',False) else 'disabled')
        self.vacuum_reset_button.configure(state='normal' if not m.vacuum_reset_blockers() and not getattr(self,'job_pending',False) else 'disabled')
        self.plan_button.configure(state='normal' if m.phase=='TARGET_READY' and not stale and not m.active and not getattr(self,'job_pending',False) else 'disabled')
        self.observe_button.configure(state='disabled' if self.job_pending or m.active or m.vacuum.holding or
                                      (m.cycle and m.cycle.state=='STOP_UNCONFIRMED') else 'normal')
        state_text='观测会话已失效，请重新准备任务' if stale and not m.active else LABELS.get(state,state)
        remaining=m.cycle.gate_remaining_s() if m.cycle is not None and hasattr(m.cycle,'gate_remaining_s') else None
        if remaining is not None:state_text=f'等待落箱位清空，剩 {remaining:.1f} s（静止持箱，持箱监视照常）'
        elapsed=f' · {self.job_label} 已用 {time.monotonic()-self.job_started:.1f} s' if self.job_pending else ''
        standing=m.standing_status()
        self.task_status.set(f'实机单箱模式 · {state_text}{elapsed} · task_id {m.task_id or "—"}'+(f' · {standing}' if standing else '')+
                             f'\n原因：{m.reason or (m.cycle.reason if m.cycle else "—")}')
        status=m.cycle.last_feedback if m.cycle and m.cycle.active else self.last_status
        status=status or {};q=status.get('actual_q');age=status.get('feedback_age_s');error=status.get('tracking_error_rad')
        joint=self.backend.joint
        if joint is not None:
            q=joint.q_rad;age=joint.stamp.age_s()
        try:p=self.manager.vacuum.pressure();pressure=f"{p['kpa']:.2f} kPa · 年龄 {__import__('time').monotonic()-p['received_s']:.3f} s"
        except Exception as e:pressure=str(e)
        faults=joint.raw.get('raw',{}) if joint else {}
        alarm=dict(alarm=joint.raw.get('alarm') if joint else None,system=faults.get('err'),joints=faults.get('joint_status',{}).get('joint_err_code'))
        command=status.get('command_q');goal=status.get('goal_q')
        def numbers(values):return '—' if values is None else ' '.join(f'{x:+09.3f}' for x in np.rad2deg(values))
        capabilities=self.last_status.get('capabilities',{})
        payload_ok=capabilities.get('payload_check',{}).get('matches',capabilities.get('payload_agrees',False))
        # The execute button follows these conditions; preview alone never enables it.
        blockers=[]
        if not (joint and joint.raw.get('enabled')):blockers.append('机械臂未使能')
        if joint and joint.raw.get('alarm'):blockers.append('控制器报警')
        if self.backend.device_state('robot')!='数据有效':blockers.append('机械臂数据无效')
        from .cycle import dry_run_policy
        dry_run=dry_run_policy(self.config_single)
        if dry_run is None and self.backend.device_state('vacuum')!='数据有效':blockers.append('真空数据无效')
        if self.config_single.get('execution_lock',{}).get('locked'):blockers.append('执行已锁定（2026-11-14 事故后待修复，需在配置中显式解锁并重启）')
        if not payload_ok:blockers.append('控制器负载未核对一致（点“刷新控制器负载（只读）”）')
        if m.phase!='PLAN_READY' or m.observation is None or stale:blockers.append('无有效计划')
        elif not self.previewed and not getattr(self,'preview_optional',False):blockers.append('未查看完整轨迹预览')
        if self.job_pending or m.active:blockers.append('操作进行中')
        validity=''
        if m.phase=='PLAN_READY' and m.observation is not None:
            try:
                remaining=m.plan_remaining_s();validity=f' · 计划剩余有效时间 {max(0.,remaining):.1f} s'
                if remaining<0:blockers.append('计划已过期，请重新观测规划')
            except ValueError:blockers.append('计划曝光时钟无效')
        self.execute_blockers=blockers
        self.execute_button.configure(state='disabled' if blockers else 'normal')
        readiness=('待执行前复核' if not blockers else '尚未满足执行条件：'+'、'.join(blockers))+validity
        if dry_run is not None:readiness='【空载演练：不吸附、不发真空指令、不判压力，箱子不会被带走】'+readiness
        self.health.set(f"执行准备：{readiness} · 实测 ° {numbers(q)}\n指令 ° {numbers(command)} · 本段目标 ° {numbers(goal)}\n跟踪误差 ° {numbers(error)} · 反馈年龄 {format(age,'.3f') if isinstance(age,(int,float)) else '—'} s · 吸具 {pressure}\n控制器报警：{alarm}")
        if self.service.process is not None and not self.feedback_pending and not m.active:
            self.feedback_pending=True
            def read():
                # Never leave feedback_pending latched by a failed read.
                try:value=self.service.feedback()
                except Exception as e:self.jobs.put(('error','机械臂状态读取失败：'+str(e)));value=self.last_status
                self.jobs.put(('feedback',value))
            threading.Thread(target=read,daemon=True).start()
    # -- vacuum bench test window ------------------------------------------------
    def open_vacuum_test(self):
        if self.vacuum_window is not None and self.vacuum_window.winfo_exists():
            self.vacuum_window.lift();return
        from tkinter import messagebox
        t=self.vacuum_test;c=self.config_single['vacuum']
        w=tk.Toplevel(self.root);w.title('真空系统实测（不运动机械臂）');w.geometry('760x520');self.vacuum_window=w
        intro=(f"只发送现场配置的吸附指令 {[hex(x) for x in c['establish_commands']]} / 释放指令 {[hex(x) for x in c['release_commands']]}，每次一键一条。\n"
               f"判定与单箱循环相同：阀门后吸具压力 ≤ {c['grip_below_kpa']:g} kPa 连续 ≥ {c['grip_dwell_s']:g} s 为吸附确认，"
               f"≥ {c['release_above_kpa']:g} kPa 连续 ≥ {c['release_dwell_s']:g} s 为释放确认，超时 {c['grip_timeout_s']:g}/{c['release_timeout_s']:g} s；"
               f"保压阈值 {c['hold_below_kpa']:g} kPa。\n机械臂不运动。停止按钮只停止等待，不改阀门；吸附后须做释放测试。结果是台架证据，不是循环验收。")
        ttk.Label(w,text=intro,wraplength=720,justify='left').pack(fill='x',padx=10,pady=8)
        gauges=StableStringVar();ttk.Label(w,textvariable=gauges,font=('DejaVu Sans Mono',11),justify='left').pack(fill='x',padx=10)
        blockers=StableStringVar();ttk.Label(w,textvariable=blockers,wraplength=720,justify='left',foreground='#b71c1c').pack(fill='x',padx=10,pady=4)
        row=ttk.Frame(w);row.pack(fill='x',padx=10,pady=6)
        def run(action,title,text):
            if not messagebox.askokcancel(title,text,parent=w):return
            def work():
                try:action();self.jobs.put(('vacuum_test',None))
                except Exception as e:self.jobs.put(('error','真空实测：'+str(e)))
            threading.Thread(target=work,daemon=True,name='vacuum-bench-test').start()
        grip=ttk.Button(row,text='吸附测试（发吸附指令）',command=lambda:self.safe(run,t.grip,'确认吸附测试',
            '将向真空板发送吸附指令（总阀，12 杯同时）。\n请确认吸盘前方无人手、箱子已贴好或按“空吸”测试；机械臂不会运动。\n确认发送？'))
        release=ttk.Button(row,text='释放测试（发释放指令）',command=lambda:self.safe(run,t.release,'确认释放测试',
            '将向真空板发送释放指令。若吸着箱子，箱子会落下：请托住箱子或确认下方安全。\n确认发送？'))
        clear=ttk.Button(row,text='人工确认无负载（清除标志）',command=lambda:self.safe(run,t.operator_clear,'人工确认无负载',
            '不发任何阀门指令，只清除本测试的“可能持箱”标志。\n仅在现场已确认吸具上没有箱子、且释放压力确认失败（如压力数据异常）时使用。\n确认？'))
        for b in (grip,release,clear):b.pack(side='left',padx=4)
        status=StableStringVar();ttk.Label(w,textvariable=status,wraplength=720,justify='left').pack(fill='x',padx=10,pady=8)
        def refresh():
            if not w.winfo_exists():return
            try:
                values=t.gauges()
                lines=[]
                for n in (1,2,3,4):
                    g=values.get(n)
                    lines.append(f"{n} {g['name']:<4} {g['kpa']:+8.2f} kPa  年龄 {g['age_s']:6.2f} s  {g['integrity']}" if g else f'{n} —')
                alarms=self.vacuum_test.owner.observer.alarms
                lines.append('报警：'+('、'.join(a['name'] for a in alarms.values()) if alarms else '无')+f' · 坏帧 {self.vacuum_test.owner.observer.bad_frames}')
                gauges.set('\n'.join(lines))
                b=t.blockers()
                busy=t.state in ('GRIPPING','RELEASING')
                grip.configure(state='disabled' if b else 'normal')
                release.configure(state='normal' if t.owns() and t.owner.holding and not busy else 'disabled')
                clear.configure(state='normal' if t.owns() and not busy else 'disabled')
                blockers.set('' if not b else '吸附测试暂不可用：'+'、'.join(b))
                status.set(t.status_text())
            except Exception as e:status.set('刷新失败：'+str(e))
            w.after(200,refresh)
        refresh()
    def choose_tool(self):raise ValueError('实机工具由本次配置绑定；更改后重启并重新准备任务')
    def change_tool(self):raise ValueError('实机模式不能切换工具参考')
    def choose_calibration(self):raise ValueError('实机外参由现场配置绑定；更改配置后重新启动')
    def choose_config(self):self.open_config()
    def load_plan(self):raise ValueError('实机单箱入口只接受本次冻结观测生成的完整计划；预览 JSON 不能导入执行')
    def start_detection(self):
        self.live_vision.retry();self.notice.set('持续检测和分割已启用；任务使用独立冻结帧')
    def stop_detection(self):
        # The base UI session reset must not stop continuous inference.
        self.detecting=False
    def _sync_observations(self):
        if self._observed_generation!=self.backend.observation_generation:
            self._observed_generation=self.backend.observation_generation
            self.original_detection_frame=None;self.original_detection_joint=None
            self._shown_detection=None
    def close(self):
        if self.closing_single:return
        if not hasattr(self,'manager'):return super().close()
        self.manager.stop();self.closing_single=True
        def finish():
            try:
                self.manager.close();self.live_vision.close();self.backend.close()
                self.jobs.put(('close_done',None))
            except Exception as e:self.jobs.put(('close_error',str(e)))
        threading.Thread(target=finish,daemon=True,name='single-carton-close').start()


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',type=Path,default=ROOT/'configs/workbench/single_carton.example.json');p.add_argument('--ui-smoke',action='store_true');p.add_argument('--check-config',action='store_true');args=p.parse_args()
    config=load(args.config)
    if args.check_config:
        print(json.dumps(dict(issues=issues(config),release_policy=config.get('release_policy'),
            receiver_qualification_deferred=config.get('release_policy')=='USER_DEFERRED_RECEIVER_QUALIFICATION',
            receiver_configured=bool(config.get('site',{}).get('receiver')),unknown_space_policy=config.get('site',{}).get('unknown_policy'),detector_backend=config['detector'].get('backend','local'),
            detector_remote_configured=bool((config['detector'].get('remote') or {}).get('host')),hardware_execution='NOT_RUN'),ensure_ascii=False,indent=2));return
    from ..controlled.service import leave_execution_cpus
    leave_execution_cpus(config['execution'].get('execution_cpus'))   # reserved CPUs for the execution process (2026-12-01)
    installation=Installation.load(config['execution']['installation']);model=CoordinateModel(URDF,URDF_SHA,installation.world_from_base,installation.tool)
    calibration=Extrinsics.load(config['camera_extrinsics']) if config.get('camera_extrinsics') else None
    calibration=apply_field_correction(calibration,config.get('camera_extrinsics_field_correction'))
    if calibration:installation.check_camera(calibration)
    mapping=load_mapping(config['execution']['mapping']);authority=Authority('eco65_single_carton_segment_v1');planner=SinglePlanner(config,mapping,authority,model)
    service=ExecutionService(mapping,config['execution'],authority,planner.binding);vacuum=VacuumOwner(config['vacuum'])
    primary_camera,extra_cameras,camera_labels,secondary=camera_rig.backend_cameras(config,installation)
    backend=SingleBackend(primary_camera,NetworkedRobotView(service,mapping,config.get('robot_network',{})),VacuumView(vacuum),service,
                          extra_cameras=extra_cameras,camera_labels=camera_labels)
    backend.secondary_calibrations=secondary
    root=tk.Tk();ui=SingleWorkbench(root,backend,planner,service,vacuum,config,model,calibration,auto_start=not args.ui_smoke)
    if args.ui_smoke:root.after(700,ui.close)
    root.mainloop()

if __name__=='__main__':main()
