"""ECO65-B continuous multi-carton entry (``eco65-workbench-continuous``).

The single-carton workbench with one more panel: one operator click starts one
job of consecutive single-carton cycles (``continuous.job.ContinuousJob``).
Startup, connection, observation, preview and planning never move hardware;
the operator can also confirm an unloaded move to the measured start.
The stop button and Esc stop the job, cycle or manual move without releasing a load.

The operator assistant (``workbench.brain``, user request 2026-11-28) is shown
in the "观测与检测" tab only: a Qwen VLM on the remote GPU assesses whether
pick-and-place may start and whether the stack may collapse, and talks with
the operator through local ASR/TTS. It is advisory only; the one action it can
cause is a voice "停止", which sends the same software stop as the stop button.

Layout (user request 2026-11-30 "VLM的对话都显示到'观测与检测'标签页，'连续抓放任务'
标签页里的大模型对话框取消掉 … 连续作业对话框放到右下区域，然后把仿真环境的显示区域放大"):
the task tab's right column is the 3D environment with the job panel under it.
"""
import argparse
import json
from pathlib import Path
import time
import tkinter as tk
from tkinter import ttk

from ..stable_ui import StableStringVar, fixed_text
from ..single_carton import ui as single_ui
from ..single_carton.ui import SingleWorkbench
from ..single_carton.vacuum import debug_removal
from .job import ContinuousJob, config_issues, settings as job_settings, END_REASONS

# Execute-button blockers that belong to the operator's manual single-cycle
# path (a job plans and executes by itself) or to the job's own activity.
MANUAL_ONLY_BLOCKERS = ('无有效计划', '未查看完整轨迹预览', '操作进行中')

# What the operator can do about a start blocker, shown next to it (display only; the blockers are unchanged).
START_HINTS = {'真空数据无效': '点本页“重试真空板”', '机械臂数据无效': '点本页“重试机械臂”',
               '机械臂未使能': '在控制器上恢复使能', '控制器报警': '在控制器上查看并清除报警'}

# Box-count choice in the merged entry (1 = one single-carton cycle); the
# configured max_cartons is the default (implementer's upper bound pending review).
JOB_COUNT_MAX = 20

JOB_STATES = dict(IDLE='未开始', STARTING='启动中', RECEIVER_CLEARING='等待落箱清空', WAIT_OPERATOR_CLEAR='等待确认落箱位已清空',
                  OBSERVING='观测中', PLANNING='规划中', EXECUTING='执行中', ENDED='已结束', RECHECK='箱间本地复核')


class ContinuousWorkbench(SingleWorkbench):
    def __init__(self, root, backend, planner, service, vacuum, config, model, calibration, *, auto_start=True):
        self.continuous_job = None
        self.job_gate_blockers = ['执行条件尚未刷新']
        self.brain_panel = None
        self._brain_context = {}
        self._brain_autostart = auto_start  # tests / --ui-smoke never connect the VLM or open the microphone
        super().__init__(root, backend, planner, service, vacuum, config, model, calibration, auto_start=auto_start)
        root.title('ECO65-B · 视觉连续抓放 · 实机模式')
        labels = [w for w in root.winfo_children() if isinstance(w, ttk.Label)]
        if labels:
            labels[0].configure(text='ECO65-B / 视觉连续抓放（每轮为完整单箱循环）')
        if len(labels) > 1:
            labels[1].configure(text='自动连接与观测不会启动运动。开始作业、执行单箱、复位或回起始位前请确认现场安全，手持急停。')
        self.tabs.tab(self.task_tab, text='连续抓放任务')
        self._build_job_panel()
        self._merge_single_into_job()

    def _merge_single_into_job(self):
        """One window (user decision 2026-12-01 "按建议改"): "▶ 开始作业" with a box
        count 1-20; the trajectory preview is optional; the 3D view follows the
        measured joints while a round executes. The "执行单箱" button was
        restored later the same day at the user's request. The separate
        single-carton entry keeps its own preview rule."""
        # User request 2026-12-01 (later): "单箱执行的按钮还是要恢复，现在只能点击'开始作业'
        # 来执行" - the "执行单箱" button stays in this window next to "▶ 开始作业"
        # (one cycle, the unchanged execute blockers); the trajectory preview
        # stays optional for both (preview_optional).
        self.preview_optional = True
        self.preview_button.configure(text='查看轨迹（可选）')
        # The observation row is too narrow beside the 3D column for all its
        # buttons, so the single-cycle execute button sits in the job panel
        # right after "▶ 开始作业" (the base refresh keeps driving its state).
        self.execute_button.pack_forget()
        self.execute_button = ttk.Button(self.job_row, text='▶ 执行单箱', command=lambda: self.safe(self.execute_cycle))
        self.execute_button.pack(side='left', padx=(6, 0), after=self.job_start_button)
        self.execute_button.configure(state='disabled')

    # -- panel ------------------------------------------------------------------
    def _build_job_panel(self):
        """Right-hand column of the task tab: the read-only 3D planning environment
        (user request 2026-11-27) on top with all the height the column has left,
        and the compact job panel at the bottom right (user request 2026-11-30).
        The texts, frozen image and trajectory preview keep the left part."""
        problems = config_issues(self.config_single)
        try:
            job = job_settings(self.config_single)
        except ValueError:
            job = None
        tab = self.task_tab
        side = ttk.Frame(tab, width=760)
        side.pack(side='right', fill='y', padx=(8, 0), before=tab.pack_slaves()[0])
        side.pack_propagate(False)
        tab.bind('<Configure>', lambda e: side.configure(width=max(420, int(e.width * .48))), add='+')
        self.job_side = side
        panel = ttk.LabelFrame(side, text='作业（箱数设 1 即单箱）', padding=4)
        panel.pack(side='bottom', fill='x', pady=(6, 0))  # packed first: the 3D view gets what remains
        self.job_panel = panel
        row = ttk.Frame(panel)
        row.pack(fill='x')
        ttk.Label(row, text='箱数').pack(side='left')
        self.job_count = tk.IntVar(value=(job or {}).get('max_cartons', 1))
        ttk.Spinbox(row, from_=1, to=max(JOB_COUNT_MAX, (job or {}).get('max_cartons', 1)), textvariable=self.job_count,
                    width=4).pack(side='left', padx=(4, 8))
        self.job_start_button = ttk.Button(row, text='▶ 开始作业', command=lambda: self.safe(self.start_job))
        self.job_start_button.pack(side='left')
        self.job_row = row
        self.job_stop_button = ttk.Button(row, text='结束作业', command=lambda: self.safe(self.stop_cycle))
        self.job_stop_button.pack(side='left', padx=(6, 0))
        self.home_button = ttk.Button(row, text='回起始位', width=8, state='disabled',
                                      command=lambda: self.safe(self.return_to_start))
        self.home_button.pack(side='left', padx=(8, 0))
        self.job_clear_button = ttk.Button(row, text='落箱位已清空', command=lambda: self.safe(self.confirm_clear))
        self.job_clear_button.pack(side='left', padx=(6, 0))
        if job is None or job['receiver_clearing']['mode'] != 'OPERATOR_CONFIRM_EACH':
            self.job_clear_button.pack_forget()
        if job is None:
            policy = '作业配置无效'
        else:
            r = job['receiver_clearing']
            clearing = {'USER_CONFIRMED_SELF_CLEARING': f'落箱自动清空 {r["clearing_time_s"]:.0f} s'
                        + ('（在下一箱转运段前等待）' if r.get('wait_position') == 'BEFORE_TRANSFER' else ''),
                        'OPERATOR_CONFIRM_EACH': '每轮确认落箱位已清空'}.get(r['mode'], r['mode'])
            order = job['target_order']
            if order['mode'] == 'TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT':
                facing = order.get('facing_base_xy')
                left = '' if facing is None else '（左 = 面向箱堆左手 = 基座 (%+.2f, %+.2f)）' % (-facing[1], facing[0])
                order_text = '先高后低、同层先中间→左→右' + (left or '（左 = 面向箱堆左手，本层首帧确定）')
            else:
                order_text = '先高后低、同层先中间'
            policy = f'{clearing} · {order_text} · 计划有效期 {job["plan_validity_s"]:.0f} s'
        self.job_policy = StableStringVar(value=policy + ('\n不能开始：' + '；'.join(problems) if problems else ''))
        ttk.Label(row, textvariable=self.job_policy, width=1).pack(side='left', fill='x', expand=True, padx=(10, 0))
        self.job_text = StableStringVar(value='连续作业未开始 · 实机执行 NOT_RUN')
        fixed_text(panel, self.job_text, height=2, pady=1)
        columns = ('round', 'target', 'result')
        self.job_rounds = ttk.Treeview(panel, columns=columns, show='headings', height=3)
        for key, title, width in (('round', '轮', 32), ('target', '目标', 48), ('result', '结果', 600)):
            self.job_rounds.heading(key, text=title)
            self.job_rounds.column(key, width=width, stretch=key == 'result', anchor='w')
        self.job_rounds.pack(fill='x', pady=(2, 0))
        self._job_rows = None
        self._build_brain_panel()
        # The 3D environment lives here permanently; the single-carton toggle button is not needed.
        from ..single_carton.scene_gpu import make_scene_view
        self.scene_button.pack_forget()
        self.scene3d = make_scene_view(side, config=self.config_single, planner=self.planner, model=self.model,
                                   manager=self.manager, backend=self.backend)
        self.scene3d.pack(side='top', fill='both', expand=True)
        self.scene_shown = True
        self.scene3d.load()
        self.root.after(500, self._scene_tick)

    def _build_brain_panel(self):
        """Operator assistant, a right-hand column of the "观测与检测" tab; display and voice stop only."""
        from ..brain import settings as brain_settings
        from ..brain.panel import BrainPanel
        path = getattr(self, 'brain_config_path', None) or brain_settings.DEFAULT_PATH
        settings, problems = brain_settings.load(path)
        if settings is not None:
            remote_problems = brain_settings.vlm_issues(settings)
            if remote_problems:
                problems = problems + ['远程 VLM：' + '、'.join(remote_problems)]
                settings = dict(settings, enabled=False)
        # Everything of the assistant lives in the "观测与检测" tab as a right-hand column: the
        # XD-Bot button with the verdict on top, the conversation under it (user 2026-11-28
        # "把对话框放到'观测与检测'标签页"; 2026-11-30 "VLM的对话都显示到'观测与检测'标签页，
        # '连续抓放任务'标签页里的大模型对话框取消掉"). The task tab holds no assistant widget.
        observe = self.observe
        chat_side = ttk.Frame(observe, width=460)
        chat_side.pack(side='right', fill='y', padx=(8, 0), before=observe.pack_slaves()[0])
        chat_side.pack_propagate(False)
        observe.bind('<Configure>', lambda e: chat_side.configure(width=max(360, int(e.width * .32))), add='+')
        self.brain_chat_side = chat_side
        self.brain_panel = BrainPanel(chat_side, settings=settings, issues=problems, make_brain=lambda notify: self._make_brain(settings, notify),
                                      on_voice_stop_ui=lambda: self.safe(SingleWorkbench.stop_cycle, self),
                                      start=self._brain_autostart, chat_parent=chat_side)
        self.brain_panel.pack(side='top', fill='x', before=self.brain_panel.chat)

    def _make_brain(self, settings, notify):
        from ..brain.assistant import OperatorBrain
        from ..brain.vlm_client import RemoteQwenVL
        from ..brain.voice import VoiceLoop
        v = settings['vlm']
        model = dict(relative_directory=v['model']['relative_directory'], files=v['model_files'])
        voice = settings.get('voice') or {}
        return OperatorBrain(
            settings, vlm_factory=lambda: RemoteQwenVL(v['remote'], model, max_pixels=v.get('max_pixels', 640 * 480)),
            frame_provider=self._brain_frame, context_provider=lambda: self._brain_context,
            stop_callback=self._brain_voice_stop, notify=notify,
            voice_factory=(lambda on_text, on_status: VoiceLoop(voice, on_text, on_status)) if voice.get('enabled') else None)

    def _brain_frame(self):
        """Newest live colour frame of this session (called from the brain thread; snapshot is locked)."""
        outputs, _, _ = self.live_vision.snapshot()
        _, packet = single_ui.latest_live_packet(outputs, self.backend.observation_generation)
        if packet is None:
            return None, None
        return packet.frame.rgb, packet.frame.rgb_number

    def _brain_voice_stop(self, text):
        """Voice stop from the listener thread: the stop signals only (both are thread-safe
        event sets); the widgets are updated on the Tk thread by the panel."""
        if self.continuous_job is not None and self.continuous_job.running:
            self.continuous_job.stop()
        self.manager.stop()
        self.backend.log(f'VOICE_STOP 语音停止：{text}')

    def close_hazards(self):
        out = list(super().close_hazards())
        if self.job_running():
            out.insert(0, '连续作业正在进行：退出前先停止作业')
        return out

    def close(self, force=False):
        """Always able to exit (user 2026-12-15 "任何时候界面都应该能退出"): the hazards are confirmed here once, a
        running job is stopped, then the single-carton close runs (forced when confirmed)."""
        if getattr(self, 'closing_single', False):
            return
        if hasattr(self, 'manager') and not force:
            hazards = self.close_hazards()
            if hazards:
                if not self.ask_close(hazards):
                    return
                force = True
        if self.continuous_job is not None and self.continuous_job.running:
            self.continuous_job.stop()
        if self.brain_panel is not None:
            self.brain_panel.close()
            self.brain_panel = None
        super().close(force=force)

    # -- actions ----------------------------------------------------------------
    def job(self, kind, fn):
        if self.job_running():
            raise ValueError('作业进行中：观测/规划等操作已禁用，请先结束作业')
        return super().job(kind, fn)

    def job_running(self):
        return self.continuous_job is not None and self.continuous_job.running

    def return_to_start(self):
        from tkinter import messagebox
        from ..single_carton import manual_start
        blockers = self.start_blockers()
        if blockers:
            raise ValueError('暂不能回起始位，' + self.start_reason(blockers))
        m = self.manager
        if m.cycle and m.cycle.state in {'FAILED', 'CANCELLED', 'PLAN_READY'}:
            if not messagebox.askokcancel('重新观测现场', '回起始位将清除本次抓放计划和复位点。继续规划？',
                                          parent=self.root, default='cancel'):
                return
        self.job('home_ready', lambda: manual_start.prepare(m))

    def start_job(self):
        if self.job_running():
            raise ValueError('连续作业已在进行')
        if getattr(self, 'job_pending', False) or self.manager.active:
            raise ValueError('有单箱操作进行中，不能开始连续作业')
        blockers = list(self.job_gate_blockers)
        if blockers:
            raise ValueError('尚未满足执行条件：' + '、'.join(blockers))
        count = int(self.job_count.get())
        config = dict(self.config_single, continuous_job=dict(self.config_single['continuous_job'], max_cartons=count))
        from tkinter import messagebox
        settings = job_settings(config)
        text = (f'开始作业：{count} 箱{"（单箱）" if count == 1 else ""}。每轮自动观测 → 规划 → 执行完整单箱循环，'
                + (f'释放后立即拍新帧并规划下一箱；下一箱带着箱子停在转运段前，等满释放后 {settings["receiver_clearing"]["clearing_time_s"]:.1f} s 落箱自动清空再转运。\n'
                   if settings["receiver_clearing"].get('wait_position') == 'BEFORE_TRANSFER' else
                   f'释放后{"等待 %.1f s 落箱自动清空" % settings["receiver_clearing"]["clearing_time_s"] if settings["receiver_clearing"]["mode"] == "USER_CONFIRMED_SELF_CLEARING" else "等待你确认落箱位已清空"}，再拍新帧开始下一轮。\n')
                + '任一轮未完成、设备或会话变化、没有可抓目标或没有完整计划时作业结束，不自动恢复。\n'
                '请手持急停。确认现在开始？')
        if debug_removal(config.get('vacuum')):
            text=(f'关泵调试 · {count} 箱。确认真空泵已关闭，真空阀仍会按流程动作。压力、吸放和阀写入异常仅记录。\n'
                  '每箱按现场已移走处理，可能从释放位直接去下一箱。请确保移箱安排可靠，人员远离运动区域。\n'
                  '若箱子未移走或现场有人进入，立即停止作业。请手持急停。确认开始调试？')
        if not messagebox.askokcancel('确认开始作业', text, parent=self.root,default='cancel'):
            self.details.set('已取消，未开始作业。')
            return
        self.previewed = False
        job = ContinuousJob(self.manager, config, notify=lambda k, v: self.jobs.put((k, v)), execute_gate=self.job_gate)
        job.start()
        self.continuous_job = job
        self.job_text.set(f'连续作业 {job.job_id[:8]} 已开始 · 记录 {job.folder}')

    def job_gate(self):
        """Called by the job thread right before each round's execute."""
        return list(self.job_gate_blockers)

    def confirm_clear(self):
        if not self.job_running():
            raise ValueError('没有进行中的连续作业')
        self.continuous_job.confirm_receiver_clear()

    def stop_cycle(self):
        if self.continuous_job is not None and self.continuous_job.running:
            self.continuous_job.stop()
        super().stop_cycle()

    # -- start conditions ---------------------------------------------------------
    def start_blockers(self):
        """Every reason the start button is grey while no job runs, in the operator's words (the conditions are unchanged)."""
        m = self.manager
        why = []
        if getattr(self, 'job_pending', False) or m.active:
            why.append('上一个操作还没结束')
        if m.vacuum.holding:
            why.append('可能还持着箱子（先现场处理，再点“真空复位（释放）”）')
        if m.cycle and m.cycle.state == 'STOP_UNCONFIRMED':
            why.append('机械臂停止未确认，请现场检查')
        return why + list(self.job_gate_blockers) + list(config_issues(self.config_single))

    @staticmethod
    def start_reason(why):
        return '、'.join(w + (f'（{START_HINTS[w]}）' if w in START_HINTS else '') for w in why)

    # -- refresh ----------------------------------------------------------------
    def _update_task_once(self):
        super()._update_task_once()
        if self._closed:  # the base refresh destroyed the window on close
            return
        blockers = getattr(self, 'execute_blockers', None)
        if blockers is not None:
            self.job_gate_blockers = [b for b in blockers if b not in MANUAL_ONLY_BLOCKERS and not b.startswith('计划')]
        running = self.job_running()
        if running:
            for button in (self.observe_button, self.plan_button, self.execute_button, self.reset_button,
                           getattr(self, 'move_button', None)):
                if button is not None:
                    button.configure(state='disabled')
        m = self.manager
        why = self.start_blockers()
        startable = not running and not why
        self.job_start_button.configure(state='normal' if startable else 'disabled')
        action = getattr(self, 'job_kind', None) if self.job_pending else None
        self.home_button.configure(text={'home_ready':'回位规划中', 'home_done':'正在回位'}.get(action, '回起始位'),
                                   state='normal' if startable and self.standing_mode and
                                   self.config_single.get('site_layout') and not self.restart_required else 'disabled')
        self.job_stop_button.configure(state='normal' if running else 'disabled')
        self._brain_context = self._brain_snapshot(running)
        job = self.continuous_job
        if job is None:
            # Refreshed on every tick: a reason shown at start-up (devices still
            # connecting) must not stay once the gate is clear (2026-11-26).
            if startable:
                self.job_text.set('作业未开始 · 可以开始：设好箱数，点“▶ 开始作业” · 实机执行 NOT_RUN')
            elif not running:
                self.job_text.set('作业未开始 · 尚不能开始：' + self.start_reason(why) + ' · 实机执行 NOT_RUN')
            return
        status = job.status()
        if job.settings['receiver_clearing']['mode'] == 'OPERATOR_CONFIRM_EACH':
            self.job_clear_button.configure(state='normal' if status['state'] == 'WAIT_OPERATOR_CLEAR' else 'disabled')
        head = (f'作业 {status["job_id"][:8]} · {JOB_STATES.get(status["state"], status["state"])} · '
                + (f'已完成 {status["completed"]}/{status["max_cartons"]} 箱' if not status.get('pressure_record_only') else
                 f'已走完 {status["flow_completed"]}/{status["max_cartons"]} 箱（压力显示吸住 {status["completed"]} 箱）'))
        if debug_removal(self.config_single.get('vacuum')):
            head = '关泵调试 · 真空故障仅记录 · 外部移箱  |  ' + head
        if status.get('batch'):
            # Batch pick (6h): batch and position; one view until the user's view table (6f).
            head += f' · 第 {status["batch"]} 批第 {status.get("batch_position") or 1} 箱 · 下一视角：同一视角（视角表未提供）'
        if status['end']:
            head += f' · 结束原因：{status["end"]["label"]}'
        # After a job the button can be grey too: say why first (user report 2026-12-16; it was shown before the first job only).
        again = '' if running else ('可以开始下一次作业\n' if startable else '尚不能开始下一次作业：' + self.start_reason(why) + '\n')
        self.job_text.set(again + head + '\n' + (status['detail'] or '') + f' · 记录 {status["folder"]}')
        rows = [(str(r['round']), str(r.get('target_detection_index', '—')),
                 ('顺序 ' + '→'.join(map(str, (r.get('target_order') or {}).get('order', []))) + ' · '
                  if (r.get('target_order') or {}).get('order') else '') + self._round_result(r)) for r in status['rounds']]
        if rows != self._job_rows:
            self._job_rows = rows
            self.job_rounds.delete(*self.job_rounds.get_children())
            for row in rows:
                self.job_rounds.insert('', 'end', values=row)

    def _brain_snapshot(self, running):
        """Plain-data system status for the VLM prompt (built on the Tk thread, swapped atomically)."""
        m = self.manager
        detections = getattr(self.backend, 'detections', None)
        try:
            detected = len(detections.detections) if detections is not None else None
        except AttributeError:
            detected = None
        job = self.continuous_job
        status = job.status() if job is not None else None
        return dict(
            task_status=self.task_status.get()[:300], devices={k: self.backend.device_state(k) for k in ('camera', 'robot', 'vacuum')},
            live_detections=detected, job_running=running, job_state=(status or {}).get('state'),
            job_completed=(status or {}).get('completed'), job_end=((status or {}).get('end') or {}).get('label'),
            execute_blockers=list(self.job_gate_blockers)[:8], holding_load=bool(m.vacuum.holding),
            cycle_state=getattr(m.cycle, 'state', None))

    @staticmethod
    def _round_result(r):
        skipped = (r.get('target_order') or {}).get('skipped') or []
        note = ('；跳过 ' + ', '.join(f'{s["detection_index"]}（上方压着 {s["above"]}）' for s in skipped)) if skipped else ''
        if r.get('cycle_state'):
            return f'{r["cycle_state"]} · {r.get("physical_result")}' + (f' · {r.get("cycle_reason")}' if r.get('cycle_reason') else '') + note
        if r.get('planning') == 'FAILED':
            return '规划失败：' + str(r.get('reason', ''))[:160] + note
        if r.get('execution') == 'REFUSED':
            return '执行被拒：' + str(r.get('reason', ''))[:160] + note
        if r.get('planning') == 'PLAN_READY':
            return '计划就绪 / 执行中' + note
        return ('观测：检测 %s 个，可测 %s 个' % (r.get('detections', '—'), len(r.get('measured_boxes', []) or []))) + note


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, required=True)
    p.add_argument('--ui-smoke', action='store_true')
    p.add_argument('--check-config', action='store_true')
    p.add_argument('--brain-config', type=Path, default=None, help='智能助手配置（默认 configs/brain/eco65_brain.json）')
    args = p.parse_args()
    config = single_ui.load(args.config)
    problems = config_issues(config)
    if not problems:
        from .job import apply_to_config
        apply_to_config(config)
    if args.check_config:
        print(json.dumps(dict(single_carton_issues=single_ui.issues(config), continuous_job_issues=problems,
                              continuous_job=None if problems else job_settings(config),
                              plan_validity_s=config.get('plan_validity_s'), hardware_execution='NOT_RUN'),
                         ensure_ascii=False, indent=2))
        return
    from ..coordinates import Extrinsics, CoordinateModel, Installation, apply_field_correction
    from ..ui import URDF, URDF_SHA, load_mapping
    from ..controlled.service import ExecutionService
    from ..controlled.trajectory import Authority
    from ..single_carton import camera_model
    from ..single_carton.network import NetworkedRobotView
    from ..single_carton.live import SingleBackend
    from ..single_carton.planner import SinglePlanner
    from ..single_carton.vacuum import VacuumOwner, VacuumView
    from ..single_carton.lift import settings as lift_settings
    # The execution process gets its reserved CPUs (controlled.service, user request
    # 2026-12-01 "SEND_DEADLINE_MISSED ... 必须要根治"): this process and its later
    # children (planners, vision) leave them before anything else starts.
    from ..controlled.service import leave_execution_cpus
    affinity = leave_execution_cpus(config['execution'].get('execution_cpus'))
    print('执行进程专用 CPU：' + (f"{affinity['reserved']}，界面进程使用 {affinity['cpus'][0]}-{affinity['cpus'][-1]}"
                               if affinity.get('mode') == 'UI_LEAVES_RESERVED' else affinity.get('mode', '')), flush=True)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    calibration = Extrinsics.load(config['camera_extrinsics']) if config.get('camera_extrinsics') else None
    calibration = apply_field_correction(calibration, config.get('camera_extrinsics_field_correction'))
    if calibration:
        installation.check_camera(calibration)
    mapping = load_mapping(config['execution']['mapping'])
    authority = Authority('eco65_single_carton_segment_v1')
    planner = SinglePlanner(config, mapping, authority, model)
    service = ExecutionService(mapping, config['execution'], authority, planner.binding)
    vacuum = VacuumOwner(config['vacuum'], lift=lift_settings(config))
    # camera.model (user 2026-12-14: one Gemini 335L replaces the D435i; absent = the D435i, unchanged).
    backend = SingleBackend(camera_model.make_observer(config), NetworkedRobotView(service, mapping, config.get('robot_network', {})),
                            VacuumView(vacuum), service)
    root = tk.Tk()
    ContinuousWorkbench.brain_config_path = args.brain_config
    ui = ContinuousWorkbench(root, backend, planner, service, vacuum, config, model, calibration, auto_start=not args.ui_smoke)
    if args.ui_smoke:
        root.after(int(__import__('os').environ.get('ECO65_SMOKE_MS','700')), ui.close)
    root.mainloop()


if __name__ == '__main__':
    main()
