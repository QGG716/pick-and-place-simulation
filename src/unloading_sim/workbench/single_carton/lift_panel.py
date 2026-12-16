"""The scissor-lift window (user 2026-12-16): target height, stop, fault reset and the one-time height calibration.

Every command follows one click and one confirmation; opening the window sends nothing."""
import threading
import tkinter as tk
from tkinter import ttk

from ..stable_ui import StableStringVar


class LiftPanel:
    def __init__(self, app):
        self.app = app
        self.lift = app.manager.lift
        self.window = None
        self.lift.external_blockers = self.external_blockers

    def external_blockers(self):
        out = []
        if getattr(self.app, 'job_pending', False):
            out.append('有操作正在处理')
        running = getattr(self.app, 'job_running', None)
        if callable(running) and running():
            out.append('连续作业进行中')
        return out

    def target(self):
        text = self.entry.get().strip()
        lo, hi = self.lift.setting['target_range_mm']
        if not text.isdigit() or not lo <= int(text) <= hi:
            raise ValueError(f'目标高度请填 {lo}–{hi} 的整数（mm，板子的高度）')
        return int(text)

    def open(self):
        if self.window is not None and self.window.winfo_exists():
            self.window.lift()
            return
        w = tk.Toplevel(self.app.root)
        w.title('剪叉升降（不运动机械臂、不动真空）')
        w.geometry('800x560')
        self.window = w
        lo, hi = self.lift.setting['target_range_mm']
        ttk.Label(w, wraplength=760, justify='left', text=(
            f'高度都是主控板自己的读数（拉线传感器，mm）。目标范围 {lo}–{hi} mm。每次点击只走一次，到位由板子上报并再查询一次确认。\n'
            '升降动过以后，之前的观测和计划作废，停稳后自动重新观测。“停止升降”、顶部停止按钮、Esc 都会让升降停下；它们不是硬件急停。'
        )).pack(fill='x', padx=10, pady=8)
        self.status = StableStringVar()
        ttk.Label(w, textvariable=self.status, wraplength=760, justify='left').pack(fill='x', padx=10, pady=4)
        self.blockers = StableStringVar()
        ttk.Label(w, textvariable=self.blockers, wraplength=760, justify='left', foreground='#b71c1c').pack(fill='x', padx=10, pady=2)
        row = ttk.Frame(w)
        row.pack(fill='x', padx=10, pady=8)
        ttk.Label(row, text='目标高度').pack(side='left')
        self.entry = StableStringVar()
        ttk.Entry(row, textvariable=self.entry, width=7).pack(side='left', padx=4)
        ttk.Label(row, text='mm').pack(side='left')
        self.move_button = ttk.Button(row, text='升降到目标高度', command=lambda: self.app.safe(self.move))
        self.stop_button = ttk.Button(row, text='■ 停止升降', command=lambda: self.app.safe(self.stop))
        self.reset_button = ttk.Button(row, text='故障复位', command=lambda: self.app.safe(self.reset))
        for b in (self.move_button, self.stop_button, self.reset_button):
            b.pack(side='left', padx=6)
        if self.lift.height is not None:
            self._calibration(w)
        self.refresh()

    def _calibration(self, w):
        frame = ttk.LabelFrame(w, text='高度标定（板子读数对应现场实际高度，只需做一次）', padding=8)
        frame.pack(fill='x', padx=10, pady=8)
        ttk.Label(frame, wraplength=740, justify='left', text=(
            '升降停稳后，用尺量剪叉底板底面到顶板上表面的距离，填在下面再保存。一个点就能用；'
            '再换一个高度（相差至少 50 mm，最好一低一高）存第 2 点会更准。保存后要重启界面才生效。')).pack(fill='x')
        row = ttk.Frame(frame)
        row.pack(fill='x', pady=6)
        ttk.Label(row, text='现在量得').pack(side='left')
        self.measured = StableStringVar(value='')
        ttk.Entry(row, textvariable=self.measured, width=7).pack(side='left', padx=4)
        ttk.Label(row, text='mm').pack(side='left')
        ttk.Button(row, text='保存为第 1 点', command=lambda: self.app.safe(self.calibrate, False)).pack(side='left', padx=6)
        ttk.Button(row, text='保存为第 2 点', command=lambda: self.app.safe(self.calibrate, True)).pack(side='left', padx=6)
        self.calibration_note = StableStringVar()
        ttk.Label(frame, textvariable=self.calibration_note, wraplength=740, justify='left').pack(fill='x')

    # -- actions -------------------------------------------------------------------
    def confirm(self, title, text):
        from tkinter import messagebox
        return bool(messagebox.askokcancel(title, text, icon='warning', parent=self.window))

    def _background(self, action):
        def work():
            try:
                outcome = action()
                self.app.jobs.put(('progress', '剪叉升降：' + outcome['text']))
            except Exception as e:
                self.app.jobs.put(('error', '剪叉升降：' + str(e)))
        threading.Thread(target=work, daemon=True, name='lift-operation').start()

    def _refuse(self, reset=False):
        blockers = self.lift.operation_blockers(reset=reset)
        if blockers:
            raise ValueError('不能操作升降：' + '、'.join(blockers))

    def move(self):
        target = self.target()
        self._refuse()
        current = self.lift.status.current_mm
        height = self.lift.height
        checked = height is not None and height.calibrated
        note = ('软件会先核对升降经过的地方有没有机械臂和吸具；人、箱子和其它东西要靠你看。' if checked else
                '高度还没标定，软件不能核对机械臂和吸具是否挡住升降，请先到现场看清楚。')
        if not self.confirm('确认升降', f'升降将从 {current} mm {"上升" if target > current else "下降"}到 {target} mm。\n'
                            f'{note}\n请确认升降台上面、下面和四周没有人和杂物，横带上没有箱子。\n'
                            '之前的观测和计划会作废。机械臂不会动。\n确认升降？'):
            return
        self._background(lambda: self.lift.move(target))

    def stop(self):
        self.lift.stop_now()
        self.app.notice.set('已发送停止升降')

    def reset(self):
        self._refuse(reset=True)
        if not self.confirm('确认故障复位', '将发送电机故障复位，板子会重新初始化电机，升降有可能动。\n'
                            '请确认升降台上面、下面和四周没有人和杂物，故障原因已排除。\n确认复位？'):
            return
        self._background(self.lift.reset_fault)

    def calibrate(self, second):
        text = self.measured.get().strip()
        try:
            overall = float(text)
        except ValueError:
            raise ValueError('请填现场量得的整体高度（mm）')
        reasons = self.lift.readiness()
        if reasons or self.lift.settled_mm is None:
            raise ValueError('升降没有稳定读数，不能标定：' + '、'.join(reasons))
        reading = self.lift.settled_mm
        if not self.confirm('确认标定', f'把板子读数 {reading} mm 记为整体高度 {overall:g} mm（底板底面到顶板上表面）。\n'
                            '规划用的升降高度会按它换算，量错会让碰撞检查用错高度。\n保存？'):
            return
        self.lift.height.save_calibration(reading, overall, second)
        self.app.restart_required = True
        self.calibration_note.set(f'已保存：板子 {reading} mm = 整体 {overall:g} mm。请关闭并重新启动界面后再规划。')
        self.app.notice.set('升降高度标定已保存，重启界面后生效')

    # -- display -------------------------------------------------------------------
    def refresh(self):
        w = self.window
        if w is None or not w.winfo_exists():
            return
        try:
            self.status.set(self.lift.status_text())
            blockers = self.lift.operation_blockers()
            self.move_button.configure(state='disabled' if blockers else 'normal')
            self.reset_button.configure(state='disabled' if self.lift.operation_blockers(reset=True) else 'normal')
            self.blockers.set('' if not blockers else '现在不能升降：' + '、'.join(blockers))
        except Exception as e:
            self.status.set('刷新失败：' + str(e))
        w.after(200, self.refresh)
