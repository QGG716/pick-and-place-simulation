"""User report 2026-12-16 "点了“结束作业”后，就再也点不了“开始作业”": a repeated click on 连接真空板 must not close the
working link, and a grey start button always says why. The real window and task manager over a fake serial port; no
hardware, no valve frame, nothing executed."""
import gc
import time
import tkinter as tk
from types import SimpleNamespace
from pathlib import Path

import pytest

from unloading_sim.workbench.continuous import ui as continuous_ui
from unloading_sim.workbench.continuous.job import ContinuousJob
from unloading_sim.workbench.continuous.ui import ContinuousWorkbench
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.live import SingleBackend
from unloading_sim.workbench.single_carton.ui import SingleWorkbench
from unloading_sim.workbench.single_carton.vacuum import VacuumOwner, VacuumView
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.coordinates import Installation, CoordinateModel, Extrinsics
from unloading_sim.workbench.ui import URDF, URDF_SHA
from eco65_test_inputs import use_committed_installation, use_synthetic_remote_detector
from test_single_carton_live import Camera, Device
from test_single_carton_vacuum_bench import heartbeat


class Port:
    """Heartbeats every 0.1 s; records every written byte."""
    def __init__(self):
        self.writes, self.closed, self.fail, self.due = [], False, False, 0.

    def read(self, _n):
        if self.closed or self.fail:
            raise OSError('serial link gone')
        time.sleep(.01)
        if time.monotonic() < self.due:
            return b''
        self.due = time.monotonic() + .1
        return heartbeat(-2.)

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def close(self):
        self.closed = True


def until(condition, timeout=5., step=lambda: None):
    end = time.monotonic() + timeout
    while time.monotonic() < end and not condition():
        step()
        time.sleep(.02)
    return condition()


@pytest.fixture
def bench(tmp_path, monkeypatch):
    c = use_synthetic_remote_detector(use_committed_installation(load(Path('configs/workbench/single_carton.example.json'))), tmp_path)
    c.update(start_joint_check='ENABLED', start_joint_tolerance_deg=0.02, start_joint_tolerance_basis='test', record_root=str(tmp_path / 'records'),
             continuous_job=dict(max_cartons=3, receiver_clearing=dict(mode='USER_CONFIRMED_SELF_CLEARING', clearing_time_s=3, basis='test')))
    install = Installation.load(c['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, install.world_from_base, install.tool)
    service = SimpleNamespace(process=None, request_stop=lambda: None, close=lambda: None, check_payload=lambda: {})
    ports = []
    vacuum = VacuumOwner(c['vacuum'], open_port=lambda path: ports.append(Port()) or ports[-1])
    planner = SimpleNamespace(authority=Authority('eco65_single_carton_segment_v1'), close=lambda: None)
    backend = SingleBackend(Camera(), Device(True), VacuumView(vacuum), service)
    root = tk.Tk()
    workbench = ContinuousWorkbench(root, backend, planner, service, vacuum, c, model, Extrinsics.load(c['camera_extrinsics']), auto_start=False)
    backend.start_observation(SimpleNamespace(invalidate=lambda g: None, start=lambda: None, offer=lambda *a: None, close=lambda: None))
    # The robot side is not part of this test: only the vacuum condition of the real refresh reaches the gate.
    real = SingleWorkbench._update_task_once

    def refresh(self):
        real(self)
        self.execute_blockers = [b for b in self.execute_blockers if b in ('真空数据无效', '操作进行中', '无有效计划')]
    monkeypatch.setattr(SingleWorkbench, '_update_task_once', refresh)
    workbench.ports, workbench.owner = ports, vacuum
    yield workbench
    workbench._closed = True
    workbench.manager.cycle = None
    if vacuum.connected:
        vacuum.task_id, vacuum.holding = None, False
        vacuum.disconnect()
    workbench.manager.close(); backend.close()
    for ident in root.tk.call('after', 'info'): root.after_cancel(ident)
    root.destroy(); del workbench, backend, root; gc.collect()


def settle(ui, condition, timeout=5.):
    return until(condition, timeout, ui._update_task_once)


def button(ui):
    return str(ui.job_start_button.cget('state'))


def connect(ui, path='/dev/fake'):
    ui.backend.command('vacuum', 'connect', path)
    assert until(lambda: not ui.backend.workers['vacuum'].busy)


def test_a_repeated_connect_keeps_the_working_link(bench):
    ui = bench
    connect(ui)
    assert settle(ui, lambda: button(ui) == 'normal'), ui.job_text.get()
    connect(ui)                                       # the click that closed the link in the field
    time.sleep(.3)
    assert ui.owner.connected and len(ui.ports) == 1 and not ui.ports[0].closed
    assert settle(ui, lambda: ui.backend.device_state('vacuum') == '数据有效') and button(ui) == 'normal'
    connect(ui, '/dev/other')                         # another port: refused, the link stays
    time.sleep(.3)
    assert ui.owner.connected and len(ui.ports) == 1
    assert ui.ports[0].writes == []


def test_start_after_stop_and_the_reason_when_it_is_grey(bench, monkeypatch):
    ui, m = bench, bench.manager
    connect(ui)
    assert settle(ui, lambda: button(ui) == 'normal')

    def observing():
        m._enter()
        try:
            while not m.stop_event.is_set():
                time.sleep(.01)
            raise ValueError('CANCELLED')
        finally:
            m.busy = False
    monkeypatch.setattr(m, 'observe', observing)
    job = ContinuousJob(m, ui.config_single, notify=lambda k, v: ui.jobs.put((k, v)), execute_gate=ui.job_gate)
    job.start()
    ui.continuous_job = job
    assert settle(ui, lambda: job.status()['state'] == 'OBSERVING') and button(ui) == 'disabled'
    assert '尚不能开始' not in ui.job_text.get()
    ui.stop_cycle()
    assert settle(ui, lambda: button(ui) == 'normal'), ui.job_text.get()
    assert ui.job_text.get().startswith('可以开始下一次作业') and '操作员停止' in ui.job_text.get()

    ui.backend.command('vacuum', 'disconnect')        # the operator's own click: no failure without a reason
    assert settle(ui, lambda: button(ui) == 'disabled')
    assert settle(ui, lambda: ui.backend.device_state('vacuum') == '已断开') and ui.backend.device_errors['vacuum'] == ''
    ui._update_task_once()
    assert ui.job_text.get().startswith('尚不能开始下一次作业：真空数据无效（点本页“重试真空板”）')

    ui.serial_port.set('/dev/fake')
    ui.retry_device('vacuum')                         # what the text says
    assert settle(ui, lambda: button(ui) == 'normal')
    ui.ports[-1].fail = True                          # a real loss keeps its reason, and the next connection forgets it
    assert settle(ui, lambda: button(ui) == 'disabled')
    assert settle(ui, lambda: 'serial link gone' in ui.backend.device_errors['vacuum']) and ui.backend.device_state('vacuum') == '连接失败'
    ui.retry_device('vacuum')
    assert settle(ui, lambda: button(ui) == 'normal') and ui.owner.last_error == ''
    assert all(p.writes == [] for p in ui.ports)


def test_every_other_start_condition_is_named(bench):
    ui, m = bench, bench.manager
    connect(ui)
    assert settle(ui, lambda: button(ui) == 'normal')
    ui.owner.holding = True
    ui._update_task_once()
    assert button(ui) == 'disabled' and '可能还持着箱子' in ui.job_text.get()
    ui.owner.holding = False
    m.cycle = SimpleNamespace(state='STOP_UNCONFIRMED', active=False, reason='')
    assert '机械臂停止未确认，请现场检查' in ui.start_blockers()
    m.cycle = None
    assert set(continuous_ui.START_HINTS) <= {'真空数据无效', '机械臂数据无效', '机械臂未使能', '控制器报警'}
