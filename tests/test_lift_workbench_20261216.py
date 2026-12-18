"""Scissor lift in the workbench (user 2026-12-16): window, interlocks, the height frozen with an observation and the
execute gate. The real task manager and continuous UI over a fake board; no hardware, no robot, nothing executed."""
import functools
import gc
import json
import os
import subprocess
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.continuous.ui import ContinuousWorkbench
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.coordinates import CoordinateModel, Extrinsics, Installation
from unloading_sim.workbench.single_carton import lift as L
from unloading_sim.workbench.single_carton import lift_height as H
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.live import SingleBackend
from unloading_sim.workbench.single_carton.vacuum import VacuumOwner, VacuumView
from unloading_sim.workbench.ui import URDF, URDF_SHA
from eco65_test_inputs import use_committed_installation, use_synthetic_remote_detector
from test_lift_board_20261216 import ROOT, SETTING, VACUUM, Board, until, variant
from test_single_carton_live import Camera, Device


def build(tmp_path, calibrated, **board_options):
    mod, before = variant()
    site = mod.lift(before)['site_layout']
    site['lift']['sensor']['calibration_file'] = str(tmp_path / 'calibration.json')
    c = use_synthetic_remote_detector(use_committed_installation(load(Path('configs/workbench/single_carton.example.json'))), tmp_path)
    c.update(start_joint_check='ENABLED', start_joint_tolerance_deg=0.02, start_joint_tolerance_basis='test', record_root=str(tmp_path / 'records'),
             continuous_job=dict(max_cartons=3, receiver_clearing=dict(mode='USER_CONFIRMED_SELF_CLEARING', clearing_time_s=3, basis='test')),
             lift_control=dict(SETTING), site_layout=site)
    if calibrated:
        H.LiftHeight(c, ROOT).save_calibration(250, 300)
        H.load_calibration(c, ROOT)
    install = Installation.load(c['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, install.world_from_base, install.tool)
    service = SimpleNamespace(process=None, request_stop=lambda: None, close=lambda: None, check_payload=lambda: {}, snapshot=lambda: None,
                              feedback=lambda: {}, tail=lambda *a: [], stop_requested=None)
    board = Board(**dict(dict(height=250), **board_options))
    vacuum = VacuumOwner(VACUUM, open_port=lambda path: board, lift=SETTING)
    planner = SimpleNamespace(authority=Authority('eco65_single_carton_segment_v1'), close=lambda: None)
    backend = SingleBackend(Camera(), Device(True), VacuumView(vacuum), service)
    root = tk.Tk()
    root.geometry('1920x1043+0+0')
    workbench = ContinuousWorkbench(root, backend, planner, service, vacuum, c, model, Extrinsics.load(c['camera_extrinsics']), auto_start=False)
    vacuum.connect('/fake')
    until(lambda: vacuum.lift.status is not None and 1 in vacuum.observer.binary)
    return workbench, board, vacuum


def own_process(test):
    """Run a test that opens the window in its own process, as in the field (one window per process).

    libtk / libX11 of this system corrupt the heap now and then when one process opens a second workbench window
    (gdb: free() under XSync / _XReply in Tk_MeasureChars; the same crash without the lift code). One window per
    process: 240 of 240 started and ran (2026-12-16)."""
    @functools.wraps(test)
    def run(*args, **kwargs):
        if os.environ.get('LIFT_UI_TEST_CHILD') == test.__name__:
            return test(*args, **kwargs)
        done = subprocess.run([sys.executable, '-m', 'pytest', '-q', f'{__file__}::{test.__name__}'], cwd=ROOT, capture_output=True,
                              text=True, timeout=180, env=dict(os.environ, LIFT_UI_TEST_CHILD=test.__name__))
        assert done.returncode == 0, done.stdout[-4000:] + done.stderr[-2000:]
    return run


@pytest.fixture
def bench(tmp_path):
    made = []

    def make(calibrated=True, **options):
        made.append(build(tmp_path, calibrated, **options))
        return made[-1]
    yield make
    for workbench, board, vacuum in made:
        root = workbench.root
        board.stop.set()
        vacuum.stop_event.set()
        vacuum.thread.join(1.)
        workbench._closed = True
        workbench.manager.lift.unknown = workbench.manager.lift.status = workbench.manager.cycle = workbench.manager.journal = None
        workbench.manager.close()
        workbench.backend.close()
        if workbench.lift_panel.window is not None:
            workbench.lift_panel.window.destroy()
        for ident in root.tk.call('after', 'info'):
            root.after_cancel(ident)
        root.destroy()
    made.clear()
    gc.collect()


def drain(workbench, condition, timeout=5.):
    end = time.monotonic() + timeout
    workbench.update_task()
    while time.monotonic() < end and not condition():
        workbench.update_task()
        workbench.root.update()
        time.sleep(.02)
        assert getattr(workbench, '_task_refresh_error', None) is None, workbench._task_refresh_error
    return condition()


def observation(manager):
    """An observation as far as the lift is concerned, frozen now."""
    state, evidence, waiting = manager.lift_for_frame(time.monotonic_ns())
    assert waiting is None, waiting
    return SimpleNamespace(lift_state=state, lift_evidence=evidence)


@own_process
def test_window_moves_after_one_confirmation_and_only_then(bench, monkeypatch):
    ui, board, vacuum = bench()
    asked = []
    monkeypatch.setattr('tkinter.messagebox.askokcancel', lambda title, text, **k: asked.append(text) or len(asked) > 1)
    ui.lift_panel.open()
    assert drain(ui, lambda: '就绪 250 mm' in ui.device_summary.get())
    assert '整体 300 mm' in ui.lift_panel.status.get() and not board.sent(0x81)
    ui.lift_panel.entry.set('12')
    ui.lift_panel.move_button.invoke()
    assert drain(ui, lambda: '30–835' in ui.notice.get()) and asked == []
    ui.lift_panel.entry.set('350')
    ui.lift_panel.move_button.invoke()
    assert len(asked) == 1 and '250 mm' in asked[0] and '350 mm' in asked[0] and not board.sent(0x81)
    ui.lift_panel.move_button.invoke()
    assert drain(ui, lambda: (ui.manager.lift.last_outcome or {}).get('outcome') == 'ARRIVED')
    assert drain(ui, lambda: '升降到位：350 mm' in ui.lift_panel.status.get() and not ui.manager.busy)
    assert len(board.sent(0x81)) == 1
    assert list((Path(ui.config_single['record_root']) / 'lift').glob('*-move/events.jsonl'))


@own_process
def test_uncalibrated_lift_blocks_planning_by_name_but_moves_and_calibrates(bench, monkeypatch, tmp_path):
    ui, board, vacuum = bench(calibrated=False)
    monkeypatch.setattr('tkinter.messagebox.askokcancel', lambda *a, **k: True)
    state, evidence, waiting = ui.manager.lift_for_frame(time.monotonic_ns())
    assert state is None and '还没标定' in waiting
    assert drain(ui, lambda: '升降高度未标定（“剪叉升降…”）' in ui.execute_blockers)
    ui.lift_panel.open()
    ui.lift_panel.entry.set('300')
    ui.lift_panel.move_button.invoke()
    assert drain(ui, lambda: (ui.manager.lift.last_outcome or {}).get('outcome') == 'ARRIVED' and not ui.manager.busy)
    ui.lift_panel.measured.set('352')
    ui.lift_panel.calibrate(False)
    saved = json.loads((tmp_path / 'calibration.json').read_text(encoding='utf-8'))
    assert saved['points'][0]['reading_m'] == .3 and saved['points'][0]['overall_height_m'] == .352
    assert ui.restart_required


@own_process
def test_height_is_frozen_with_the_observation_and_checked_before_execution(bench):
    ui, board, vacuum = bench()
    m = ui.manager
    lift = m.lift
    until(lambda: m.lift_for_frame(time.monotonic_ns())[2] is None)
    m.observation = observation(m)
    assert m.observation.lift_state['h_m'] == pytest.approx(-.046, abs=1e-6)
    log = []
    m.journal = lambda **e: log.append(e)
    m._lift_gate()
    assert log[-1]['kind'] == 'lift_gate' and m.lift_height_changed(m.observation) is None
    board.height = 252.   # inside the reading noise: the same settled height
    time.sleep(.7)
    m._lift_gate()
    board.height = 258.   # somebody moved it by hand
    until(lambda: lift.settled_mm == 258)
    with pytest.raises(ValueError, match='LIFT_HEIGHT_CHANGED_REPLAN'):
        m._lift_gate()
    assert '重新观测' in m.lift_height_changed(m.observation)
    m.observation = SimpleNamespace(lift_state=None)
    with pytest.raises(ValueError, match='LIFT_HEIGHT_NOT_IN_THE_OBSERVATION'):
        m._lift_gate()
    until(lambda: m.lift_for_frame(time.monotonic_ns())[2] is None)
    m.observation = observation(m)
    board.answer = False
    time.sleep(.6)
    with pytest.raises(L.LiftNotReady, match='LIFT_STATUS_STALE'):
        m._lift_gate()
    board.answer, board.state = True, 7
    with pytest.raises(L.LiftNotReady, match='LIFT_NOT_READY'):
        m._lift_gate()


@own_process
def test_a_refused_lift_reading_keeps_the_plan_and_a_changed_height_does_not(bench, monkeypatch):
    ui, board, vacuum = bench()
    m = ui.manager
    started = []
    m.cycle = SimpleNamespace(state='PLAN_READY', active=False, start=lambda: started.append(1))
    m.plan = dict(segments=[])
    m.config.pop('execution_lock')
    m.journal = SimpleNamespace(error=None, thread=SimpleNamespace(is_alive=lambda: True))
    m.observation = SimpleNamespace(generation=m.backend.observation_generation)
    monkeypatch.setattr('unloading_sim.workbench.single_carton.runtime.flush_task_records', lambda manager: None)
    monkeypatch.setattr('unloading_sim.workbench.single_carton.runtime.pre_execute_visual_recheck', lambda c: dict(enabled=False))
    monkeypatch.setattr(m, 'journal', type('J', (), dict(error=None, thread=m.journal.thread, __call__=lambda self, **k: None))())
    m.planner.binding = lambda: {}
    rejected = []
    monkeypatch.setattr(m, 'reject', lambda e: rejected.append(str(e)))
    monkeypatch.setattr(m, '_lift_gate', lambda: (_ for _ in ()).throw(L.LiftNotReady('LIFT_STATUS_STALE')))
    with pytest.raises(L.LiftNotReady):
        m.execute()
    assert not rejected and not started and not m.busy
    monkeypatch.setattr(m, '_lift_gate', lambda: (_ for _ in ()).throw(ValueError('LIFT_HEIGHT_CHANGED_REPLAN')))
    with pytest.raises(ValueError):
        m.execute()
    assert rejected and not started and not m.busy


@own_process
def test_nothing_else_starts_while_it_moves_and_every_stop_reaches_it(bench):
    ui, board, vacuum = bench(speed=40.)
    m = ui.manager
    worker = threading.Thread(target=lambda: m.lift.move(700))
    worker.start()
    until(lambda: m.lift.status.moving)
    assert m.active and m.standing_pause_reason() and m.lift_for_frame(time.monotonic_ns())[2]
    with pytest.raises(ValueError):
        m._enter()
    with pytest.raises(ValueError):
        m.backend.command('vacuum', 'disconnect')
    assert any('升降' in text for text in m.close_hazards())
    assert drain(ui, lambda: any('升降' in b for b in ui.execute_blockers))
    m.stop()
    worker.join(4.)
    assert not worker.is_alive() and m.lift.last_outcome['outcome'] == 'STOPPED' and board.sent(0x82)
    assert board.height < 500 and m.standing is None and m.observation is None


@own_process
def test_unknown_motion_blocks_tasks_and_is_shown(bench):
    ui, board, vacuum = bench()
    m = ui.manager
    with m.lift.changed:
        board.answer = False
        m.lift._set_unknown('test')
    with pytest.raises(ValueError, match='LIFT_NOT_STANDING'):
        m._enter()
    assert not m.busy
    assert drain(ui, lambda: '升降可能仍在运动' in ui.device_summary.get() or '可能仍在运动' in ui.device_summary.get())
    with pytest.raises(ValueError, match='升降可能仍在运动'):
        m.close()
    board.answer = True
    until(lambda: m.lift.unknown is None)
    m.closing.clear()


def test_the_freeze_gate_waits_for_the_lift_and_carries_its_height(monkeypatch):
    from unloading_sim.workbench.single_carton import perception
    from test_single_carton_standing_observation import gate_case
    gate, clock = gate_case(cutoff_s=10.)
    monkeypatch.setattr(perception, 'monotonic_ns', lambda: int(clock() * 1e9))
    answer = [(None, None, '等待升降停稳：升降运动中')]
    type(gate.backend).lift_for_frame = lambda self, ns: answer[0]
    diagnostics = []
    for _ in range(80):
        assert gate.poll(clock) is None
        diagnostics.append(json.dumps(gate.diagnostic if hasattr(gate, 'diagnostic') else {}, ensure_ascii=False, default=str))
    state = dict(h_m=.1, reading_m=.4)
    answer[0] = (state, dict(window_samples=[]), None)
    found = None
    while found is None and clock() < 14:
        found = gate.poll(clock)
    assert found.lift_state == state and found.metadata()['lift_state'] == state
    from dataclasses import replace
    assert replace(found, q_start=tuple(np.zeros(6))).lift_state == state   # the next carton of a batch keeps it
    assert 'lift_state' not in replace(found, lift_state=None).metadata()


@own_process
def test_an_observation_built_across_a_lift_move_is_not_installed(bench):
    ui, board, vacuum = bench()
    m = ui.manager
    until(lambda: m.lift_for_frame(time.monotonic_ns())[2] is None)
    seen = observation(m)
    seen.generation = m.backend.observation_generation
    board.height = 256.
    until(lambda: m.lift.settled_mm == 256)
    assert m.standing_pause_reason() is None
    assert m.install_standing(SimpleNamespace(observation=seen)) is False and m.standing is None
    m.standing = SimpleNamespace(observation=seen)
    m.observation = seen
    with pytest.raises(ValueError, match='LIFT_HEIGHT_CHANGED'):
        m._bind_standing()


@own_process
def test_swept_check_uses_the_live_joints(bench):
    ui, board, vacuum = bench()
    m = ui.manager
    assert m.lift.height.sweep_check(250, 350, m)['status'] == 'NOT_RUN'
    m.service.snapshot = lambda: dict(source='LIVE', q=[0.] * 6, received_s=time.monotonic())
    centre = np.array([0., 0., 5.])
    n = np.vstack([np.eye(3), -np.eye(3)])
    solid = dict(equations=np.column_stack([n, -(n @ centre) - .05]), lower=centre - .05, upper=centre + .05)
    m.self_filter = SimpleNamespace(world_solids=lambda q: [solid])
    assert m.lift.height.sweep_check(250, 350, m)['status'] == 'CLEAR'
    monkey = H.swept_hit
    H.swept_hit = lambda *a, **k: dict(part='横带')
    try:
        outcome = m.lift.move(350)
    finally:
        H.swept_hit = monkey
    assert outcome['outcome'] == 'REFUSED' and '横带' in outcome['text'] and not board.sent(0x81)


@own_process
def test_without_lift_control_the_window_and_the_gates_are_absent(tmp_path):
    from test_single_carton_ui_field_20261126 import ui as fixture
    generator = getattr(fixture, '__wrapped__', None) or getattr(fixture, '_get_wrapped_function', lambda: None)()
    if generator is None:
        pytest.skip('fixture not callable here')
    run = generator(tmp_path)
    ui = next(run)
    try:
        assert ui.manager.lift is None and ui.lift_panel is None and '升降' not in ui.device_summary.get()
        assert ui.manager.lift_for_frame(1) == (None, None, None) and ui.manager._lift_gate() is None
    finally:
        next(run, None)
