"""standing_observation.start_rebind (user decision 2026-12-07 "观测起点不要做那么严格的要求 ... 重点不是回到观测点，
重点是尽快开展下一轮观测和规划").

Fake devices only: no SDK, serial, camera, motion or valve command.
"""
import json
import time
from types import SimpleNamespace
import numpy as np
import pytest
from unloading_sim.workbench.single_carton.config import load, issues, observation_mode
from test_single_carton_standing_observation import standing_manager, STANDING, EXAMPLE

REBIND = dict(mode='LIVE_JOINTS_AT_BIND', max_drift_deg=.5, basis='User decision 2026-12-07 (test)')


def with_rebind(manager, rebind=REBIND):
    manager.config = dict(manager.config, standing_observation=dict(manager.config['standing_observation'], start_rebind=dict(rebind)))
    manager.standing_observer.settings = observation_mode(manager.config)
    manager.model = SimpleNamespace(tcp=lambda q: np.eye(4))
    return manager


def test_start_rebind_is_explicit_and_validated():
    c = dict(load(EXAMPLE, code_defaults=False), **STANDING)
    assert 'start_rebind' not in observation_mode(c)                       # absent = unchanged
    good = dict(c, standing_observation=dict(c['standing_observation'], start_rebind=REBIND))
    assert observation_mode(good)['start_rebind'] == REBIND and observation_mode(good)['joint_drift_deg'] == .02
    for bad in (dict(REBIND, mode='LIVE'), dict(REBIND, max_drift_deg=.02), dict(REBIND, max_drift_deg=.6),
                dict(REBIND, max_drift_deg='0.5'), dict(REBIND, basis=' '), 'LIVE_JOINTS_AT_BIND'):
        cfg = dict(c, standing_observation=dict(c['standing_observation'], start_rebind=bad))
        with pytest.raises(ValueError, match='STANDING_OBSERVATION_START_REBIND_INVALID'):
            observation_mode(cfg)
        assert [e for e in issues(cfg) if e.startswith('observation_mode')]


def test_rebind_plans_from_the_live_joints_and_keeps_the_frame(monkeypatch, tmp_path):
    manager, obs, _ = standing_manager(monkeypatch, tmp_path, q_offset_deg=.08)
    try:
        with_rebind(manager)
        manager.standing_observer._build(obs, forced=False)
        s = manager._bind_standing()
        manager.evidence_flush(); manager.journal.flush()
        live = np.deg2rad([.08] + [0] * 5)
        np.testing.assert_allclose(s.observation.q_start, live)
        assert manager.observation is s.observation and manager.standing is None
        # the exposure stays the frame's: q_capture, camera pose, frame and generation unchanged
        assert s.observation.q_capture == obs.q_capture and s.observation.world_camera == obs.world_camera
        assert s.observation.frame is obs.frame and s.observation.generation == obs.generation
        saved = json.loads((manager.folder/'observation.json').read_text())
        np.testing.assert_allclose(saved['q_start'], live)
        events = [json.loads(line) for line in (manager.folder/'events.jsonl').read_text().splitlines()]
        bound = [e for e in events if e.get('kind') == 'standing_observation'][0]
        assert bound['start_rebind']['mode'] == 'LIVE_JOINTS_AT_BIND' and abs(bound['start_rebind']['offset_deg'] - .08) < 1e-9
        np.testing.assert_allclose(bound['start_rebind']['q_start_frame'], obs.q_start)
        assert bound['start_rebind']['camera_pose'] == 'UNCHANGED_FRAME_Q_CAPTURE_AND_WORLD_CAMERA'
    finally:
        manager.closing.set()


def test_within_the_stationary_range_nothing_is_rebound(monkeypatch, tmp_path):
    manager, obs, _ = standing_manager(monkeypatch, tmp_path, q_offset_deg=.01)
    try:
        with_rebind(manager)
        manager.standing_observer._build(obs, forced=False)
        s = manager._bind_standing()
        assert s.observation is obs                                          # unchanged object, unchanged q_start
    finally:
        manager.closing.set()


def test_rebind_beyond_its_limit_still_refuses(monkeypatch, tmp_path):
    manager, obs, _ = standing_manager(monkeypatch, tmp_path, q_offset_deg=.6)
    try:
        with_rebind(manager)
        manager.standing_observer._build(obs, forced=False)
        with pytest.raises(ValueError, match='STANDING_OBSERVATION_ROBOT_MOVED'):
            manager._bind_standing()
        assert manager.standing is None and manager.folder is None
    finally:
        manager.closing.set()


def test_the_observer_keeps_the_frame_within_the_rebind_limit(monkeypatch, tmp_path):
    manager, obs, _ = standing_manager(monkeypatch, tmp_path, q_offset_deg=.08)
    try:
        with_rebind(manager)
        manager.standing_observer._build(obs, forced=False)
        assert manager.standing_observer._needs_refresh(time.monotonic()) is None
        assert manager.standing is not None and manager.observation is obs
    finally:
        manager.closing.set()


def test_the_observer_drops_the_frame_beyond_the_rebind_limit(monkeypatch, tmp_path):
    manager, obs, _ = standing_manager(monkeypatch, tmp_path, q_offset_deg=.6)
    try:
        with_rebind(manager)
        manager.standing_observer._build(obs, forced=False)
        assert manager.standing_observer._needs_refresh(time.monotonic()) == '机械臂已移动'
        assert manager.standing is None
    finally:
        manager.closing.set()
