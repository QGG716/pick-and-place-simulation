"""User requests 2026-11-30: vacuum reset button after a stopped task, and the
temporary 6 mm camera field correction ("接近段需多运动6mm"). Fake serial port only."""
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.coordinates import Extrinsics, apply_field_correction, field_correction_issues
from unloading_sim.workbench.single_carton.runtime import TaskManager
from unloading_sim.workbench.single_carton.vacuum import VacuumOwner, valve_frame
from test_single_carton_vacuum_bench import CONFIG, Port, Board


def stopped_task(board_grip_kpa=-3.):
    port = Port(); owner = VacuumOwner(CONFIG, open_port=lambda p: port); owner.connect('/fake')
    board = Board(owner, port, grip_kpa=board_grip_kpa); time.sleep(.1)
    owner.claim('task-1', lambda **e: None, lambda r: None); owner.establish('task-1')
    owner.inhibit(); owner.unclaim()                         # what Cycle.stop + FAILED leaves behind
    assert owner.holding and owner.task_id == 'task-1' and owner.inhibited
    m = TaskManager.__new__(TaskManager)
    m.vacuum = owner; m.config = dict(vacuum=CONFIG); m.busy = False; m.lock = threading.Lock()
    m.cycle = SimpleNamespace(state='FAILED', active=False, task_id='task-1')
    events = []; m.journal = SimpleNamespace(error=None); m._reset_record = lambda **e: events.append(e)
    return m, owner, port, board, events


def close(owner, board):
    board.stop.set()
    if owner.holding or owner.task_id: owner.unclaim(released=True)
    owner.disconnect()


def test_vacuum_reset_releases_and_clears_latch_after_gate():
    m, owner, port, board, events = stopped_task()
    try:
        with pytest.raises(RuntimeError, match='VACUUM_TASK_OR_HELD_LOAD'): owner.disconnect()
        assert m.vacuum_reset_blockers() == []
        result = m.vacuum_reset()
        assert result['outcome'] == 'RELEASE_CONFIRMED' and not owner.holding and owner.task_id is None
        assert port.writes[-1] == valve_frame(0x13) and not m.busy
        assert [e['kind'] for e in events] == ['vacuum_reset_start', 'vacuum_reset_result']
        assert events[0]['robot_motion'] == 'NONE' and events[0]['operator_click'] is True
        assert m.vacuum_reset_blockers()          # nothing left to reset
    finally:
        close(owner, board)


def test_vacuum_reset_not_confirmed_keeps_latch():
    m, owner, port, board, events = stopped_task()
    board.release_kpa = -50.                      # the board never vents: the release gate times out
    try:
        result = m.vacuum_reset()
        assert result['outcome'] == 'RELEASE_PRESSURE_TIMEOUT' and owner.holding and owner.inhibited
        assert events[-1]['holding'] is True
    finally:
        close(owner, board)


def test_vacuum_reset_refused_while_running_or_not_held():
    m, owner, port, board, events = stopped_task()
    try:
        m.cycle.state = 'CONTACT'; m.cycle.active = True
        assert any('运动' in b or '停止已确认' in b for b in m.vacuum_reset_blockers())
        with pytest.raises(ValueError, match='不能真空复位'): m.vacuum_reset()
        assert port.writes == [valve_frame(0x12)]
    finally:
        close(owner, board)


def calibration():
    T = np.eye(4); T[:3, :3] = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]  # optical z = link_1 +Y (horizontal)
    T[:3, 3] = [0., .1, .3]
    T.setflags(write=False)
    return Extrinsics('link_1', 'camera_optical', T, 'S', 'U', 'sha', dict(status='S'), 'MISSING')


def test_field_correction_moves_points_along_horizontal_heading():
    e = calibration()
    fixed = apply_field_correction(e, dict(mode='SHIFT_ALONG_HORIZONTAL_HEADING', distance_m=.006, basis='test'))
    np.testing.assert_allclose(fixed.matrix[:3, 3] - e.matrix[:3, 3], [0, .006, 0], atol=1e-12)
    np.testing.assert_allclose(fixed.matrix[:3, :3], e.matrix[:3, :3])
    point_camera = np.array([0, 0, 1., 1])          # 1 m in front of the camera
    moved = fixed.matrix @ point_camera - e.matrix @ point_camera
    np.testing.assert_allclose(moved[:3], [0, .006, 0], atol=1e-12)   # 6 mm farther along the view heading
    assert fixed.sha256 == e.sha256 and fixed.raw['field_correction']['original_matrix'] == e.matrix.tolist()
    assert '现场临时修正' in fixed.label and '+6.0 mm' in fixed.label
    assert apply_field_correction(e, None) is e and apply_field_correction(e, dict(mode='DISABLED')) is e


def test_field_correction_validation():
    assert field_correction_issues(None) == []
    assert field_correction_issues(dict(mode='SHIFT_ALONG_HORIZONTAL_HEADING', distance_m=.006, basis='x')) == []
    assert field_correction_issues(dict(mode='SHIFT_ALONG_HORIZONTAL_HEADING', distance_m=.03, basis='x'))
    assert field_correction_issues(dict(mode='SHIFT_ALONG_HORIZONTAL_HEADING', distance_m=.006))
    assert field_correction_issues(dict(mode='OTHER'))
    with pytest.raises(ValueError, match='INVALID'):
        apply_field_correction(calibration(), dict(mode='SHIFT_ALONG_HORIZONTAL_HEADING', distance_m=.05, basis='x'))


def test_field_correction_vertical_component_20261201():
    """User report 2026-12-01 "吸具没有完全对准箱面，偏向-Z方向": optional vertical_m along link_1 +Z."""
    R = np.array([[0., 0., -1.], [1., 0., 0.], [0., -1., 0.]])           # optical axis -X (horizontal), image down -Z
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = [.1, .2, .3]
    e = Extrinsics(parent_frame='link_1', child_frame='camera', matrix=M, raw={}, status='TEST', source_sha256='0'*64, path=None) \
        if 'path' in Extrinsics.__dataclass_fields__ else None
    if e is None:
        import dataclasses
        fields = {f.name: None for f in dataclasses.fields(Extrinsics)}
        fields.update(parent_frame='link_1', matrix=M, raw={})
        e = Extrinsics(**fields)
    out = apply_field_correction(e, dict(mode='SHIFT_ALONG_HORIZONTAL_HEADING', distance_m=.01, vertical_m=.005, basis='test'))
    assert np.allclose(np.asarray(out.matrix)[:3, 3], [.1 - .01, .2, .3 + .005])
    assert out.raw['field_correction']['vertical_m'] == .005
    assert field_correction_issues(dict(mode='SHIFT_ALONG_HORIZONTAL_HEADING', distance_m=.01, vertical_m=.07, basis='b'))
    assert not field_correction_issues(dict(mode='SHIFT_ALONG_HORIZONTAL_HEADING', distance_m=.01, vertical_m=.042, basis='b'))
    assert not field_correction_issues(dict(mode='SHIFT_ALONG_HORIZONTAL_HEADING', distance_m=.01, vertical_m=-.004, basis='b'))
