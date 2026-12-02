"""Task P1-3 (2026-12-02): more detections than the target limit.

The detections are never truncated (with the debug near-target deletion on, a
neighbour not taken as a carton would become ordinary point-cloud obstacle
that is deleted near the target); the limit is the configuration item
detector.max_targets; the error names the count, the limit and the item; this
one error does not stop the continuous vision. Fakes only, no model is loaded.
"""
import threading
from dataclasses import replace

import pytest

from unloading_sim.workbench.contracts import DetectionResult
from unloading_sim.workbench.single_carton import config as C
from unloading_sim.workbench.single_carton.hf_detector_core import MAX_TARGETS, too_many_targets_message
from unloading_sim.workbench.single_carton.live import LiveVision
from unloading_sim.workbench.single_carton.perception import detection_result
from test_single_carton_live import exposure, until, Model


def boxes(n):
    return [dict(label='carton', score=.5, bbox_xyxy=[i, 0., i + 5., 5.]) for i in range(n)]


def test_default_limit_rejects_21_with_count_limit_and_item():
    assert MAX_TARGETS == 20
    with pytest.raises(ValueError) as error:
        detection_result(exposure(1), boxes(21))
    text = str(error.value)
    assert text.startswith('TOO_MANY_TARGETS_FOR_SINGLE_CARTON_OBSERVATION')
    assert '检测到 21 个' in text and '上限 20 个' in text and 'detector.max_targets' in text and '不截断' in text
    assert len(detection_result(exposure(1), boxes(20)).detections) == 20


def test_configured_limit_24_accepts_21_untruncated():
    result = detection_result(exposure(1), boxes(21), max_targets=24)
    assert len(result.detections) == 21
    with pytest.raises(ValueError, match='检测到 25 个'):
        detection_result(exposure(1), boxes(25), max_targets=24)


def test_message_helper():
    assert '检测到 30 个' in too_many_targets_message(30, 24) and '上限 24 个' in too_many_targets_message(30, 24)


def test_config_bounds_and_basis():
    assert C.max_targets_issues({}) == []
    assert C.max_targets_issues(dict(max_targets=20)) == []
    assert C.max_targets_issues(dict(max_targets=24, max_targets_basis='user 2026-12-02'))  == []
    assert C.max_targets_issues(dict(max_targets=24))                                        # basis required
    for bad in (0, C.MAX_TARGETS_LIMIT + 1, 2.5, '24', True):
        assert C.max_targets_issues(dict(max_targets=bad, max_targets_basis='x')), bad
    assert C.max_targets(dict(detector=dict(max_targets=24, max_targets_basis='x'))) == 24
    assert C.max_targets(dict(detector={})) == 20


class Crowded(Model):
    """Frame 1 has 21 detections, every other frame one."""
    def detect_boxes(self, f):
        self.seen.append(f.rgb_number)
        n = 21 if f.rgb_number == 1 else 1
        return detection_result(f, boxes(n))


def test_too_many_targets_does_not_stop_continuous_vision():
    model = Crowded(); v = LiveVision({}, factory=lambda **_: model); v.start()
    try:
        v.offer(exposure(1), None, 0)
        until(lambda: model.seen == [1] and v.current is None)
        assert v.error == ''                                     # not stopped: no retry() needed
        assert '检测到 21 个' in v.status and '检测到 21 个' in v.stage_status['detection']
        v.offer(exposure(2), None, 0)
        until(lambda: v.completed >= 1)
        assert model.seen == [1, 2] and v.error == '' and 'segmentation' in v.snapshot()[0]
    finally:
        v.close()


def test_frozen_frame_with_too_many_targets_fails_that_observation_with_the_reason():
    model = Crowded(); v = LiveVision({}, factory=lambda **_: model); v.start()
    try:
        with pytest.raises(ValueError, match='检测到 21 个'):
            v.infer_frozen(exposure(1), 0)
        assert v.error == ''
        assert v.infer_frozen(exposure(3), 0).observation_id == 'frame-3'
    finally:
        v.close()


def test_other_errors_still_stop_until_retry():
    class Broken(Model):
        def detect_boxes(self, f):
            raise RuntimeError('REMOTE_DETECTOR_CONNECTION_LOST')
    v = LiveVision({}, factory=lambda **_: Broken()); v.start()
    try:
        v.offer(exposure(1), None, 0)
        until(lambda: bool(v.error))
        assert 'CONNECTION_LOST' in v.error
    finally:
        v.close()


def test_local_and_remote_detectors_take_the_configured_limit(monkeypatch):
    from unloading_sim.workbench.single_carton import perception, remote_detector
    import inspect
    assert 'max_targets' in inspect.signature(perception.HuggingFaceGroundingSAM.__init__).parameters
    assert 'max_targets' in inspect.signature(remote_detector.RemoteGroundingSAM.__init__).parameters
    from unloading_sim.workbench.single_carton.hf_detector_core import GroundingSamCore
    assert 'max_targets' in inspect.signature(GroundingSamCore.__init__).parameters


def test_continuous_job_ends_observation_failed_with_the_reason(tmp_path):
    from unloading_sim.workbench.continuous import job as J
    from test_continuous_job import FakeManager, frame, config, run

    class Crowd(FakeManager):
        def observe(self):
            self.observed += 1
            raise ValueError(too_many_targets_message(21, 20))
    m = Crowd([frame(0)])
    status = run(J.ContinuousJob(m, config(tmp_path)))
    assert status['end']['reason'] == 'OBSERVATION_FAILED' and '检测到 21 个' in status['end']['detail']
    assert m.executed == 0
