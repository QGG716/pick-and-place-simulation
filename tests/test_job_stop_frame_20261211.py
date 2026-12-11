"""User request 2026-12-11 "把作业停下的原因，做到三维查看器里" (job 4d2f25f8 ended NO_ELIGIBLE_TARGET; the frame of that
round was only in memory).

A job that ends at a round's observation, before that round has a task record, writes the frame as a record
(``stop_frame`` in the round, event ``stop_frame_recorded``); record only, never a decision. The viewer's words
(``tools/viewer_job_stop.py``) read the job record. Fakes only; physical acceptance NOT_RUN.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from unloading_sim.workbench.continuous import job as J
from test_continuous_job import FakeManager, box, config, events, front_face, run

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))


def pressed_frame():
    """A measured lower carton under an unseen upper face: nothing may be taken first."""
    return [box(0, (-0.5, 0.0, 0.05))], [front_face(1, (-0.425, 0.0, 0.15))], 2


class Standing(FakeManager):
    def __init__(self, frames, fail=False, **kw):
        super().__init__(frames, **kw)
        self.written = []; self.fail = fail

    def observe(self):
        super().observe()
        camera = np.eye(4); camera[2, 3] = .4
        self.observation.world_camera = camera.tolist()
        self.standing = SimpleNamespace(observation=self.observation)

    def write_standing_diagnostic(self, standing, reason, error=None, state='STANDING_OBSERVATION_NOT_PLANNABLE'):
        if self.fail:
            raise OSError('disk full')
        self.written.append((standing, reason, state))
        return 'stop-task'


def test_a_job_ending_at_an_observation_writes_that_frame(tmp_path):
    m = Standing([pressed_frame()])
    job = J.ContinuousJob(m, config(tmp_path))
    status = run(job)
    assert status['end']['reason'] == 'NO_ELIGIBLE_TARGET' and m.executed == 0
    (standing, reason, state), = m.written
    assert standing.observation.frame.observation_id == 'obs-1'
    assert reason == 'JOB_ENDED_NO_ELIGIBLE_TARGET' and state == 'JOB_STOP_FRAME'
    record = json.loads((job.folder/'job.json').read_text())
    stop = record['rounds'][-1]['stop_frame']
    assert stop['status'] == 'WRITTEN' and stop['task_id'] == 'stop-task' and stop['observation_id'] == 'obs-1'
    assert stop['source'] == 'STANDING_OBSERVATION_WRITTEN_AT_JOB_END' and stop['reason'] == 'NO_ELIGIBLE_TARGET'
    kinds = [e['kind'] for e in events(job)]
    assert kinds[-2:] == ['stop_frame_recorded', 'job_ended']


def test_an_operator_observation_points_at_its_own_task_record(tmp_path):
    class Operator(FakeManager):
        def observe(self):
            super().observe()
            camera = np.eye(4); camera[2, 3] = .4
            self.observation.world_camera = camera.tolist()
            self.task_id = 'observe-task'; (tmp_path/'observe-task').mkdir(exist_ok=True)
        config = dict(record_root=str(tmp_path))
    m = Operator([pressed_frame()])
    status = run(J.ContinuousJob(m, config(tmp_path)))
    stop = status['rounds'][-1]['stop_frame']
    assert status['end']['reason'] == 'NO_ELIGIBLE_TARGET'
    assert stop['status'] == 'WRITTEN' and stop['task_id'] == 'observe-task' and stop['source'] == 'OBSERVATION_TASK_RECORD'


def test_a_write_failure_is_recorded_and_the_job_still_ends_for_its_own_reason(tmp_path):
    m = Standing([pressed_frame()], fail=True)
    status = run(J.ContinuousJob(m, config(tmp_path)))
    stop = status['rounds'][-1]['stop_frame']
    assert status['end']['reason'] == 'NO_ELIGIBLE_TARGET'
    assert stop['status'] == 'NOT_WRITTEN' and 'disk full' in stop['why']


def test_a_round_with_its_own_task_record_writes_nothing_more(tmp_path):
    m = Standing([([box(0, (-0.5, 0.0, 0.05))], [], 1)], plan_fail={1})
    job = J.ContinuousJob(m, config(tmp_path))
    status = run(job)
    assert status['end']['reason'] == 'NO_COMPLETE_PLAN' and m.written == []
    assert 'stop_frame' not in status['rounds'][-1]
    assert 'stop_frame_recorded' not in [e['kind'] for e in events(job)]


def test_the_standing_diagnostic_writes_the_frame_and_returns_its_task_id(tmp_path):
    from unloading_sim.workbench.single_carton.runtime import TaskManager
    from unloading_sim.workbench.single_carton.standing import RecordBuffer
    records = RecordBuffer(); records.json('geometry.json', dict(boxes=[], rejected=[]))
    frame = SimpleNamespace(rgb=np.zeros((4, 4, 3), np.uint8), depth=np.zeros((4, 4), np.uint16))
    standing = SimpleNamespace(observation=SimpleNamespace(frame=frame, metadata=lambda: dict(observation_id='o')),
                               records=records, phase='TARGET_READY')
    owner = SimpleNamespace(config=dict(record_root=str(tmp_path)))
    task = TaskManager.write_standing_diagnostic(owner, standing, 'JOB_ENDED_NO_ELIGIBLE_TARGET', state='JOB_STOP_FRAME')
    folder = tmp_path/task
    assert {p.name for p in folder.iterdir()} == {'observation.json', 'observation.npz', 'geometry.json', 'result.json'}
    result = json.loads((folder/'result.json').read_text())
    assert result['state'] == 'JOB_STOP_FRAME' and result['physical_result'] == 'NOT_RUN'
    # the default state is unchanged
    task = TaskManager.write_standing_diagnostic(owner, standing, 'FAILED')
    assert json.loads((tmp_path/task/'result.json').read_text())['state'] == 'STANDING_OBSERVATION_NOT_PLANNABLE'


def test_the_viewer_words_name_the_pressed_and_unseen_cartons(tmp_path):
    import viewer_job_stop as JS
    jobs = tmp_path/'jobs'/'job-a'; jobs.mkdir(parents=True)
    rnd = dict(round=4, batch=2, batch_position=1, observation_id='o4', unresolved=[
        dict(detection_index=0, reason='HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD'),
        dict(detection_index=1, reason='HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD')],
        target_order=dict(order=[], skipped=[dict(detection_index=2, reason='CARTON_RESTING_ON_TOP', above=[0, 1])]))
    done = dict(round=1, batch=1, batch_position=1, task_id='head', target='o1-carton-3', cycle_state='COMPLETE', grip_failed=False,
                target_detection_index=3)
    (jobs/'job.json').write_text(json.dumps(dict(state='ENDED', rounds=[done, rnd], end=dict(
        reason='NO_ELIGIBLE_TARGET', label='可测箱都被上方箱子压住，不能先抓', utc_ns=1)), ensure_ascii=False))
    (jobs/'events.jsonl').write_text(json.dumps(dict(kind='job_started', host_utc_ns=1)) + '\n')
    entry, = JS.job_entries(tmp_path)
    text = '\n'.join(entry['summary']['lines'])
    assert '0 号、1 号：看不全' in text and '2 号：能测全，但上面压着 0 号、1 号' in text and '没写盘' in text
    assert entry['summary']['carried'] == 1 and entry['summary']['stop_round'] == 4
    assert JS.fallback_frame(entry['job']['rounds'], rnd) == ('head', ['o1-carton-3'])
    rows = JS.rows_without_frame(rnd)
    assert [(r[0], r[2]) for r in rows] == [(0, 'UNSEEN'), (1, 'UNSEEN'), (2, 'SKIPPED')]
