"""User decisions 2026-12-07 on field job 11d94875 (the right carton was taken twice):

- "吸附失败的箱子下一轮就跳过，继续下一箱" -> continuous_job.grip_failed_target SKIP_REST_OF_JOB;
- "先右后左" -> target_order.middle_tie {prefer: RIGHT, tolerance_m};
- "应该是看一次，把视场中能看全的箱子都规划出来" -> inside a batch a grip failure no longer ends the
  batch: the next carton of the same frame is planned again with the failed one in place.

Both switches are explicit; absent = unchanged. Fakes only; physical acceptance NOT_RUN.
"""
from __future__ import annotations

import json
import subprocess
import sys
import threading
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from unloading_sim.workbench.continuous import job as J
from test_continuous_job import FakeCycle, box as job_box, events
from test_software_gap_20261203 import gate_config
from test_software_gap_round2_20261205 import BatchManager, _box

MLR = dict(mode='TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT', layer_tolerance_m=0.05, basis='B7',
           facing_base_xy=[-1., 0.], facing_basis='D3: facing base -X, left = base -Y')
TIE = dict(prefer='RIGHT', tolerance_m=0.02, basis='user decision 2026-12-07 "先右后左"')
SKIP = dict(mode='SKIP_REST_OF_JOB', basis='user decision 2026-12-07 "吸附失败的箱子下一轮就跳过，继续下一箱"')


def _settings(tmp_path, **job):
    return J.settings(dict(record_root=str(tmp_path), continuous_job=dict(
        receiver_clearing=dict(mode='OPERATOR_CONFIRM_EACH', basis='b'), **job)))


# -- settings ------------------------------------------------------------------------

def test_switches_are_explicit_and_absent_leaves_the_settings_unchanged(tmp_path):
    plain = _settings(tmp_path, target_order=MLR)
    assert 'middle_tie' not in plain['target_order'] and 'grip_failed_target' not in plain
    s = _settings(tmp_path, target_order=dict(MLR, middle_tie=TIE), grip_failed_target=SKIP)
    assert s['target_order']['middle_tie'] == TIE
    assert s['grip_failed_target'] == dict(SKIP, match_tolerance_m=J.DEFAULT_GRIP_FAILED_MATCH_M)


@pytest.mark.parametrize('tie', [dict(TIE, prefer='MIDDLE'), dict(TIE, tolerance_m=0.06), dict(TIE, tolerance_m=-0.01),
                                 dict(TIE, basis=' '), dict(prefer='RIGHT', basis='b'), 'RIGHT'])
def test_middle_tie_is_validated(tmp_path, tie):
    with pytest.raises(ValueError, match='TARGET_ORDER_MIDDLE_TIE_INVALID'):
        _settings(tmp_path, target_order=dict(MLR, middle_tie=tie))


def test_middle_tie_needs_the_middle_left_right_mode(tmp_path):
    with pytest.raises(ValueError, match='TARGET_ORDER_MIDDLE_TIE_INVALID'):
        _settings(tmp_path, target_order=dict(mode='TOP_LAYER_FIRST_CENTRE_OUT', middle_tie=TIE))


@pytest.mark.parametrize('value', [dict(SKIP, mode='RETRY'), dict(SKIP, basis=''), dict(SKIP, match_tolerance_m=0.2),
                                   dict(SKIP, match_tolerance_m=0.005), 'SKIP_REST_OF_JOB'])
def test_grip_failed_target_is_validated(tmp_path, value):
    with pytest.raises(ValueError, match='CONTINUOUS_GRIP_FAILED_TARGET_INVALID'):
        _settings(tmp_path, grip_failed_target=value)


# -- "先右后左": two cartons straddling the middle ----------------------------------------------

def _pair(left_offset, right_offset):
    items = [dict(detection_index=1, side=left_offset), dict(detection_index=2, side=right_offset)]
    return items, (lambda x: x['side'])


def test_field_job_11d94875_offsets_take_the_right_one_first_with_the_tie_rule():
    # Round 1 of 11d94875: right -65.4 mm, left +66.1 mm from the layer middle.
    items, offset = _pair(0.0661, -0.0654)
    assert [x['detection_index'] for x in J.middle_left_right_order(items, offset)] == [2, 1]
    rule = {}
    assert [x['detection_index'] for x in J.middle_left_right_order(items, offset, TIE, record=rule)] == [2, 1]
    assert rule['rule'] == 'MIDDLE_TIE_PREFER_RIGHT' and rule['tied'] == [1, 2] and rule['middle'] == 2


def test_left_nearer_by_a_millimetre_still_goes_after_the_right_one():
    items, offset = _pair(0.0650, -0.0660)
    assert [x['detection_index'] for x in J.middle_left_right_order(items, offset)] == [1, 2]          # unchanged without the switch
    assert [x['detection_index'] for x in J.middle_left_right_order(items, offset, TIE)] == [2, 1]
    assert [x['detection_index'] for x in J.middle_left_right_order(items, offset, dict(TIE, prefer='LEFT'))] == [1, 2]


def test_beyond_the_tolerance_the_nearest_is_the_middle():
    items, offset = _pair(0.040, -0.0605)                       # left nearer by 20.5 mm > 20 mm
    assert [x['detection_index'] for x in J.middle_left_right_order(items, offset, TIE)] == [1, 2]


def test_a_central_carton_stays_the_middle_and_the_order_after_it_is_unchanged():
    items = [dict(detection_index=i, side=s) for i, s in ((0, 0.150), (1, 0.003), (2, -0.148), (3, -0.290))]
    offset = lambda x: x['side']
    assert [x['detection_index'] for x in J.middle_left_right_order(items, offset, TIE)] == [1, 0, 2, 3]


def test_target_order_applies_and_records_the_tie_rule(tmp_path):
    # Left carton (base -Y) measured 2 mm wider: the left one is 1 mm nearer the middle of the span.
    boxes = [job_box(1, (-0.6, -0.067, 0.05), size=(0.15, 0.135, 0.10)), job_box(2, (-0.6, 0.066, 0.05), size=(0.15, 0.133, 0.10))]
    plain = J.target_order(boxes, [], _settings(tmp_path, target_order=MLR)['target_order'])
    assert plain['order'] == [1, 2] and plain['layers'][0]['middle_rule']['rule'] == 'NEAREST_EQUAL_DISTANCE_LEFT'
    tied = J.target_order(boxes, [], _settings(tmp_path, target_order=dict(MLR, middle_tie=TIE))['target_order'])
    assert tied['order'] == [2, 1] and tied['layers'][0]['side'] == {2: 'MIDDLE', 1: 'LEFT'}
    assert tied['layers'][0]['middle_rule']['nearest_detection'] == 1


# -- matching a failed carton in a later frame ------------------------------------------------

def _order(indices, layers=None):
    layers = layers or [list(indices)]
    return dict(order=[i for layer in layers for i in layer], skipped=[], layers=[dict(top_m=0.1 - k * .1, order=list(layer))
                                                                                  for k, layer in enumerate(layers)])


def _failed(centre, **k):
    return dict(dict(round=1, task_id='t1', target_id='carton-old', centre_m=list(centre)), **k)


def test_failed_carton_is_matched_by_its_measured_centre_within_the_tolerance():
    boxes = [job_box(0, (-0.5, 0.0, 0.05)), job_box(1, (-0.5, 0.15, 0.05))]
    order, skipped = J.skip_grip_failed(_order([0, 1]), boxes, [_failed((-0.5, 0.012, 0.05))], 0.05)
    assert order['order'] == [1] and order['layers'][0]['order'] == [1] and order['layers'][0]['grip_failed_skipped'] == [0]
    assert skipped == [dict(detection_index=0, reason='GRIP_FAILED_EARLIER_IN_JOB', distance_m=0.012, failed_round=1,
                            failed_task_id='t1', failed_target_id='carton-old')]
    assert order['skipped'][-1]['reason'] == 'GRIP_FAILED_EARLIER_IN_JOB'
    far, none = J.skip_grip_failed(_order([0, 1]), boxes, [_failed((-0.5, 0.07, 0.05))], 0.05)
    assert far['order'] == [0, 1] and none == []


def test_a_layer_left_without_a_searchable_carton_is_dropped():
    boxes = [job_box(0, (-0.5, 0.0, 0.15)), job_box(1, (-0.5, 0.15, 0.05))]
    order, _ = J.skip_grip_failed(_order([0, 1], layers=[[0], [1]]), boxes, [_failed((-0.5, 0.0, 0.15))], 0.05)
    assert order['order'] == [1] and [layer['order'] for layer in order['layers']] == [[1]]


def test_nothing_changes_without_failed_cartons():
    o = _order([0, 1])
    assert J.skip_grip_failed(o, [], [], 0.05) == (o, [])


# -- the batch loop (scripted manager) --------------------------------------------------------

class GripFailCycle(FakeCycle):
    def __init__(self, grip_failed):
        super().__init__()
        self.grip_failed = grip_failed

    def tick(self):
        super().tick()
        self.release_confirmed = True

    def status(self):
        return dict(super().status(), grip_failed=self.grip_failed, release_confirmed=self.release_confirmed)


class GripFailManager(BatchManager):
    """Each execution's grip fails when its number is in ``fail``; the cycle still completes (record-and-continue)."""

    def __init__(self, frames, fail):
        super().__init__(frames)
        self.fail = set(fail)

    def _arm(self):
        self.cycle = GripFailCycle(self.executed + 1 in self.fail); self.cycle.state = 'PLAN_READY'; self.cycle.transfer_gate = None

    def prepare_plan(self, selected):
        super().prepare_plan(selected)
        self._arm()

    def promote_preplan(self, handle):
        plan = super().promote_preplan(handle)
        self._arm()
        return plan


def _job(tmp_path, m, monkeypatch, **job):
    config = gate_config(tmp_path, clearing=0., batch=dict(mode='SINGLE_VIEW_BATCH', basis='B1-B6', frame_validity_s=300.),
                         target_order=dict(MLR, middle_tie=TIE), **job)
    j = J.ContinuousJob(m, config)
    J.ContinuousJob.POLL_S = 0.002
    starts, checked = [], []
    def start_preplan(queue, head, taken, current_plan, current_task, q_start=None):
        k = len(starts); starts.append(dict(queue=list(queue), taken=[b['id'] for b in taken]))
        target = next(b for b in head['boxes'] if b['detection_index'] == queue[0])
        thread = threading.Thread(target=lambda: None); thread.start(); thread.join()
        handle = dict(task_id=f'pre-{k}', folder=tmp_path, plan_ready_s=j.clock(), batch=1,
                      preplan=NS(plan=dict(target=target, q_start=[0.] * 6)))
        return dict(cancel=threading.Event(), handle=handle, error=None, started=j.clock(), queue=list(queue),
                    q_start=[0.] * 6, thread=thread, finished=j.clock())
    def recheck(head, current, plan, taken, status, **kw):
        checked.append(dict(target=plan['target']['id'], taken=[b['id'] for b in taken], kept=status.get('grip_failed_target_kept')))
        return dict(result='PASS', failed=[], items=dict(start=dict(status='PASS', action='NONE'))), {}
    monkeypatch.setattr(j, '_start_preplan', start_preplan)
    monkeypatch.setattr(j, '_recheck', recheck)
    monkeypatch.setattr(j, '_capture_rest_frame', lambda *a, **k: NS(frame=NS(observation_id='rest', depth=np.zeros((2, 2))), q_start=[0.] * 6))
    return j, starts, checked


def _two():
    # Two cartons side by side (B8: left = base -Y), the right one (base +Y) nearer the middle by noise.
    return [_box_at(1, -0.0661), _box_at(2, 0.0654)]


def _box_at(i, y):
    b = _box(0)
    T = np.eye(4); T[:3, 3] = [-.5, y, .05]
    h = np.array([.075, .0665, .05])
    corners = [list(T[:3, 3] + np.array([sx, sy, sz]) * h) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    return dict(b, detection_index=i, id=f'carton-{i}', corners_m=corners, measured_box=dict(b['measured_box'], corners_m=corners, pose=T.tolist()),
                pose=T.tolist())


def test_grip_failure_keeps_the_batch_and_plans_the_next_carton_with_the_failed_one_in_place(tmp_path, monkeypatch):
    m = GripFailManager([(_two(), [], 2), ([_two()[1]], [], 1)], fail={1})
    j, starts, checked = _job(tmp_path, m, monkeypatch, grip_failed_target=SKIP)
    j.start(); j.thread.join(5)
    assert m.planned[0] == [2, 1]                                        # right first ("先右后左")
    # The preplan made during the failed cycle assumed carton-2 gone; it is replaced by one with carton-2 kept.
    assert starts == [dict(queue=[1], taken=['carton-2']), dict(queue=[1], taken=[])]
    assert m.discarded and m.discarded[0][1] == 'GRIP_FAILED_TARGET_STILL_ON_STACK'
    assert checked == [dict(target='carton-1', taken=[], kept='carton-2')]
    assert m.promoted == ['carton-1'] and m.observed == 2               # left carton from the same look; the second look is the next batch
    ev = events(j)
    ready = [(e['batch'], e['plan_source'], e['target']) for e in ev if e['kind'] == 'round_plan_ready']
    assert ready[:2] == [(1, 'BATCH_HEAD', 'carton-2'), (1, 'BATCH_PREPLAN_AFTER_GRIP_FAILURE', 'carton-1')]
    after = next(e for e in ev if e['kind'] == 'batch_after_grip_failure')
    assert after['continues'] and after['failed_target'] == 'carton-2' and after['taken'] == []
    # The next batch head sees only the failed carton: skipped, the job ends with its own reason.
    status = j.status()
    assert status['end']['reason'] == 'ONLY_GRIP_FAILED_TARGETS_LEFT' and status['completed'] == 1
    assert status['grip_failed_targets'][0]['target_id'] == 'carton-2'
    assert status['rounds'][0]['grip_failed_target'] == dict(mode='SKIP_REST_OF_JOB', kept_on_stack_as_obstacle=True, searched_again=False)
    last_order = [e for e in ev if e['kind'] == 'round_observed' and e.get('target_order')][-1]['target_order']
    assert last_order['order'] == [] and last_order['grip_failed_skipped'][0]['detection_index'] == 2


def test_without_the_switch_a_grip_failure_still_ends_the_batch(tmp_path, monkeypatch):
    m = GripFailManager([(_two(), [], 2), (_two(), [], 2)], fail={1})
    j, starts, checked = _job(tmp_path, m, monkeypatch)
    j.start(); j.thread.join(5)
    ended = [e for e in events(j) if e['kind'] == 'batch_ended']
    assert ended[0]['reason'] == 'CYCLE_GRIP_FAILED' and ended[0]['batch'] == 1
    assert [c['taken'] for c in checked] == [['carton-2']]                          # only batch 2 rechecks (its carton-2 was taken)
    assert m.planned[1] == [2, 1] and 'grip_failed_targets' not in j.status()     # the same carton is searched first again


def test_consecutive_grip_failures_inside_a_batch_still_end_the_job(tmp_path, monkeypatch):
    boxes = [_box_at(i, y) for i, y in ((1, -0.30), (2, -0.15), (3, 0.0), (4, 0.15))]
    m = GripFailManager([(boxes, [], 4)], fail={1, 2, 3})
    j, starts, checked = _job(tmp_path, m, monkeypatch, grip_failed_target=SKIP, max_cartons=4)
    j.start(); j.thread.join(5)
    status = j.status()
    assert status['end']['reason'] == 'GRIP_FAILED_REPEATEDLY' and status['grip_failed_rounds'] == 3
    assert [e['continues'] for e in events(j) if e['kind'] == 'batch_after_grip_failure'] == [True, True, False]


def test_recheck_passes_a_grip_failed_round_only_when_its_carton_was_kept(tmp_path, monkeypatch):
    from unloading_sim.workbench.single_carton import batch as B
    seen = []
    monkeypatch.setattr(B, 'recheck', lambda *a, **k: seen.append(k['cycle_ok']) or (dict(result='PASS'), {}))
    m = BatchManager([]); m.self_filter = object()
    j = J.ContinuousJob(m, gate_config(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', frame_validity_s=300.)))
    head = dict(result=NS(masks=[np.zeros((2, 2), bool)] * 2), boxes=[_box(0), _box(1)], scene=dict(world=[]),
                observation=NS(world_camera=np.eye(4)))
    current = NS(frame=NS(depth=np.zeros((2, 2))), world_camera=np.eye(4), q_start=[0.] * 6)
    plan = dict(target=_box(1), q_start=[0.] * 6)
    done = dict(state='COMPLETE', release_confirmed=True, grip_failed=True)
    j._recheck(head, current, plan, [], done, sweep=(np.zeros(1), 0, np.zeros(1)))
    j._recheck(head, current, plan, [], dict(done, grip_failed_target_kept='carton-0'), sweep=(np.zeros(1), 0, np.zeros(1)))
    j._recheck(head, current, plan, [], dict(done, release_confirmed=False, grip_failed_target_kept='carton-0'),
               sweep=(np.zeros(1), 0, np.zeros(1)))
    assert [c['ok'] for c in seen] == [False, True, False] and seen[1]['grip_failed_target_kept'] == 'carton-0'


def test_per_round_mode_skips_the_failed_carton_at_the_next_observation(tmp_path):
    from test_continuous_job import FakeManager, config

    class M(FakeManager):
        def execute(self):
            super().execute()
            failed = self.executed == 1
            status = self.cycle.status
            self.cycle.status = lambda: dict(status(), grip_failed=failed)

    two = _two()
    m = M([(two, [], 2), (two, [], 2), ([two[1]], [], 1)])
    job = J.ContinuousJob(m, config(tmp_path, max_cartons=2, target_order=dict(MLR, middle_tie=TIE), grip_failed_target=SKIP))
    J.ContinuousJob.POLL_S = 0.002
    job.start(); job.thread.join(5)
    assert m.planned[:2] == [[2, 1], [1]]                                # round 2 skips carton-2 (still there)
    assert job.status()['end']['reason'] == 'ONLY_GRIP_FAILED_TARGETS_LEFT'


# -- the real TaskManager / Job / Cycle with fake IO (tools/software_gap_fake_job.py) ----------

def _fake_job(tmp_path, *extra):
    root = Path(__file__).resolve().parents[1]
    out = tmp_path / 'fake'
    done = subprocess.run([sys.executable, str(root / 'tools/software_gap_fake_job.py'), '--output', str(out), '--boxes', '3',
                           '--wait-position', 'BEFORE_TRANSFER', '--after-cycle', 'RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE',
                           '--batch', '--grip-fail-at', '1', *extra], capture_output=True, text=True, timeout=240)
    assert done.returncode == 0, done.stderr[-2000:]
    ev = [json.loads(line) for f in (out / 'records' / 'jobs').glob('*/events.jsonl') for line in f.read_text().splitlines()]
    return json.loads((out / 'fake-job-result.json').read_text()), ev


def test_fake_io_job_continues_the_batch_after_a_real_grip_failure(tmp_path):
    result, ev = _fake_job(tmp_path, '--grip-failed-target', 'SKIP_REST_OF_JOB')
    assert result['end']['reason'] == 'CARTON_COUNT_REACHED' and result['completed'] == 3 and result['grip_failed_rounds'] == 1
    assert [e['batch'] for e in ev if e['kind'] == 'round_plan_ready'] == [1, 1, 1, 1]       # one look for all four rounds
    rechecks = [e for e in ev if e['kind'] == 'box_recheck']
    assert rechecks[0]['result'] == 'PASS' and rechecks[0]['items']['cycle']['grip_failed_target_kept'] == 'carton-1'
    assert [e['plan_source'] for e in ev if e['kind'] == 'round_plan_ready'][1] == 'BATCH_PREPLAN_AFTER_GRIP_FAILURE'
    assert [e['target'] for e in ev if e['kind'] == 'round_plan_ready'].count('carton-1') == 1   # never searched again


def test_fake_io_job_without_the_switch_ends_the_batch_and_looks_again(tmp_path):
    result, ev = _fake_job(tmp_path)
    assert [e['reason'] for e in ev if e['kind'] == 'batch_ended'][0] == 'CYCLE_GRIP_FAILED'
    assert result['completed'] == 3 and len({e['batch'] for e in ev if e['kind'] == 'round_plan_ready'}) >= 2
