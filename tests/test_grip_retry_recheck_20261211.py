"""User decisions 2026-12-11 after field job 5d1d12cc (vacuum pump off, every grip failed):

- "'本次作业吸附失败过'，这条取消，失败箱子仍然要进下一轮的规划" -> continuous_job.grip_failed_target
  SEARCHED_AGAIN_NEXT_OBSERVATION: inside the batch the failed carton stays in place and the next carton is
  planned with it (as before), a later observation searches it again in the normal order;
- "抓取失败是正常的，'箱间深度复核'是不是太严格了" -> continuous_job.batch.recheck_tolerance
  MASK_EDGE_BAND_AND_SPECKLE: the next carton's mask is judged without a border band, the free-space item
  needs a larger coherent region.

Both switches are explicit; absent = unchanged. Fakes only; physical acceptance NOT_RUN.
"""
from __future__ import annotations

import numpy as np
import pytest

from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton import batch as B
from test_continuous_job import events
from test_software_gap_20261203 import _obs
from test_grip_failed_skip_right_tie_20261207 import (GripFailManager, MLR, TIE, _job, _settings, _two)

RETRY = dict(mode='SEARCHED_AGAIN_NEXT_OBSERVATION', basis='user decision 2026-12-11 "失败箱子仍然要进下一轮的规划"')
TOLERANCE = dict(mode='MASK_EDGE_BAND_AND_SPECKLE', basis='user question 2026-12-11 "箱间深度复核是不是太严格了"')


# -- settings ------------------------------------------------------------------------------------

def test_the_new_grip_failed_mode_is_accepted_and_the_old_one_unchanged(tmp_path):
    s = _settings(tmp_path, grip_failed_target=RETRY)
    assert s['grip_failed_target']['mode'] == 'SEARCHED_AGAIN_NEXT_OBSERVATION'
    with pytest.raises(ValueError, match='CONTINUOUS_GRIP_FAILED_TARGET_INVALID'):
        _settings(tmp_path, grip_failed_target=dict(mode='RETRY', basis='b'))


def test_recheck_tolerance_is_explicit_and_validated(tmp_path):
    batch = dict(mode='SINGLE_VIEW_BATCH', basis='B1-B6', frame_validity_s=300.)
    assert 'recheck_tolerance' not in _settings(tmp_path, batch=batch)['batch']
    s = _settings(tmp_path, batch=dict(batch, recheck_tolerance=TOLERANCE))['batch']['recheck_tolerance']
    assert s == dict(mode='MASK_EDGE_BAND_AND_SPECKLE', target_edge_band_px=7, coherent_pixels=30, basis=TOLERANCE['basis'])
    for bad in (dict(TOLERANCE, mode='OFF'), dict(TOLERANCE, target_edge_band_px=25), dict(TOLERANCE, coherent_pixels=5),
                dict(TOLERANCE, coherent_pixels=30.), dict(TOLERANCE, basis=' '), dict(TOLERANCE, extra=1)):
        with pytest.raises(ValueError, match='RECHECK_TOLERANCE_INVALID'):
            _settings(tmp_path, batch=dict(batch, recheck_tolerance=bad))


# -- the failed carton is searched again at the next observation ----------------------------------

def test_failed_carton_is_searched_again_at_the_next_observation(tmp_path):
    from test_continuous_job import FakeManager, config

    class M(FakeManager):
        def execute(self):
            super().execute()
            failed = self.executed == 1
            status = self.cycle.status
            self.cycle.status = lambda: dict(status(), grip_failed=failed)

    two = _two()
    m = M([(two, [], 2), (two, [], 2), ([two[0]], [], 1)])
    job = J.ContinuousJob(m, config(tmp_path, max_cartons=2, target_order=dict(MLR, middle_tie=TIE), grip_failed_target=RETRY))
    J.ContinuousJob.POLL_S = 0.002
    job.start(); job.thread.join(5)
    assert m.planned[:2] == [[2, 1], [2, 1]]                              # round 2 searches carton-2 again, first
    status = job.status()
    assert status['end']['reason'] != 'ONLY_GRIP_FAILED_TARGETS_LEFT'
    assert status['rounds'][0]['grip_failed_target'] == dict(mode='SEARCHED_AGAIN_NEXT_OBSERVATION', kept_on_stack_as_obstacle=True,
                                                             searched_again='NEXT_OBSERVATION')
    assert any(e['kind'] == 'grip_failed_target_kept_for_this_batch' for e in events(job))


def test_inside_the_batch_the_failed_carton_stays_in_place_and_the_next_look_takes_it_again(tmp_path, monkeypatch):
    m = GripFailManager([(_two(), [], 2), ([_two()[1]], [], 1)], fail={1})
    j, starts, checked = _job(tmp_path, m, monkeypatch, grip_failed_target=RETRY)
    j.start(); j.thread.join(5)
    # Same batch behaviour as SKIP_REST_OF_JOB: the next carton of the frame is planned with carton-2 kept.
    assert starts == [dict(queue=[1], taken=['carton-2']), dict(queue=[1], taken=[])]
    assert checked == [dict(target='carton-1', taken=[], kept='carton-2')]
    # The second look sees carton-2 still there and plans it again (not skipped).
    assert m.planned[1] == [2]
    status = j.status()
    assert status['end']['reason'] != 'ONLY_GRIP_FAILED_TARGETS_LEFT' and status['completed'] == 2


def test_consecutive_grip_failures_still_end_the_job(tmp_path, monkeypatch):
    two = _two()
    m = GripFailManager([(two, [], 2), (two, [], 2), (two, [], 2)], fail={1, 2, 3})
    j, starts, checked = _job(tmp_path, m, monkeypatch, grip_failed_target=RETRY, max_cartons=4)
    j.start(); j.thread.join(5)
    status = j.status()
    assert status['end']['reason'] == 'GRIP_FAILED_REPEATEDLY' and status['grip_failed_rounds'] == 3


# -- recheck tolerance ------------------------------------------------------------------------------

H, W = 60, 80


def _recheck(head, cur, mask, tolerance=None):
    sweep = B.swept_voxels([(0,) * 6], lambda q: [dict(lower=np.array([-.3, -.3, .5]), upper=np.array([.3, .3, .95]))], inflate_m=0.)
    return B.recheck(_obs(head), _obs(cur, ident='g'), T_head=np.eye(4), T_current=np.eye(4), cycle_ok=dict(ok=True),
                     mask_next=mask, taken_masks=[], sweep=sweep, predicted_world=[], removed=[], q_plan_start=(0,) * 6,
                     q_current=(0,) * 6, start_tolerance_rad=np.deg2rad(.02), start_hard_cap_rad=np.deg2rad(.5),
                     tolerance=None if tolerance is None else B.recheck_tolerance_settings(tolerance))


def _next_mask():
    m = np.zeros((H, W), bool); m[10:50, 20:60] = True
    return m


def test_noise_along_the_next_cartons_border_passes_with_the_band_only():
    head = np.full((H, W), 1.0); cur = head.copy(); m = _next_mask()
    ring = m & ~B.mask_without_edge_band(m, 2)
    cur[ring] = 1.012                                                    # 2 px border 12 mm deeper (19 % of the mask)
    rec, images = _recheck(head, cur, m)
    assert rec['items']['target_unchanged']['reason'] == 'LOCKED_TARGET_CHANGED_REPLAN'
    rec, images = _recheck(head, cur, m, TOLERANCE)
    item = rec['items']['target_unchanged']
    assert item['status'] == 'PASS' and item['edge_band_px'] == 7 and item['judged_pixels'] == 26 * 26
    assert rec['result'] == 'PASS'


def test_a_carton_that_really_moved_still_fails_with_the_band():
    head = np.full((H, W), 1.0); cur = head.copy(); m = _next_mask()
    cur[m] = 1.010                                                       # the whole carton 10 mm back
    rec, _ = _recheck(head, cur, m, TOLERANCE)
    assert rec['items']['target_unchanged']['reason'] == 'LOCKED_TARGET_CHANGED_REPLAN' and rec['result'] == 'FAIL'


@pytest.mark.parametrize('size,without,with_tolerance', [((3, 4), 'FAIL', 'PASS'), ((6, 7), 'FAIL', 'FAIL')])
def test_free_space_needs_a_larger_region_with_the_tolerance(size, without, with_tolerance):
    head = np.full((H, W), 1.0); cur = head.copy()
    cur[28:28 + size[0], 10:10 + size[1]] = 0.90                        # a new patch in front, outside the next carton
    m = _next_mask()
    rec, _ = _recheck(head, cur, m)
    assert rec['items']['free_space']['status'] == without
    assert rec['items']['free_space']['rule'] == 'NEW_DEPTH_IN_SWEEP_WHERE_PREDICTED_FREE_COHERENT_GE_9_PX'
    rec, _ = _recheck(head, cur, m, TOLERANCE)
    assert rec['items']['free_space']['status'] == with_tolerance
    assert rec['items']['free_space']['rule'] == 'NEW_DEPTH_IN_SWEEP_WHERE_PREDICTED_FREE_COHERENT_GE_30_PX'


def test_without_the_switch_the_recheck_record_is_unchanged():
    head = np.full((H, W), 1.0); m = _next_mask()
    rec, images = _recheck(head, head.copy(), m)
    assert set(rec['items']['target_unchanged']) == {'status', 'rule'} and not images
