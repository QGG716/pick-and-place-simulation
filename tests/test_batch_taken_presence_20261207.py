"""Batch recheck item 7 ``taken_gone`` (user decision 2026-12-07).

"第 1 箱没真被拿走，第 2 箱照样执行" must not happen: the release pressure gate does not prove the
carton left (12-01 bf0ab8b6: -80 kPa, the carton pushed about 2 mm and never lifted) and the
free-space item counts a point as new only inside the taken box shrunk 10 mm or more than 4 mm in
front of the head surface, so an unmoved or pushed-back carton passed the recheck. The new item
looks at each taken carton's own pixels in the recheck frame.
"""
import json
import threading
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton import batch as B
from test_continuous_job import events
from test_software_gap_20261203 import _obs, gate_config
from test_software_gap_round2_20261205 import BatchManager, _batch_frame


H, W = 60, 80
FACE = 1.0                                   # the taken carton's face, metres from the camera


def _taken_mask():
    m = np.zeros((H, W), bool); m[20:44, 46:74] = True
    return m


def _wall():
    return np.full((H, W), FACE)


def _check(head_depth, cur_depth, *, masks=None, ids=('carton-0',), presence='REQUIRE_GONE', q_head=0., self_filter=None,
           removed=()):
    sweep = B.swept_voxels([(0,) * 6], lambda q: [dict(lower=np.array([-.3, -.3, .5]), upper=np.array([.3, .3, .95]))], inflate_m=0.)
    nxt = np.zeros((H, W), bool); nxt[20:40, 5:25] = True
    return B.recheck(_obs(head_depth, q0=q_head), _obs(cur_depth, ident='g'), T_head=np.eye(4), T_current=np.eye(4),
                     cycle_ok=dict(ok=True), mask_next=nxt, taken_masks=[_taken_mask()] if masks is None else masks,
                     sweep=sweep, predicted_world=[], removed=list(removed), q_plan_start=(0,) * 6, q_current=(0,) * 6,
                     start_tolerance_rad=np.deg2rad(.02), start_hard_cap_rad=np.deg2rad(.5), self_filter=self_filter,
                     taken_ids=list(ids), taken_presence=presence)


def _behind(depth_behind_m, fraction=1.):
    """Current frame: the taken carton's pixels (the first ``fraction`` of its rows) see ``depth_behind_m``."""
    cur = _wall(); m = _taken_mask()
    rows = np.flatnonzero(m.any(axis=1)); keep = rows[:int(round(len(rows) * fraction))]
    sub = np.zeros_like(m); sub[keep] = m[keep]
    cur[sub] = depth_behind_m
    return cur


# -- the pure item -------------------------------------------------------------------------

def test_unmoved_taken_carton_fails_although_free_space_passes():
    # the carton sat in its slot 0.30 m deep: its taken volume is behind the face, nothing is in the sweep
    T = np.eye(4); T[:3, 3] = [.2, 0, FACE + .15]
    rec, images = _check(_wall(), _wall(), removed=[dict(id='carton-0', pose=T.tolist(), size_m=[.3, .25, .3])])
    assert rec['items']['free_space']['status'] == 'PASS'          # the blind spot the item closes
    gone = rec['items']['taken_gone']
    assert rec['result'] == 'FAIL' and rec['failed'] == ['taken_gone']
    assert gone['still_present'] == ['carton-0'] and gone['cartons'][0]['reason'] == 'TAKEN_CARTON_STILL_PRESENT'
    assert gone['cartons'][0]['still_fraction'] == 1. and images['taken_still_present'].any()


@pytest.mark.parametrize('behind_m', [.002, .010, .025])
def test_pushed_back_less_than_30_mm_is_still_present(behind_m):
    rec, _ = _check(_wall(), _behind(FACE + behind_m))
    assert rec['items']['taken_gone']['status'] == 'FAIL'


@pytest.mark.parametrize('cur', [FACE + .03, FACE + .30, 0.])
def test_carton_gone_deeper_or_no_return_passes(cur):
    rec, images = _check(_wall(), _behind(cur))
    gone = rec['items']['taken_gone']
    assert rec['result'] == 'PASS' and gone['status'] == 'PASS' and 'taken_still_present' not in images
    row = gone['cartons'][0]
    assert row['still_pixels'] == 0 and row['checked_pixels'] == (24 - 6) * (28 - 6)          # mask eroded by 3 px
    assert row['no_return_pixels'] == (row['checked_pixels'] if cur == 0. else 0)


def test_fraction_threshold():
    # the first rows of the eroded mask moved away; the rest still at the face
    assert _check(_wall(), _behind(FACE + .3, fraction=.9))[0]['items']['taken_gone']['status'] == 'PASS'
    assert _check(_wall(), _behind(FACE + .3, fraction=.6))[0]['items']['taken_gone']['status'] == 'FAIL'


def test_something_in_front_of_the_slot_counts_as_present():
    rec, _ = _check(_wall(), _behind(FACE - .2))                   # e.g. the carton fell forward into the view
    assert rec['items']['taken_gone']['status'] == 'FAIL'


def test_missing_or_tiny_mask_cannot_be_verified():
    rec, _ = _check(_wall(), _behind(FACE + .3), masks=[np.zeros((H, W), bool)])
    gone = rec['items']['taken_gone']
    assert gone['status'] == 'FAIL' and gone['unverifiable'] == ['carton-0'] and gone['still_present'] == []


def test_robot_pixels_are_not_judged():
    covered = np.zeros((H, W), bool); covered[20:44, 46:60] = True
    def contains(pts, q, group_size=1):
        # the robot stands in front of the left half of the slot (world = camera here, pinhole fx=100, ppx=40)
        u = np.round(pts[:, 0] / pts[:, 2] * 100 + W / 2).astype(int)
        return u < 60
    cur = _behind(FACE + .3); cur[covered] = .5                    # the gone slot, half hidden by the robot
    rec, _ = _check(_wall(), cur, self_filter=NS(contains=contains))
    row = rec['items']['taken_gone']['cartons'][0]
    assert rec['items']['taken_gone']['status'] == 'PASS' and row['robot_pixels'] > 0 and row['still_pixels'] == 0
    cur[_taken_mask()] = .5                                         # the robot covers the whole slot: nothing left to judge
    rec, _ = _check(_wall(), cur, self_filter=NS(contains=lambda pts, q, group_size=1: np.ones(len(pts), bool)))
    assert rec['items']['taken_gone']['unverifiable'] == ['carton-0']


def test_reprojected_view_is_checked_too():
    rec, _ = _check(_wall(), _wall(), q_head=np.deg2rad(5.))
    assert rec['items']['camera_pose']['comparison'] == 'HEAD_DEPTH_REPROJECTED_TO_CURRENT_CAMERA'
    assert rec['items']['taken_gone']['status'] == 'FAIL'
    rec, _ = _check(_wall(), _behind(FACE + .3), q_head=np.deg2rad(5.))
    assert rec['items']['taken_gone']['status'] == 'PASS'


def test_several_taken_cartons_each_checked():
    other = np.zeros((H, W), bool); other[46:58, 46:74] = True
    cur = _behind(FACE + .3)                                        # carton-0 gone, carton-1 (rows 46-58) still there
    rec, _ = _check(_wall(), cur, masks=[_taken_mask(), other], ids=('carton-0', 'carton-1'))
    gone = rec['items']['taken_gone']
    assert gone['status'] == 'FAIL' and gone['still_present'] == ['carton-1']
    assert [r['status'] for r in gone['cartons']] == ['PASS', 'FAIL']


def test_off_and_absent_leave_the_item_out_and_unknown_is_refused():
    for presence in (None, 'OFF'):
        rec, _ = _check(_wall(), _wall(), presence=presence)
        assert 'taken_gone' not in rec['items'] and rec['result'] == 'PASS'
    with pytest.raises(ValueError, match='BATCH_TAKEN_PRESENCE_UNKNOWN'):
        _check(_wall(), _wall(), presence='MAYBE')
    with pytest.raises(ValueError, match='BATCH_TAKEN_IDS_MASKS_MISMATCH'):
        _check(_wall(), _wall(), ids=('a', 'b'))


# -- configuration ------------------------------------------------------------------------

def test_batch_settings_absent_is_off_and_unchanged(tmp_path):
    # absent = OFF (user decision 2026-12-07 15:2x "已取箱不再做复核"): no key, settings as before the switch
    batch = J.settings(gate_config(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b')))['batch']
    assert 'taken_presence' not in batch
    on = J.settings(gate_config(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b',
                                                     taken_presence=dict(mode='REQUIRE_GONE', basis='measurement'))))['batch']
    assert on['taken_presence'] == dict(mode='REQUIRE_GONE', basis='measurement')
    off = J.settings(gate_config(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b',
                                                      taken_presence=dict(mode='OFF', basis='measurement only'))))['batch']
    assert off['taken_presence'] == dict(mode='OFF', basis='measurement only')
    for bad in (dict(mode='OFF'), dict(mode='SOMETIMES', basis='x'), 'OFF'):
        with pytest.raises(ValueError, match='CONTINUOUS_BATCH_TAKEN_PRESENCE_INVALID'):
            J.settings(gate_config(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', taken_presence=bad)))


# -- the job: a still-present carton is not a carton --------------------------------------

def _still_present_job(tmp_path, monkeypatch, failures, frames):
    m = BatchManager([_batch_frame(0, 1) for _ in range(frames)])
    config = gate_config(tmp_path, clearing=0., max_cartons=2, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', frame_validity_s=300.),
                         target_order=dict(mode='TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT', facing_base_xy=[-1, 0], facing_basis='D3'))
    job = J.ContinuousJob(m, config)
    J.ContinuousJob.POLL_S = 0.002
    starts, checked = [], []

    def start_preplan(queue, head, taken, current_plan, current_task, q_start=None):
        k = len(starts); starts.append(list(queue))
        box = next(b for b in head['boxes'] if b['detection_index'] == queue[0])
        thread = threading.Thread(target=lambda: None); thread.start(); thread.join()
        handle = dict(task_id=f'pre-{k}', folder=tmp_path, plan_ready_s=job.clock(),
                      preplan=NS(plan=dict(target=box, q_start=[0.] * 6)), batch=job.batch_no)
        return dict(cancel=threading.Event(), handle=handle, error=None, started=job.clock(), queue=list(queue),
                    q_start=[0.] * 6, thread=thread, finished=job.clock())

    def recheck(head, current, plan, taken, status, sweep=None):
        checked.append([b['id'] for b in taken])
        if len(checked) <= failures:
            gone = dict(status='FAIL', still_present=[taken[-1]['id']], unverifiable=[], cartons=[])
            return dict(result='FAIL', failed=['taken_gone'], items=dict(taken_gone=gone, start=dict(status='PASS', action='NONE'))), {}
        return dict(result='PASS', failed=[], items=dict(start=dict(status='PASS', action='NONE'))), {}

    monkeypatch.setattr(job, '_start_preplan', start_preplan)
    monkeypatch.setattr(job, '_recheck', recheck)
    monkeypatch.setattr(job, '_capture_rest_frame', lambda *a, **k: NS(frame=NS(observation_id='rest', depth=np.zeros((2, 2))),
                                                                        q_start=[0.] * 6))
    return m, job, checked


def test_still_present_ends_the_batch_and_the_round_is_not_a_carton(tmp_path, monkeypatch):
    m, job, checked = _still_present_job(tmp_path, monkeypatch, failures=1, frames=3)
    job.start(); job.thread.join(5)
    status = job.status()
    assert status['end']['reason'] == 'CARTON_COUNT_REACHED'
    assert status['completed'] == 2 and status['carton_still_present_rounds'] == 1
    assert status['rounds'][0]['carton_still_present'] is True and not status['rounds'][1].get('carton_still_present')
    ended = [e for e in events(job) if e['kind'] == 'batch_ended']
    assert [e['reason'] for e in ended] == ['TAKEN_CARTON_STILL_PRESENT', 'LAST_CARTON_OF_BATCH']
    assert ended[0]['cartons'] == 1 and ('pre-0', 'RECHECK_FAILED') in m.discarded
    flagged = [e for e in events(job) if e['kind'] == 'taken_carton_still_present']
    assert flagged[0]['cartons'] == [status['rounds'][0]['target']] and flagged[0]['rounds'] == [1]
    # the second carton of the first batch was never promoted: the next batch observed again
    assert sum(1 for e in events(job) if e['kind'] == 'round_plan_ready' and e['plan_source'] == 'BATCH_HEAD') == 2
    saved = json.loads((Path(status['folder']) / 'job.json').read_text())
    assert saved['completed'] == 2 and saved['rounds'][0]['carton_still_present'] is True


def test_repeated_still_present_ends_the_job_like_failed_grips(tmp_path, monkeypatch):
    m, job, checked = _still_present_job(tmp_path, monkeypatch, failures=99, frames=5)
    job.start(); job.thread.join(5)
    status = job.status()
    assert status['end']['reason'] == 'GRIP_FAILED_REPEATEDLY' and status['completed'] == 0
    assert status['carton_still_present_rounds'] == J.MAX_CONSECUTIVE_GRIP_FAILURES


# -- the real TaskManager / Job / Cycle with fake IO ----------------------------------------

def _fake_job(tmp_path, *extra):
    import subprocess, sys
    root = Path(__file__).resolve().parents[1]
    out = tmp_path / 'fake'
    done = subprocess.run([sys.executable, str(root / 'tools/software_gap_fake_job.py'), '--output', str(out), '--boxes', '3',
                           '--wait-position', 'BEFORE_TRANSFER', '--after-cycle', 'RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE',
                           '--batch', *extra], capture_output=True, text=True, timeout=240)
    assert done.returncode == 0, done.stderr[-2000:]
    folder = next((out / 'records' / 'jobs').glob('*/'))
    events_ = [json.loads(line) for line in (folder / 'events.jsonl').read_text().splitlines()]
    return json.loads((out / 'fake-job-result.json').read_text()), events_, json.loads((folder / 'job.json').read_text())


def test_fake_io_batch_without_the_switch_has_no_taken_gone_item(tmp_path):
    result, evs, saved = _fake_job(tmp_path)
    rechecks = [e for e in evs if e['kind'] == 'box_recheck']
    assert result['completed'] == 3 and len(rechecks) == 2
    assert all(e['result'] == 'PASS' and 'taken_gone' not in e['items'] for e in rechecks)
    assert 'taken_presence' not in saved['settings']['batch']


def test_fake_io_batch_checks_every_taken_carton_gone(tmp_path):
    result, evs, saved = _fake_job(tmp_path, '--taken-presence', 'REQUIRE_GONE')
    rechecks = [e for e in evs if e['kind'] == 'box_recheck']
    assert result['completed'] == 3 and len(rechecks) == 2
    assert all(e['result'] == 'PASS' and e['items']['taken_gone']['status'] == 'PASS' for e in rechecks)
    assert [len(e['items']['taken_gone']['cartons']) for e in rechecks] == [1, 2]
    assert saved['settings']['batch']['taken_presence']['mode'] == 'REQUIRE_GONE'


def test_fake_io_first_carton_never_left_stops_the_second(tmp_path):
    result, evs, saved = _fake_job(tmp_path, '--taken-presence', 'REQUIRE_GONE', '--still-present-after', '1')
    first = next(e for e in evs if e['kind'] == 'box_recheck')
    assert first['result'] == 'FAIL' and first['failed'] == ['taken_gone']
    ended = [e for e in evs if e['kind'] == 'batch_ended']
    assert ended[0]['reason'] == 'TAKEN_CARTON_STILL_PRESENT' and ended[0]['cartons'] == 1
    rounds = saved['rounds']
    assert rounds[0]['carton_still_present'] is True and rounds[0]['cycle_state'] == 'COMPLETE'
    # the same carton is observed and taken again in the next batch; the job still carries 3
    again = [r for r in rounds[1:] if r.get('target') == rounds[0]['target']]
    assert again and result['completed'] == 3 and saved['carton_still_present_rounds'] == 1
