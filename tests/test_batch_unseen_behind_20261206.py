"""User decision 2026-12-06: the unseen space behind a taken carton (batch_hidden_behind_<taken>) is not added
to the batch predicted scene ("整块不加，且箱间复核先不做"). Explicit switch continuous_job.batch.hidden_behind_taken,
absent = OBSTACLE (bit-identical to before); the between-carton recheck is unchanged."""
import json
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import batch as B
from unloading_sim.workbench.continuous import job as J
from test_software_gap_20261203 import gate_config
from test_software_gap_round2_20261205 import _box, _preplan_job

NOT_ADDED = dict(mode='NOT_ADDED', basis='user 2026-12-06 整块不加，且箱间复核先不做')


def _scene():
    T1 = np.eye(4); T1[:3, 3] = [-0.6, 0.0, 0.3]
    T2 = np.eye(4); T2[:3, 3] = [-0.6, 0.15, 0.3]
    boxes = [dict(id='a', pose=T1.tolist(), size_m=[0.2, 0.15, 0.1]), dict(id='b', pose=T2.tolist(), size_m=[0.22, 0.15, 0.1])]
    keep = np.eye(4); keep[:3, 3] = [-0.6, 0.5, 0.3]
    support = dict(id='sup', category='confirmed_stack_support', pose=np.eye(4).tolist(), size=[1, 1, .1], supports_target_id='a')
    return dict(observation_id='o', world=[dict(id='v', category='observed', pose=keep.tolist(), size=[.01] * 3), support]), boxes


def test_absent_and_obstacle_are_identical_to_before():
    scene, boxes = _scene()
    before = B.predicted_scene(scene, boxes, ['a'], camera_position=[0., 0., .5])
    explicit = B.predicted_scene(scene, boxes, ['a'], camera_position=[0., 0., .5], hidden_behind=dict(mode='OBSTACLE'))
    assert json.dumps(before, sort_keys=False) == json.dumps(explicit, sort_keys=False)
    assert before[2]['hidden_volumes'] == ['batch_hidden_behind_a'] and 'unseen_behind_taken' not in before[2]
    assert before[2]['rule'] == 'TAKEN_ENVELOPES_REMOVED_HIDDEN_SPACE_KEPT_AS_OBSTACLE'
    assert list(before[2]) [:5] == ['taken', 'removed_geometry_only', 'hidden_volumes', 'basis', 'rule']


def test_not_added_leaves_the_unseen_space_out_and_records_it():
    scene, boxes = _scene()
    kept, kept_left, kept_ev = B.predicted_scene(scene, boxes, ['a'], camera_position=[0., 0., .5])
    out, left, ev = B.predicted_scene(scene, boxes, ['a'], camera_position=[0., 0., .5], hidden_behind=NOT_ADDED)
    assert [o['id'] for o in out['world']] == [o['id'] for o in kept['world'] if o['id'] != 'batch_hidden_behind_a']
    assert out['world'] == [o for o in kept['world'] if o['id'] != 'batch_hidden_behind_a']   # everything else unchanged
    assert left == kept_left and out['batch_taken_boxes'] == kept['batch_taken_boxes']
    assert ev['hidden_volumes'] == [] and ev['hidden_behind_taken'] == 'NOT_ADDED'
    assert ev['rule'] == 'TAKEN_ENVELOPES_REMOVED_UNSEEN_SPACE_BEHIND_NOT_ADDED' and ev['basis'] == NOT_ADDED['basis']
    assert ev['recheck'] == 'UNCHANGED_NOT_EXTENDED_TO_THE_UNSEEN_SPACE'
    hidden = next(o for o in kept['world'] if o['id'] == 'batch_hidden_behind_a')
    (rec,) = ev['unseen_behind_taken']
    assert rec['pose'] == hidden['pose'] and rec['size'] == hidden['size'] and rec['behind_taken_carton'] == 'a'
    assert rec['status'] == 'NOT_ADDED_NOT_SENSOR_FREE_SPACE'
    for key in ('taken', 'removed_geometry_only', 'taken_support_bodies', 'taken_shared_lower_rule'):
        assert ev[key] == kept_ev[key]


def test_switch_validation():
    assert B.hidden_behind_settings(None)['mode'] == 'OBSTACLE'
    assert B.hidden_behind_settings(dict(mode='OBSTACLE'))['basis'] == B.HIDDEN_BASIS
    for bad in ('NOT_ADDED', dict(mode='GONE', basis='x'), dict(mode='NOT_ADDED'), dict(mode='NOT_ADDED', basis=' ')):
        with pytest.raises(ValueError, match='HIDDEN_BEHIND_TAKEN'):
            B.hidden_behind_settings(bad)


def test_job_settings_carry_the_switch_only_when_set(tmp_path):
    base = dict(mode='SINGLE_VIEW_BATCH', basis='b', frame_validity_s=300.)
    assert 'hidden_behind_taken' not in J.settings(gate_config(tmp_path, batch=base))['batch']
    got = J.settings(gate_config(tmp_path, batch=dict(base, hidden_behind_taken=NOT_ADDED)))['batch']['hidden_behind_taken']
    assert got == NOT_ADDED
    with pytest.raises(ValueError, match='HIDDEN_BEHIND_TAKEN_BASIS_REQUIRED'):
        J.settings(gate_config(tmp_path, batch=dict(base, hidden_behind_taken=dict(mode='NOT_ADDED'))))


@pytest.mark.parametrize('setting', [None, NOT_ADDED])
def test_preplan_plans_on_the_predicted_scene_of_the_switch(tmp_path, setting):
    m, job, head = _preplan_job(tmp_path)
    batch = dict(mode='SINGLE_VIEW_BATCH', basis='b', frame_validity_s=300., **({} if setting is None else dict(hidden_behind_taken=setting)))
    job.settings = J.settings(gate_config(tmp_path, clearing=.15, batch=batch))
    seen = {}
    def preplan(selected, **kw):
        seen.update(kw); return dict(task_id='pre', preplan=NS(plan=dict(target=_box(selected[0]))))
    m.preplan = preplan
    carton = dict(id='c0', size=[.1, .1, .1], pose=np.eye(4).tolist(), category='released_carton')
    plan = dict(segments=[dict(package=dict(evidence=dict(released_carton=dict(released_carton=carton))))], q_start=[0.] * 6)
    state = job._start_preplan([1], head, [_box(0)], plan, 'current'); state['thread'].join(5)
    ids = [o['id'] for o in seen['scene']['world']]
    if setting is None:
        assert ids == ['batch_hidden_behind_carton-0'] and state['prediction']['hidden_volumes'] == ['batch_hidden_behind_carton-0']
    else:
        assert ids == [] and state['prediction']['unseen_behind_taken'][0]['id'] == 'batch_hidden_behind_carton-0'
