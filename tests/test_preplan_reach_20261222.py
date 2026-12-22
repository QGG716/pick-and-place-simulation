"""Extra top pose and pre-plan time options of 2026-12-22. No device interfaces."""
from types import SimpleNamespace as NS
import numpy as np
import pytest

from unloading_sim.workbench.single_carton import layered, layered_direct as ld
from unloading_sim.workbench.single_carton.planner import SinglePlanner

BASIS = 'test'


def planner(**options):
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = dict(layered_pick=dict(mode=layered.FIELD, direct_layer_pair=True, **options))
    p.layered_active = p.in_batch_preplan = True
    p.conditional_layer_detach = False
    p.drop_obstacle = dict(field_layer_pair=True, object=dict(id='previous-release-head'))
    return p


def generate(monkeypatch, backup, **box):
    calls = []
    monkeypatch.setattr(ld, 'choose', lambda *a, **k: calls.append((a[6], k.get('reserve', 0.))))
    data = dict(candidates=[], slots=[], events=[], times=dict(direct=0.))
    ctx = dict(data=data, strict=True, compact=True, model=None, guard=lambda: None, reach_backup=backup)
    box = dict(dict(grip_face='top', layer_measurement=dict(layer='LOWER')), **box)
    assert not list(ld._generate(box, None, None, None, None, None, context=ctx))
    return calls


def test_backup_pose_is_second_and_absent_by_default(monkeypatch):
    assert generate(monkeypatch, None) == [(0, 0.), (1, 0.)]
    assert generate(monkeypatch, dict(reserve_m=.005)) == [(0, 0.), (2, .005), (1, 0.)]
    assert generate(monkeypatch, dict(reserve_m=.005), grip_face='front') == [(2, 0.)]


@pytest.mark.parametrize('value', [True, {}, dict(reserve_m=.005), dict(reserve_m=0, basis=BASIS),
                                   dict(reserve_m=.06, basis=BASIS), dict(reserve_m=.005, basis='')])
def test_invalid_backup_is_refused(value):
    with pytest.raises(ValueError, match='TOP_REACH_BACKUP_INVALID'):
        layered.settings(dict(layered_pick=dict(mode=layered.FIELD, top_reach_backup=value, strict_pose_budget=True,
            compact_candidates=True, refine_top_reach=True, direct_lazy_poses=True)))


@pytest.mark.parametrize('options,error', [
    (dict(full_successor_budget=1), 'BOOLEAN'), (dict(parallel_approach_vias='yes'), 'BOOLEAN'),
    (dict(full_successor_budget=True), 'ROLLING'), (dict(clearing_retry_first=True), 'DIRECT_PAIR'),
    (dict(landing_cleared_by_operator=True), 'BASIS'), (dict(landing_cleared_by_operator=dict(basis='')), 'BASIS'),
    (dict(landing_cleared_by_operator=dict(basis=BASIS)), 'ZERO_CLEARING_TIME')])
def test_options_are_validated(options, error):
    with pytest.raises(ValueError, match=error):
        layered.settings(dict(layered_pick=dict(mode=layered.FIELD, **options),
                              continuous_job=dict(receiver_clearing=dict(clearing_time_s=3))))


def test_operator_cleared_landing_leaves_only_that_carton_out():
    assert planner().drop_stages() == ('approach', 'contact', 'detach')
    p = planner(landing_cleared_by_operator=dict(basis=BASIS), clearing_retry_first=True)
    assert p.drop_stages() == ()
    assert not p.can_retry_after_clearing()
    assert not p.clearing_retry_due('TOP_GRIP_FRONT_PULL', 'previous-release-head')


def test_early_clearing_retry_needs_the_previous_landing_in_the_reason():
    p = planner(clearing_retry_first=True)
    assert p.clearing_retry_due('TOP_GRIP_FRONT_PULL_060MM', 'pair previous-release-head')
    assert not p.clearing_retry_due('TOP_GRIP_FRONT_PULL', 'pair layout_part_341')
    assert not p.clearing_retry_due('OUTWARD', 'pair previous-release-head')
    assert not planner().clearing_retry_due('TOP_GRIP_FRONT_PULL', 'pair previous-release-head')


@pytest.mark.parametrize('workers', [1, 3, 12])
def test_parallel_vias_keep_order_and_skip_second_leg(workers):
    vias = [('AT_START', 's', float(k), [float(k)]*6) for k in range(5)]
    seen = []
    def line(a, b, world, box, candidate, folder, tag, cancelled, client):
        seen.append((tag, client))
        return dict(clear=not (tag.endswith('-1') and '-1-1' in tag), tag=tag)
    rows = SinglePlanner.approach_vias_checks(NS(approach_line_check=line), [0.]*6, vias, [9.]*6, [], {}, {}, None,
                                             'via', None, list(range(workers)))
    assert [r[0]['tag'] for r in rows] == [f'vias-{k}-1' for k in range(min(5, workers))]
    assert all((r[1] is None) == (not r[0]['clear']) for r in rows)
    assert all(len({c for t, c in seen if t.startswith(f'vias-{k}-')}) == 1 for k in range(len(rows)))


def test_parallel_vias_propagate_cancellation():
    def line(*args):
        raise ValueError('CANCELLED')
    with pytest.raises(ValueError, match='CANCELLED'):
        SinglePlanner.approach_vias_checks(NS(approach_line_check=line), [0.]*6, [('AT_START', 's', 0., [0.]*6)], [9.]*6,
                                           [], {}, {}, None, 'via', None, [1, 2])


@pytest.mark.parametrize('y,nearest,first', [(-.22, False, 'a'), (-.22, True, 'b'), (.02, True, 'a')])
def test_nearest_receiver_only_changes_the_order(y, nearest, first):
    from unloading_sim.workbench.single_carton import layered_release as lr
    belts = [dict(id='a', x_m=[-.5, -.2], y_m=[-.1, .1], reserve_m=.01), dict(id='b', x_m=[-.5, -.2], y_m=[-.4, -.2], reserve_m=.01)]
    T = np.eye(4); T[1, 3] = y
    box = dict(grip_face='top', layer_measurement=dict(layer='LOWER'), measured_box=dict(size_m=[.12, .12, .15], pose=T.tolist()))
    rows = lr.points([box], {}, belts, compact=True, nearest=nearest)
    assert rows[0]['receiver']['id'] == first
    assert sorted(r['receiver']['id'] for r in rows) == ['a', 'b']
