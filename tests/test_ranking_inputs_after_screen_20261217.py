"""User 2026-12-17 "按方案改": with holding_capacity RECORD_ONLY, the holding-capacity evaluation and the passive-cup neighbour
check run only for the candidates that reach path planning (after the screen and top_placement_cap), not for all 28-36
top-grip candidates; the planning order is the one of the full evaluation."""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton import holding_capacity, planner as planner_module
from unloading_sim.workbench.single_carton.planner import SinglePlanner

N = 12


def candidates():
    out = []
    for i in range(N):
        pose = np.eye(4); pose[:3, 3] = [0.01 * (i // 2), 0, 0]  # two J6 directions per placement
        out.append(dict(active_ids=[], commanded_cup_ids=[], expected_passively_closed_ids=[], tcp_pose=pose.tolist(),
                        precontact_pose=pose.tolist(), seal_check={}, rings_tcp=[],
                        contact_search=dict(top_contact=dict(grip='TOP_FACE'))))
    return out


def run(tmp_path, monkeypatch, enforced, max_placements, not_clear):
    calls = dict(holding=[], passive=[])
    margin = {i: 1.2 + 0.3 * ((i * 7) % 5) for i in range(N)}
    count = {i: (i * 5) % 3 for i in range(N)}

    def evaluate(box, c, tool, site):
        i = c['_i']; calls['holding'].append(i)
        return dict(valid=True, minimum_margin=margin[i], tier=holding_capacity.tier(margin[i]))

    def facing(c, world, box, policy):
        calls['passive'].append(c['_i']); return dict(count=count[c['_i']])

    monkeypatch.setattr(holding_capacity, 'evaluate', evaluate)
    monkeypatch.setattr(holding_capacity, 'enforced', lambda site: enforced)
    monkeypatch.setattr(planner_module, 'passive_cups_facing', facing)
    monkeypatch.setattr(planner_module, 'passive_cup_policy', lambda site: dict(mode='X'))
    p = SinglePlanner.__new__(SinglePlanner)
    placement = dict(mode='IN_FACE_GRID_NEAREST_THE_J1_AXIS_PER_SEALING_COUNT')
    if max_placements is not None: placement['max_placements'] = max_placements
    p.site = dict(contact_search=dict(top_contact=dict(placement=placement)))
    p.cycle_policy = p.release_policy = p.posture_policy = None
    p.search_counts = {}; p.source = dict(tool=None); p.deadline = None; p.client = None
    written = {}
    p.write_evidence = lambda path, value, name, **k: written.__setitem__(path.name, value)
    p.payload_rest_check = lambda world, box: dict(intersections=[], outside_workspace=False)
    cands = candidates()
    for i, c in enumerate(cands): c['_i'] = i
    p.contact_candidates = lambda box: cands
    p.select_inherited = lambda box, c, folder: None
    p.native_planning = lambda: False
    p.parallel_screening_enabled = lambda: False
    p.screen_candidate = lambda q, world, box, c, sub, cancelled, solutions: dict(
        screen=dict(conclusion='NOT_CONCLUSIVE' if c['_i'] in not_clear else 'CLEAR', approach_q=[0] * 6))
    planned = []

    def plan_candidate(q, world, box, c, sub, screened, say, cancelled):
        planned.append(c['_i']); raise ValueError('STUB')
    p.plan_candidate = plan_candidate
    folder = tmp_path / ('e' if enforced else 'r') / str(max_placements); folder.mkdir(parents=True)
    assert p.search_box([0] * 6, [], dict(id='b'), folder) is None
    return planned, calls, written


@pytest.mark.parametrize('max_placements', [1, 2, None])
@pytest.mark.parametrize('not_clear', [(), (0, 1), (0, 1, 2, 3, 5)])
def test_same_order_evaluated_only_for_planned(tmp_path, monkeypatch, max_placements, not_clear):
    before, full, _ = run(tmp_path, monkeypatch, True, max_placements, not_clear)
    after, lazy, written = run(tmp_path, monkeypatch, False, max_placements, not_clear)
    assert after == before
    assert sorted(full['holding']) == list(range(N)) == sorted(full['passive'])
    assert sorted(lazy['holding']) == sorted(after) == sorted(lazy['passive'])
    if max_placements is not None: assert len(lazy['holding']) <= 2 * max_placements
    record = written['b-ranking-inputs.json']
    assert sorted(record['evaluated'] + record['not_evaluated']) == list(range(N))
    assert all(c['holding_capacity']['status'] == 'DEFERRED_UNTIL_AFTER_SCREEN' for c in written['b-candidates.json'])
