"""User 2026-12-17 "开始改" (on the field planning-latency review: top grip screened 28-36 candidates, the placement cap
kept 2): top_grip_screening screens top-grip candidates placement by placement until the cap is decided, and
configured_release_point_screen leaves out the screen's loaded check at the configured release point under
OBSERVATION_RELEASE_SEPARATE (it only ever wrote a record there)."""
import threading
from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest

from test_base_shift_top_touch_20261212 import PLACE, rebound, touch_search
from test_stack_closer_top_grip_20261211 import tool, topology
from unloading_sim.workbench.single_carton import planner as planner_module
from unloading_sim.workbench.single_carton.config import ROOT, issues, load
from unloading_sim.workbench.single_carton.geometry import contact_candidates
from unloading_sim.workbench.single_carton.planner import (CONFIGURED_RELEASE_SCREEN_MODE, TOP_GRIP_SCREENING_MODE, SinglePlanner,
                                                            TargetBlocked, configured_release_screen, is_top_grip,
                                                            placement_cap_spots, top_grip_screening, top_spot)

ONE = dict(max_placements=1, max_placements_basis='user 2026-12-17')
LAZY = dict(mode=TOP_GRIP_SCREENING_MODE, basis='user 2026-12-17 开始改')
SKIP = dict(mode=CONFIGURED_RELEASE_SCREEN_MODE, basis='user 2026-12-17 开始改')


@pytest.fixture(scope='module')
def tops():
    every = contact_candidates(rebound(), tool(), topology(), touch_search(**ONE))
    assert len(every) >= 8 and all(is_top_grip(c) for c in every)
    return every


def planner(tmp_path, lanes=4, most=1, lazy=True):
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = dict(contact_search=dict(top_contact=dict(placement=dict(PLACE, max_placements=most, max_placements_basis='x'))),
                  parallel_screening=True, **({'top_grip_screening': LAZY} if lazy else {}))
    p.checkers = lambda: [f'w{k}' for k in range(lanes)]
    p.native_planning = lambda: False
    p.write_evidence = lambda path, value, name, **k: p.written.__setitem__(name, value)
    p.written = {}
    return p


def fake(conclusions, calls, slow=(), blocked=(), pause=0.):
    """screen_candidate stand-in: conclusion by index ('CLEAR', 'NOT_CONCLUSIVE' or 'FAIL'); slow ones wait for their cancel."""
    lock = threading.Lock()

    def screen(q, world, box, candidate, sub, cancelled, solutions, client):
        i = candidate['_i']
        with lock:
            calls.append(i)
        assert solutions == []                        # own seeds only, as parallel_screen
        if i in blocked:
            raise TargetBlocked('TARGET_PAYLOAD_BLOCKED: fake')
        if pause and i not in slow:
            threading.Event().wait(pause)             # long enough for every lane to have started its first candidate
        if i in slow:
            for _ in range(300):
                if cancelled():
                    raise RuntimeError('approach-line:CANCELLED')
                threading.Event().wait(.01)
        kind = conclusions[i]
        if kind == 'FAIL':
            raise ValueError('ENDPOINT_TOOL_OR_PAYLOAD_BLOCKED: fake')
        return dict(release_supports=[], screen=dict(conclusion=kind))
    return screen


def run_both(tmp_path, tops, conclusions, most=1, lanes=4, slow=(), pause=0.):
    """Kept rows of parallel_screen + top_placement_cap and of lazy_parallel_screen + top_placement_cap."""
    cands = [dict(deepcopy(c), _i=i) for i, c in enumerate(tops)]
    out = {}
    for lazy in (False, True):
        p = planner(tmp_path, lanes, most, lazy)
        calls = []
        p.screen_candidate = fake(conclusions, calls, slow=slow if lazy else (), pause=pause)
        folder = tmp_path/('lazy' if lazy else 'full'); folder.mkdir()
        failures = []
        if lazy:
            spec = p.lazy_top_screening(cands, list(range(len(cands))))
            screened = p.lazy_parallel_screen(np.zeros(6), [], dict(id='b'), cands, None, folder, lambda _: None, lambda: False,
                                              failures, spec)
        else:
            screened = p.parallel_screen(np.zeros(6), [], dict(id='b'), cands, None, folder, lambda _: None, lambda: False, failures)
        kept = p.top_placement_cap(dict(id='b'), screened, folder)
        out[lazy] = dict(kept=[r[0] for r in kept], calls=sorted(calls), written=p.written,
                         failures=failures)
    return out[False], out[True]


def test_settings_are_validated():
    assert top_grip_screening({}) is None and configured_release_screen({}) is None
    assert top_grip_screening(dict(top_grip_screening=LAZY)) == LAZY
    assert configured_release_screen(dict(configured_release_point_screen=SKIP)) == SKIP
    for bad in (dict(LAZY, mode='X'), dict(LAZY, basis=' '), dict(LAZY, extra=1), 'on'):
        with pytest.raises(ValueError, match='TOP_GRIP_SCREENING_INVALID'):
            top_grip_screening(dict(top_grip_screening=bad))
    for bad in (dict(SKIP, mode='X'), dict(SKIP, basis=''), dict(SKIP, extra=1)):
        with pytest.raises(ValueError, match='CONFIGURED_RELEASE_POINT_SCREEN_INVALID'):
            configured_release_screen(dict(configured_release_point_screen=bad))


def test_config_issues():
    c = load(ROOT/'configs/workbench/single_carton.example.json', code_defaults=False)
    mine = lambda cfg: [e for e in issues(cfg) if 'top_grip_screening' in e or 'configured_release_point_screen' in e]
    assert not mine(c)
    assert mine(dict(deepcopy(c), configured_release_point_screen=SKIP))       # the check rejects candidates in this cycle
    ok = dict(deepcopy(c), configured_release_point_screen=SKIP, cycle_structure=dict(mode='OBSERVATION_RELEASE_SEPARATE'))
    assert not mine(ok)
    assert mine(dict(ok, planning_module='NATIVE'))
    lazy = dict(deepcopy(c), top_grip_screening=LAZY, parallel_screening=True)
    assert any('MAX_PLACEMENTS' in e for e in mine(lazy))
    lazy['contact_search'] = dict(lazy.get('contact_search') or {}, top_contact=dict(placement=dict(PLACE, **ONE)))
    assert not any('MAX_PLACEMENTS' in e for e in mine(lazy))
    assert any('PARALLEL_SCREENING' in e for e in mine(dict(lazy, parallel_screening=False)))
    assert any('TOP_GRIP_SCREENING_INVALID' in e for e in mine(dict(lazy, top_grip_screening=dict(LAZY, mode='X'))))


def test_cap_decision_waits_for_every_earlier_candidate():
    spot = lambda i: ('a', 'a', 'b', 'b', 'c', 'c')[i]
    state = {}
    status = lambda i: state.get(i)
    assert placement_cap_spots(range(6), status, spot, 1) is None
    state.update({2: True, 3: True})
    assert placement_cap_spots(range(6), status, spot, 1) is None         # 0 and 1 not finished yet
    state.update({0: False, 1: False})
    assert placement_cap_spots(range(6), status, spot, 1) == ['b']
    assert placement_cap_spots(range(6), status, spot, 2) is None
    state.update({4: False, 5: False})
    assert placement_cap_spots(range(6), status, spot, 2) is None         # one clear position only: everything is screened


@pytest.mark.parametrize('pattern', ['first', 'third', 'last', 'none', 'mixed'])
@pytest.mark.parametrize('lanes', [1, 3, 12])
def test_lazy_screen_keeps_what_the_full_screen_keeps(tmp_path, tops, pattern, lanes):
    n = len(tops)
    spots = list(dict.fromkeys(top_spot(c) for c in tops))
    at = lambda k: {i for i, c in enumerate(tops) if top_spot(c) == spots[k]}
    conclusions = ['NOT_CONCLUSIVE']*n
    if pattern == 'first':
        conclusions = ['CLEAR']*n
    elif pattern == 'third':
        for i in at(2) | at(4):conclusions[i] = 'CLEAR'
        for i in at(0):conclusions[i] = 'FAIL'
    elif pattern == 'last':
        for i in at(len(spots)-1):conclusions[i] = 'CLEAR'
    elif pattern == 'mixed':
        for k in range(1, len(spots), 2):
            for i in at(k):conclusions[i] = 'CLEAR' if i % 2 else 'FAIL'
    full, lazy = run_both(tmp_path, tops, conclusions, lanes=lanes)
    assert lazy['kept'] == full['kept']
    assert lazy['written']['top-placement-cap.json']['kept_tcp_m'] == full['written']['top-placement-cap.json']['kept_tcp_m']
    assert set(lazy['calls']) <= set(full['calls'])
    record = lazy['written']['top-grip-screening.json']
    if pattern == 'none':
        assert lazy['calls'] == full['calls'] and not record['decided']          # nothing clear: every candidate screened
    else:
        assert record['decided']
        chosen = [i for i in range(n) if top_spot(tops[i]) == tuple(record['chosen_tcp_m'][0])]
        first = min(chosen)
        # Every candidate before the chosen position and every candidate at it was screened.
        assert set(range(first)) | set(chosen) <= set(lazy['calls'])
    if pattern == 'first' and lanes == 1:
        assert lazy['calls'] == sorted(at(0))


def test_two_placements(tmp_path, tops):
    conclusions = ['CLEAR' if i % 3 else 'NOT_CONCLUSIVE' for i in range(len(tops))]
    full, lazy = run_both(tmp_path, tops, conclusions, most=2, lanes=3)
    assert lazy['kept'] == full['kept'] and len(lazy['calls']) < len(full['calls'])


def test_running_screens_of_other_placements_are_cancelled(tmp_path, tops):
    n = len(tops)
    slow = set(range(2, n))                       # every later candidate would take 3 s unless cancelled
    full, lazy = run_both(tmp_path, tops, ['CLEAR']*n, lanes=6, slow=slow, pause=.3)
    assert lazy['kept'] == full['kept']
    states = {c['index']: c['state'] for c in lazy['written']['top-grip-screening.json']['candidates']}
    assert 'CANCELLED_IN_FLIGHT_CAP_DECIDED' in states.values() and 'NOT_SEARCHED_CAP_DECIDED' in states.values()
    assert not [f for f in lazy['failures'] if 'CANCELLED' in f['reason']]      # a cancelled screen is not a failure


def test_a_target_block_is_raised(tmp_path, tops):
    p = planner(tmp_path, lanes=3)
    cands = [dict(deepcopy(c), _i=i) for i, c in enumerate(tops)]
    p.screen_candidate = fake(['NOT_CONCLUSIVE']*len(cands), [], blocked={1})
    folder = tmp_path/'x'; folder.mkdir()
    spec = p.lazy_top_screening(cands, list(range(len(cands))))
    with pytest.raises(TargetBlocked):
        p.lazy_parallel_screen(np.zeros(6), [], dict(id='b'), cands, None, folder, lambda _: None, lambda: False, [], spec)


def test_off_or_not_applicable_is_unchanged(tmp_path, tops):
    p = planner(tmp_path, lazy=False)
    assert p.lazy_top_screening(tops, list(range(len(tops)))) is None
    p = planner(tmp_path)
    assert p.lazy_top_screening([dict(contact_search={})], [0]) is None                # no top-grip candidate
    p.site['contact_search']['top_contact']['placement'].pop('max_placements')
    assert p.lazy_top_screening(tops, list(range(len(tops)))) is None                 # no cap
    p = planner(tmp_path); p.native_planning = lambda: True
    assert p.lazy_top_screening(tops, list(range(len(tops)))) is None


def test_configured_release_check_not_sent_under_observation_release_separate(tmp_path, monkeypatch):
    from types import SimpleNamespace
    p = SinglePlanner.__new__(SinglePlanner)
    p.coordinate_model = SimpleNamespace(tool=SimpleNamespace(matrix=np.eye(4)))
    p.release_pose = lambda q: list(q)
    p.release_check = lambda *a: dict(region=dict(ids=[]))
    p.object_top = lambda o: 0.
    p.cycle_policy = dict(mode='OBSERVATION_RELEASE_SEPARATE')
    sent, written = [], {}
    p.context = lambda *a, **k: dict(stage=a[4])
    p.native_call = lambda request, *a, **k: sent.append(request) or dict(native_valid=False, legacy_intersection_valid=False)
    p.loaded_start_failure = lambda result, world: 'fake'
    p.write_evidence = lambda path, value, name, **k: written.__setitem__(name, value)
    p.endpoint_precheck = lambda *a, **k: dict(conclusion='CLEAR')
    monkeypatch.setattr(planner_module, 'observation_cycle', lambda planner: planner.cycle_policy['mode'] == 'OBSERVATION_RELEASE_SEPARATE')
    box = dict(id='b', pose=np.eye(4).tolist())
    candidate = dict(tcp_pose=np.eye(4).tolist())
    p.site = {}
    out = p.screen_candidate(np.zeros(6), [], box, candidate, tmp_path)
    assert out['screen']['conclusion'] == 'CLEAR' and len(sent) == 1 and 'configured-point-rejected.json' in written
    sent.clear(); written.clear()
    p.site = dict(configured_release_point_screen=SKIP)
    out = p.screen_candidate(np.zeros(6), [], box, candidate, tmp_path)
    assert out == dict(release_supports=[], screen=dict(conclusion='CLEAR')) and not sent
    assert written['configured-point-not-run.json']['rule'] == CONFIGURED_RELEASE_SCREEN_MODE
    # Under another cycle structure the switch is not applied here (config.issues refuses it).
    monkeypatch.setattr(planner_module, 'observation_cycle', lambda planner: False)
    p.loaded_return_record_only = lambda stage: True
    p.site = dict(configured_release_point_screen=SKIP, loaded_return_collision=dict(basis='x'))
    sent.clear()
    p.screen_candidate(np.zeros(6), [], box, candidate, tmp_path)
    assert len(sent) == 1
