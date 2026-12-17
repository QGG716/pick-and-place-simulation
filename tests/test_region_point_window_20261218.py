"""2026-12-18 (user 2026-12-17 "开始改…2、3、5", item 5: the release-point screen took 26.7 s for 188 points on the
layer-5 left carton of job ec31040a): release_region_point_dispatch IN_ORDER_WINDOW screens the points as workers free
up instead of in batches that wait for their slowest point, and uses the results in point order - the same rows, the
same chosen point, the same planned points and the same release_side_cache contents as the batches."""
import threading
import time
from copy import deepcopy

import numpy as np
import pytest

from test_observation_release_separate_20261202 import POLICY, RELEASE, FakeRegionPlanner, transfer
from unloading_sim.workbench.single_carton import cycle_structure as cs
from unloading_sim.workbench.single_carton import release_pose as rp
from unloading_sim.workbench.single_carton.config import ROOT, issues, load
from unloading_sim.workbench.single_carton.planner import (REGION_POINT_DISPATCH_MODE, DetachAuditRejected, SinglePlanner,
                                                            release_region_point_dispatch)
from unloading_sim.workbench.single_carton.release_side import ReleaseSideCache, SpeculativeView

ON = dict(mode=REGION_POINT_DISPATCH_MODE, basis='user 2026-12-17 开始改 item 5', batches_first=0)   # ahead from point 1
DEFAULT = dict(mode=REGION_POINT_DISPATCH_MODE, basis='user 2026-12-17 开始改 item 5')                  # batches_first 4
SIDE = dict(mode='ONCE_PER_JOB', basis='test', return_j6_tolerance_deg=10., return_start_tolerance_deg=1., store='side.json')
NO_WITHDRAW = dict(POLICY, withdraw='NONE', withdraw_basis='test')
POINTS = rp.region_points(RELEASE)


class WindowFake(FakeRegionPlanner):
    """FakeRegionPlanner on several workers: transfer lines take ``delays`` seconds, a client never serves two
    requests at once and no screen runs while a point is planned (both recorded in ``overlaps``)."""

    def __init__(self, window, delays=None, return_blocked=(), side=None, no_withdraw=False, detach_rejected_after=None,
                 setting=ON, screen_minimum=(), **k):
        super().__init__(**k)
        self.screen_minimum = set(screen_minimum)   # points whose transfer line keeps only the minimum layout clearance
        self.site = dict(release_region_point_dispatch=setting) if window else {}
        if no_withdraw:
            self.cycle_policy = cs.settings(dict(cycle_structure=NO_WITHDRAW))
        self.delays, self.return_blocked, self.side = dict(delays or {}), set(return_blocked), side
        self.lock = threading.Lock(); self.busy = {}; self.overlaps = []; self.planning = False; self.calls = 0
        self.detach_rejected_after = detach_rejected_after; self.stopped = []

    def release_side(self):
        return self.side

    def payload_layout_verdict(self, prepared, context):
        if self.point_of(prepared['points'][-1]['q']) in self.screen_minimum:
            return dict(status='MINIMUM_ONLY', min_lower_bound_m=.01, nearest=None)
        return None

    def segment_audit_rejection(self, extraction):
        return 'DETACH_AUDIT_FAILED_TEST' if self.detach_rejected_after is not None and len(self.planned) >= self.detach_rejected_after else None

    def joint_line_check(self, context, a, b, folder, name, cancelled=None, client=None):
        with self.lock:
            if self.busy.get(client):
                self.overlaps.append(('same client', client, name))
            if self.planning:
                self.overlaps.append(('while planning', name))
            self.busy[client] = True; self.calls += 1
        try:
            if context['stage'] == 'return_empty':
                self.lines.append(name)
                bad = self.point_of(a) in self.return_blocked
                return dict(clear=not bad, conclusion='REJECTED' if bad else 'PASS', failure=dict(pair=['link_3', 'x']) if bad else None)
            end = time.monotonic() + self.delays.get(self.point_of(b), 0.)
            while time.monotonic() < end:
                if cancelled is not None and cancelled():
                    with self.lock:
                        self.stopped.append(self.point_of(b))
                    raise RuntimeError('CANCELLED')     # a resident worker's cancelled request (MoveItUnavailable)
                time.sleep(.005)
            return super().joint_line_check(context, a, b, folder, name, cancelled, client)
        finally:
            with self.lock:
                self.busy[client] = False

    def plan(self, *a, **k):
        with self.lock:
            self.planning = True
            if any(self.busy.values()):
                self.overlaps.append(('screen running at planning',))
        try:
            return super().plan(*a, **k)
        finally:
            with self.lock:
                self.planning = False


def extraction_transfer(fake, tmp_path, clients):
    """transfer() with an extraction, so detach_failed consults segment_audit_rejection."""
    pre = np.eye(4); pre[0, 3] = .06
    candidate = dict(tcp_pose=np.eye(4).tolist(), precontact_pose=pre.tolist(),
                     face=dict(normal=[1., 0, 0], center_m=[0., 0, 0], u=[0., 1, 0], v=[0., 0, 1]))
    box = dict(id='b', pose=np.eye(4).tolist(), size_m=[.1, .1, .1], corners_m=[[0., 0, 0]] * 8)
    floor = np.eye(4); floor[2, 3] = -1.
    world = [dict(id='b', pose=np.eye(4).tolist(), size=[.1, .1, .1], category='carton'),
             dict(id='floor', pose=floor.tolist(), size=[4., 4., .02], category='workspace_boundary')]
    r = dict(attachment=np.eye(4), actual=np.eye(4), rejected=[], region_tried=[])
    seg = SinglePlanner.region_transfer(fake, [0.] * 6, [0.] * 6, r, 'OUTWARD', world, box, candidate, tmp_path,
                                        lambda text: None, None, fake.plan, 1., None, [], clients=clients, extraction=dict(record='x'))
    return seg, r


def outcome(fake, seg, r):
    region = r.get('release_region') or {}
    return dict(chosen=None if seg is None else region['chosen']['point'], planned=list(fake.planned),
                tried=[(t['point'], t['reason']) for t in r['region_tried']], rejected=r['rejected'],
                rows=[{k: v for k, v in x.items()} for x in (region.get('screened') or [])])


def both(tmp_path, clients=3, **k):
    out = {}
    for window in (False, True):
        fake = WindowFake(window, **deepcopy(k))
        folder = tmp_path/('w' if window else 'b'); folder.mkdir()
        seg, r = transfer(fake, folder, clients=[f'c{i}' for i in range(clients)])
        out[window] = (fake, outcome(fake, seg, r), r)
    return out


def test_setting_and_config():
    assert release_region_point_dispatch({}) is None and release_region_point_dispatch(dict(release_region_point_dispatch=ON)) == ON
    assert release_region_point_dispatch(dict(release_region_point_dispatch=DEFAULT)) == DEFAULT
    for bad in (dict(ON, mode='X'), dict(ON, basis=''), dict(ON, extra=1), 'on', dict(ON, batches_first=-1),
                dict(ON, batches_first=True), dict(ON, batches_first=1.5)):
        with pytest.raises(ValueError, match='RELEASE_REGION_POINT_DISPATCH_INVALID'):
            release_region_point_dispatch(dict(release_region_point_dispatch=bad))
    c = load(ROOT/'configs/workbench/single_carton.example.json')
    mine = lambda cfg: [e for e in issues(cfg) if 'release_region_point_dispatch' in e]
    assert not mine(dict(c, release_region_point_dispatch=ON))
    assert mine(dict(c, release_region_point_dispatch=ON, planning_module='NATIVE'))
    assert mine(dict(c, release_region_point_dispatch=dict(ON, mode='X')))


@pytest.mark.parametrize('blocked,delays', [
    (set(POINTS[:7]), {POINTS[1]: .15, POINTS[4]: .1}),             # chosen at point 7: the window runs ahead
    (set(POINTS[:4]) | {POINTS[5]}, {POINTS[2]: .1}),
    (set(POINTS), {POINTS[3]: .05}),                                 # no point passes
])
def test_same_rows_chosen_point_and_plans_as_the_batches(tmp_path, blocked, delays):
    out = both(tmp_path, blocked=blocked, delays=delays)
    assert out[True][1] == out[False][1]
    fake, _, r = out[True]
    assert not fake.overlaps
    assert r.get('release_region', {}).get('point_dispatch', {}).get('mode', REGION_POINT_DISPATCH_MODE) == REGION_POINT_DISPATCH_MODE


def test_a_rejected_plan_goes_on_with_the_next_point_in_order(tmp_path):
    out = both(tmp_path, blocked={POINTS[0], POINTS[2]}, plan_fails={POINTS[1], POINTS[3]}, minimum={POINTS[4]},
               delays={POINTS[1]: .1, POINTS[5]: .05})
    assert out[True][1] == out[False][1] and out[True][1]['chosen'] == list(POINTS[5])
    assert out[True][1]['planned'] == [POINTS[1], POINTS[3], POINTS[4], POINTS[5]]
    assert not out[True][0].overlaps


def test_the_window_is_faster_with_slow_points(tmp_path):
    delays = {p: .12 for p in POINTS[:12]}
    walls = {}
    for window in (False, True):
        fake = WindowFake(window, blocked=set(POINTS[:12]), delays={p: (.12 if i % 3 == 0 else 0.) for i, p in enumerate(POINTS[:12])})
        folder = tmp_path/str(window); folder.mkdir()
        started = time.monotonic()
        seg, r = transfer(fake, folder, clients=['a', 'b', 'c'])
        walls[window] = time.monotonic() - started
        assert r['release_region']['chosen']['point'] == list(POINTS[12])
    assert walls[True] < walls[False] * .8


def test_return_line_flag_read_as_its_batch(tmp_path):
    """Point 1's plan fails after it passed by the return-line store: the batches screen later batches with the flag set
    (full return line); a point screened ahead with the flag unset is screened again."""
    out = {}
    for window in (False, True):
        side = ReleaseSideCache(tmp_path/f'side{window}.json', SIDE, 'd')
        for p in (POINTS[1], POINTS[4]):
            side.store_return_line([1., p[0], p[1], 0, 0, 0], [0.] * 6)
        fake = WindowFake(window, blocked={POINTS[0], POINTS[2], POINTS[3]}, plan_fails={POINTS[1]}, return_blocked={POINTS[4]},
                          side=side, no_withdraw=True, delays={POINTS[1]: .2})
        folder = tmp_path/f'f{window}'; folder.mkdir()
        seg, r = transfer(fake, folder, clients=['a', 'b', 'c'])
        out[window] = (outcome(fake, seg, r), r, fake)
    assert out[True][0] == out[False][0]
    assert out[True][0]['chosen'] == list(POINTS[5])                  # point 4: full return line (flag set), rejected
    # points 4-6 (batch 2) were screened ahead with the flag unset and read it: screened again (6 as point 5's batch-mate)
    assert out[True][1]['release_region']['point_dispatch']['rescreened'] == [4, 5, 6]
    assert not out[True][2].overlaps


def test_detach_audit_rejection_at_a_batch_start(tmp_path):
    results = {}
    for window in (False, True):
        fake = WindowFake(window, blocked={POINTS[0], POINTS[2]}, plan_fails={POINTS[1]}, detach_rejected_after=1, delays={POINTS[1]: .1})
        folder = tmp_path/str(window); folder.mkdir()
        with pytest.raises(DetachAuditRejected):
            extraction_transfer(fake, folder, ['a', 'b', 'c'])
        results[window] = list(fake.planned)
    assert results[True] == results[False] == [POINTS[1]]


def test_speculative_view_keeps_stores_until_commit(tmp_path):
    cache = ReleaseSideCache(tmp_path/'s.json', SIDE, 'd')
    goal = np.eye(4); goal[:3, 3] = [-.1, -.3, .2]
    tcp = lambda q: goal
    lower, upper = -np.full(6, 4.), np.full(6, 4.)
    view = SpeculativeView(cache)
    assert view.solutions(goal, tcp, lower, upper) == []
    view.store(goal, [[0., .1, .2, .3, .4, .5]])
    assert view.solutions(goal, tcp, lower, upper) == [[0., .1, .2, .3, .4, .5]]     # read back by its own later option
    assert cache.ik == {} and cache.counts['ik_solved'] == 0                         # nothing in the shared store yet
    direct = ReleaseSideCache(tmp_path/'t.json', SIDE, 'd')
    direct.solutions(goal, tcp, lower, upper); direct.store(goal, [[0., .1, .2, .3, .4, .5]]); direct.solutions(goal, tcp, lower, upper)
    view.commit()
    assert cache.ik == direct.ik and cache.counts == direct.counts
    other = SpeculativeView(cache)
    other.store(goal, [[1.] * 6])
    assert cache.ik == direct.ik                                                     # never taken: no trace


def test_early_pass_stops_screens_beyond_its_batch_and_is_not_slower(tmp_path):
    """Point 1 passes while slow points after its batch run ahead: they are stopped before point 1 is planned (the
    batches had not started them); the window is not slower than the batches (job 5f4f17a7 replay before this fix:
    region 3.9 -> 5.5 s)."""
    slow = {p: .4 for p in POINTS[4:10]}
    walls, outs = {}, {}
    for window in (False, True):
        fake = WindowFake(window, blocked={POINTS[0]}, delays={**slow, POINTS[1]: .15})
        folder = tmp_path/str(window); folder.mkdir()
        started = time.monotonic()
        seg, r = transfer(fake, folder, clients=['a', 'b', 'c'])
        walls[window] = time.monotonic() - started
        outs[window] = outcome(fake, seg, r)
        if window:
            d = r['release_region']['point_dispatch']
            assert d['stopped_ahead'] and set(d['stopped_ahead']) <= {4, 5, 6, 7, 8, 9}
            assert fake.stopped and not fake.overlaps
    assert outs[True] == outs[False] and outs[True]['chosen'] == list(POINTS[1])
    assert walls[True] < walls[False] + .1


def test_stopped_points_are_screened_again_when_the_plan_fails(tmp_path):
    """Point 1 passes, its plan fails: the points stopped beyond its batch are screened again in order and the
    results are those of the batches."""
    out = both(tmp_path, blocked={POINTS[0], POINTS[2], POINTS[3], POINTS[4], POINTS[5]}, plan_fails={POINTS[1]},
               delays={**{p: .3 for p in POINTS[4:8]}, POINTS[1]: .1})
    assert out[True][1] == out[False][1] and out[True][1]['chosen'] == list(POINTS[6])
    fake, _, r = out[True]
    assert fake.stopped and not fake.overlaps
    assert r['release_region']['point_dispatch']['stopped_ahead']


def test_default_screens_the_first_batches_as_before(tmp_path):
    """batches_first 4 (default): points 1-12 one batch at a time (nothing ahead, nothing stopped); from point 13 on ahead.
    Same results either way."""
    for chosen, ahead in ((7, False), (16, True)):
        out = {}
        for window in (False, True):
            fake = WindowFake(window, setting=DEFAULT, blocked=set(POINTS[:chosen]), delays={POINTS[1]: .1, POINTS[chosen]: .1})
            folder = tmp_path/f'{chosen}-{window}'; folder.mkdir()
            seg, r = transfer(fake, folder, clients=['a', 'b', 'c'])
            out[window] = (outcome(fake, seg, r), r)
        assert out[True][0] == out[False][0] and out[True][0]['chosen'] == list(POINTS[chosen])
        d = out[True][1]['release_region']['point_dispatch']
        assert d['batches_first'] == 4
        if not ahead:
            assert not d['stopped_ahead'] and not d['speculative_not_used']
        else:
            assert d['speculative_not_used'] or d['stopped_ahead']
            assert all(p > 12 for p in d['speculative_not_used'] + d['stopped_ahead'])


def test_a_minimum_clearance_point_rejected_for_the_kept_fallback_stops_nothing(tmp_path):
    """Point 1 plans with the minimum layout clearance only (kept as the fallback); point 5's transfer line keeps only the
    minimum clearance, so take() rejects it without planning: the screens of points 7 and 8 running then go on."""
    k = dict(blocked=set(POINTS[:12]) - {POINTS[1], POINTS[5]}, minimum={POINTS[1]}, screen_minimum={POINTS[5]},
             delays={POINTS[7]: .3, POINTS[8]: .3}, setting=dict(ON, batches_first=1))   # ahead from point 4
    out = both(tmp_path, **k)
    assert out[True][1] == out[False][1] and out[True][1]['chosen'] == list(POINTS[12])
    rows = {tuple(x['point']): x for x in out[True][1]['rows']}
    assert rows[POINTS[1]]['result'] == 'MINIMUM_LAYOUT_CLEARANCE_KEPT_AS_FALLBACK'
    assert rows[POINTS[5]]['reason'] == 'TRANSFER_LINE_LAYOUT_CLEARANCE_MINIMUM_ONLY_FALLBACK_ALREADY_KEPT'
    stopped = out[True][2]['release_region']['point_dispatch']['stopped_ahead']
    assert all(p > 12 for p in stopped), stopped     # only beyond the chosen point's batch, none at point 5
    assert POINTS[7] not in out[True][0].stopped and POINTS[8] not in out[True][0].stopped
    assert not out[True][0].overlaps
