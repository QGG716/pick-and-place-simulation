"""User decision 2026-12-01 "以后若是吸附不成功，只记录但不停下，把完整的流程走完".

Fake devices and a controlled clock (from test_single_carton_cycle): never
opens a serial/SDK connection, moves hardware or writes a valve.
"""
import pytest
from test_single_carton_cycle import Clock, Robot, Vacuum
from unloading_sim.workbench.single_carton.cycle import (Cycle, grip_failure_policy, GRIP_FAILURE_MODE,
                                                          GRIP_FAILED_RESULT)

POLICY = dict(mode=GRIP_FAILURE_MODE, basis='user 2026-12-01 test')


def make(policy=POLICY, audit='PASS'):
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock); records = []
    config = dict(grip_below_kpa=-60., hold_below_kpa=-30., release_above_kpa=-10., grip_dwell_s=1., release_dwell_s=1.,
                  grip_timeout_s=3., release_timeout_s=3., max_age_s=3.)
    cycle = Cycle(robot, vacuum, config, lambda **e: records.append(e), lambda *a: None, lambda *a: None, clock,
                  grip_failure=grip_failure_policy(dict(grip_failure_policy=policy)))
    segments = [dict(stage=s, package=dict(prepared=dict(points=[dict(q=[0.]*6), dict(q=[.01*(i+1) if i != 3 else 0.]*6)])))
                for i, s in enumerate(['approach', 'contact', 'detach', 'return'])]
    plan = dict(full_path_validated=True, segments=segments, q_start=[0.]*6)
    if audit is not None:   # task P2-11 (2026-12-02): the plan's supplementary empty-path audit
        plan['grip_failure_empty_audit'] = dict(conclusion=audit)
    cycle.ready('one-box', plan)
    return cycle, clock, robot, vacuum, records


def to_vacuum(x):
    c, t, r, v, _ = x
    c.start(); r.finish(); c.tick(); r.finish(); c.tick()
    assert c.state == 'ESTABLISH_VACUUM' and v.commands == ['grip']
    return x


def test_grip_timeout_is_recorded_valve_released_then_full_flow_runs_empty():
    c, t, r, v, events = to_vacuum(make())
    v.kpa = -3.; t.step(3.1); c.tick()
    assert c.state == 'GRIP_FAILED_RELEASE' and v.commands == ['grip', 'release'] and len(r.calls) == 2
    assert any(e['kind'] == 'grip_failure_recorded' for e in events)
    # nothing moves until the release rule held at the contact pose
    t.step(.1); c.tick(); assert c.state == 'GRIP_FAILED_RELEASE' and len(r.calls) == 2
    t.step(1.01); c.tick(); assert c.state == 'DETACH' and not v.holding and len(r.calls) == 3
    # weak pressure during the loaded segments is not a holding loss now
    r.finish(); c.tick(); assert c.state == 'RETURN_LOADED'
    r.finish(); c.tick(); assert c.state == 'RELEASE' and v.commands == ['grip', 'release', 'release']
    t.step(.1); c.tick(); t.step(1.01); c.tick()
    assert c.state == 'COMPLETE' and events[-1]['result'] == GRIP_FAILED_RESULT
    assert not c.physical_complete and c.status()['grip_failed'] is True
    assert c.status()['physical_result'] == 'NOT_COMPLETE'


def test_release_not_confirmed_after_grip_failure_still_stops_holding():
    c, t, r, v, _ = to_vacuum(make())
    v.kpa = -40.; t.step(3.1); c.tick(); assert c.state == 'GRIP_FAILED_RELEASE'
    t.step(1.); c.tick(); t.step(2.2); c.tick()
    assert c.state == 'STOPPING' and v.holding and len(r.calls) == 2


def test_successful_grip_unchanged_and_holding_loss_still_stops():
    c, t, r, v, _ = to_vacuum(make())
    v.kpa = -65.; t.step(.1); c.tick(); t.step(1.01); c.tick(); assert c.state == 'DETACH' and not c.grip_failed
    v.kpa = -20.; c.tick(); assert c.state == 'STOPPING' and v.holding


def test_absent_or_stop_policy_keeps_the_stop():
    for policy in (None, dict(mode='STOP')):
        c, t, r, v, _ = to_vacuum(make(policy))
        t.step(3.1); c.tick(); assert c.state == 'STOPPING' and v.commands == ['grip']


@pytest.mark.parametrize('value', [dict(mode='X', basis='b'), dict(mode=GRIP_FAILURE_MODE), 'on'])
def test_policy_invalid(value):
    with pytest.raises(ValueError):
        grip_failure_policy(dict(grip_failure_policy=value))


# -- continuous job: a grip-failed round carries nothing ------------------------
import threading
import test_continuous_job as T
from unloading_sim.workbench.continuous import job as J


class GripCycle(T.FakeCycle):
    def __init__(self, grip_failed):
        super().__init__('COMPLETE')
        self.grip_failed = grip_failed

    def status(self):
        return dict(super().status(), grip_failed=self.grip_failed)


def manager(frames, failed_rounds):
    m = T.FakeManager(frames)

    def execute():
        m.executed += 1
        m.cycle = GripCycle(m.executed in failed_rounds)
        threading.Timer(0.01, m.cycle.tick).start()
    m.execute = execute
    return m


def test_grip_failed_round_is_not_counted_as_a_carton(tmp_path):
    m = manager([T.frame(0, 1), T.frame(0, 1), T.frame(1)], failed_rounds={1})
    job = J.ContinuousJob(m, T.config(tmp_path, max_cartons=2))
    status = T.run(job)
    assert status['end']['reason'] == 'CARTON_COUNT_REACHED'
    assert m.executed == 3 and status['completed'] == 2 and status['grip_failed_rounds'] == 1
    assert [r['grip_failed'] for r in status['rounds']] == [True, False, False]


def test_consecutive_grip_failures_end_the_job(tmp_path):
    m = manager([T.frame(0)] * 5, failed_rounds={1, 2, 3, 4, 5})
    job = J.ContinuousJob(m, T.config(tmp_path, max_cartons=2))
    status = T.run(job)
    assert status['end']['reason'] == 'GRIP_FAILED_REPEATEDLY'
    assert m.executed == J.MAX_CONSECUTIVE_GRIP_FAILURES and status['completed'] == 0
