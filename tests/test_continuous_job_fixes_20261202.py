"""Tasks P1-2 / P1-5 (2026-12-02): continuous job plan-expiry retry after the
first round and the receiver clearing wait measured from the confirmed release.
Fakes only: no device, no motion, no valve command."""
import json

from unloading_sim.workbench.continuous import job as J
from test_continuous_job import FakeManager, FakeCycle, frame, config, run, events


class RealisticManager(FakeManager):
    """Like TaskManager: a new plan brings a new, not yet executed cycle."""
    def prepare_plan(self, selected):
        super().prepare_plan(selected)
        self.cycle = FakeCycle()
        self.cycle.state = 'PLAN_READY'


def test_plan_expiry_in_round_two_reobserves_without_between_rounds_again(tmp_path):
    m = RealisticManager([frame(0, 1), frame(1), frame(1)], expire={2})
    job = J.ContinuousJob(m, config(tmp_path, max_cartons=2))
    status = run(job)
    assert status['end']['reason'] == 'CARTON_COUNT_REACHED', status['end']
    assert status['completed'] == 2 and m.executed == 2 and m.observed == 3
    kinds = [e['kind'] for e in events(job)]
    assert kinds.count('plan_expired_reobserve') == 1
    assert kinds.count('receiver_clearing') == 1          # the release wait is not repeated
    assert [r['round'] for r in status['rounds']] == [1, 2]


def test_plan_expiry_repeated_beyond_limit_still_ends_the_job(tmp_path):
    m = RealisticManager([frame(0, 1)] + [frame(1)] * 8, expire={2, 3, 4, 5, 6, 7, 8})
    job = J.ContinuousJob(m, config(tmp_path, max_cartons=3))
    limit = job.settings['max_plan_expiries']
    status = run(job)
    assert status['end']['reason'] == 'PLAN_EXPIRED_REPEATEDLY', status['end']
    assert m.executed == 1 and m.observed == 2 + limit
    assert [e['kind'] for e in events(job)].count('plan_expired_reobserve') == limit + 1


# -- P1-5: clearing wait from the confirmed release -----------------------------
class Clock:
    """Fake monotonic clock: every reading advances 0.05 s."""
    def __init__(self):
        self.t = 100.
    def __call__(self):
        self.t += .05
        return self.t


class ReleasedEarly(FakeCycle):
    """Separated cycle: the release was confirmed ``age`` seconds before it ended."""
    def __init__(self, age, grip_failed=False):
        super().__init__()
        self.age = age; self.grip_failed = grip_failed
    def status(self):
        return dict(super().status(), release_confirmed=True, release_confirmed_age_s=self.age, grip_failed=self.grip_failed)


class SeparatedManager(FakeManager):
    def __init__(self, frames, age, grip_failed=False, **kw):
        super().__init__(frames, **kw); self.age = age; self.grip_failed = grip_failed
    def execute(self):
        import threading
        self.executed += 1
        self.cycle = ReleasedEarly(self.age, self.grip_failed)
        threading.Timer(0.01, self.cycle.tick).start()


def clearing(job):
    return [e for e in events(job) if e['kind'] == 'receiver_clearing']


def run_clearing(tmp_path, age, grip_failed=False):
    m = SeparatedManager([frame(0, 1), frame(1)], age, grip_failed)
    cfg = config(tmp_path, max_cartons=2, receiver_clearing=dict(mode='USER_CONFIRMED_SELF_CLEARING', clearing_time_s=3, basis='test'))
    job = J.ContinuousJob(m, cfg, clock=Clock())
    J.ContinuousJob.POLL_S = 0.0005
    job.start(); job.thread.join(10)
    assert not job.running
    return job, clearing(job)


def test_release_9s_before_cycle_end_needs_no_extra_wait(tmp_path):
    job, (event,) = run_clearing(tmp_path, 9.)
    assert event['wait_origin'] == 'RELEASE_CONFIRMED' and event['waited_s'] < .2
    assert event['release_confirmed_age_s'] == 9.


def test_release_1s_before_cycle_end_waits_the_remaining_2s(tmp_path):
    job, (event,) = run_clearing(tmp_path, 1.)
    assert event['wait_origin'] == 'RELEASE_CONFIRMED' and 1.8 <= event['waited_s'] <= 2.2


def test_grip_failed_round_keeps_the_wait_from_cycle_end(tmp_path):
    job, events_ = run_clearing(tmp_path, 9., grip_failed=True)
    assert events_ and events_[0]['wait_origin'] == 'CYCLE_TERMINAL' and 2.8 <= events_[0]['waited_s'] <= 3.2
