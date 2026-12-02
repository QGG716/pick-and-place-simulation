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
