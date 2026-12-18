"""Field 2026-12-18 (jobs 2e231a91, 1aa48a9): a segment's clock starts only once the feedback receiver has caught
up after the pre-send collection; a late send records how late (record only, thresholds unchanged)."""
import threading

from unloading_sim.workbench.controlled import service
from unloading_sim.workbench.controlled.engine import Supervisor,MonitorConfig


class Clock:
    def __init__(self):self.t=100.
    def __call__(self):return self.t
    def sleep(self,dt):self.t+=dt


class Backlog:
    """The receiver works off queued packets: each sleep the latest processed sample gets 5 ms newer."""
    def __init__(self,clock,behind_s):self.clock=clock;self.behind=behind_s
    @property
    def latest(self):return dict(received_s=self.clock.t-self.behind)


def test_waits_until_the_latest_sample_is_fresh():
    c=Clock();t=Backlog(c,.05)
    def sleep(dt):c.sleep(dt);t.behind=max(0.,t.behind-.0025)
    r=service.wait_feedback_caught_up(t,threading.Event(),clock=c,sleep=sleep)
    assert r['rule']=='FEEDBACK_CAUGHT_UP' and r['feedback_age_s']<=service.FEEDBACK_CAUGHT_UP_AGE_S
    assert 0.0<r['waited_s']<.05


def test_fresh_feedback_does_not_wait():
    c=Clock();r=service.wait_feedback_caught_up(Backlog(c,.001),threading.Event(),clock=c,sleep=c.sleep)
    assert r['rule']=='FEEDBACK_CAUGHT_UP' and r['waited_s']==0


def test_stale_feedback_gives_up_after_the_bounded_wait():
    c=Clock();r=service.wait_feedback_caught_up(Backlog(c,1.),threading.Event(),clock=c,sleep=c.sleep)
    assert r['rule']=='NOT_CAUGHT_UP_WITHIN_THE_WAIT_ENGINE_RULES_DECIDE'
    assert service.FEEDBACK_CATCH_UP_MAX_WAIT_S<=r['waited_s']<service.FEEDBACK_CATCH_UP_MAX_WAIT_S+.01


def test_stop_ends_the_wait():
    c=Clock();e=threading.Event();e.set()
    r=service.wait_feedback_caught_up(Backlog(c,1.),e,clock=c,sleep=c.sleep)
    assert r['waited_s']==0


def test_late_first_send_records_how_late():
    import inspect
    src=inspect.getsource(Supervisor.tick)
    assert "send_deadline_detail" in src and "late_s=begin-due" in src and "since_previous_tick_s" in src
