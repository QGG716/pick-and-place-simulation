"""Task P2-11 (2026-12-02): after a grip failure the cycle continues empty only
when the plan's supplementary audit (tool empty, target still at its measured
pose) passed; otherwise it stops confirmed at the contact pose. Fakes only."""
from types import SimpleNamespace

import pytest

from test_grip_failure_record_and_continue_20261201 import make, to_vacuum
from unloading_sim.workbench.single_carton.planner import SinglePlanner, SegmentRejected


def fail_grip(audit):
    c, t, r, v, events = to_vacuum(make(audit=audit))
    v.kpa = -3.; t.step(3.1); c.tick()
    assert c.state == 'GRIP_FAILED_RELEASE'
    t.step(.1); c.tick(); t.step(1.01); c.tick()
    return c, r, v, events


@pytest.mark.parametrize('audit', ['REJECTED', None])
def test_without_a_passed_audit_the_round_stops_without_further_motion(audit):
    c, r, v, events = fail_grip(audit)
    assert c.state == 'FAILED' and len(r.calls) == 2                     # approach and contact only
    assert 'GRIP_FAILED_EMPTY_CONTINUE_NOT_AUDITED' in c.reason
    assert not v.holding and c.status()['holding'] is False
    stop = [e for e in events if e.get('kind') == 'grip_failed_stop_empty_path_not_audited']
    assert stop and stop[0]['audit_conclusion'] == audit and stop[0]['next'] == 'OPERATOR_RESET_TO_START'


def test_passed_audit_continues_empty_and_records_it_as_empty():
    c, r, v, events = fail_grip('PASS')
    assert c.state == 'DETACH' and len(r.calls) == 3
    moved = [e for e in events if e.get('to') == 'DETACH' or e.get('state') == 'DETACH']
    assert moved and moved[-1].get('load_state') == 'EMPTY_CONTINUE_GRIP_NOT_CONFIRMED'
    assert c.status()['load_state'] == 'EMPTY_CONTINUE_GRIP_NOT_CONFIRMED'


def planner(reject=None):
    contexts = []

    def context(q, world, box, candidate, stage, attachment=None, supports=()):
        ctx = dict(stage=stage, attachment=attachment, world=world, q=q)
        contexts.append(ctx); return ctx

    def sent_check(segment, folder, progress, cancelled=None, workers=None):
        if reject == segment['record']:
            raise SegmentRejected(segment['stage'], segment['stage']+':SENT_PATH_REJECTED:{}')
        segment['evidence'] = dict(sent_path_collision='PASS')
        return segment
    s = SimpleNamespace(site=dict(grip_failure_policy=dict(mode='RECORD_RELEASE_AND_CONTINUE_EMPTY', basis='b')),
                        context=context, sent_check=sent_check, write_evidence=lambda *a, **k: None)
    return s, contexts


def segments(stages):
    return [dict(stage=st, prepared=dict(collision_path=[[float(i)]*6, [float(i)+.1]*6])) for i, st in enumerate(stages)]


def test_supplementary_audit_uses_contact_rules_at_detach_and_no_attachment():
    s, contexts = planner()
    world = [dict(id='target'), dict(id='layout')]
    out = SinglePlanner.grip_failure_empty_audit(s, world, dict(id='target'), {}, segments(['approach', 'contact', 'detach', 'transfer', 'return_empty']), None)
    assert out['conclusion'] == 'PASS' and out['rule'] == 'AUDIT_ONLY_NO_REPLANNING'
    assert [(r['stage'], r['rules']) for r in out['segments']] == [('detach', 'withdraw'), ('transfer', 'return_empty'), ('return_empty', 'return_empty')]
    assert all(c['attachment'] is None and c['world'] is world for c in contexts)   # target stays at its measured pose


def test_supplementary_audit_rejection_is_the_conclusion_not_a_plan_failure():
    s, contexts = planner(reject='grip-failure-empty-return')
    out = SinglePlanner.grip_failure_empty_audit(s, [], dict(id='target'), {}, segments(['approach', 'contact', 'detach', 'return']), None)
    assert out['conclusion'] == 'REJECTED' and out['segments'][-1]['result'] == 'REJECTED'
    assert 'SENT_PATH_REJECTED' in out['segments'][-1]['reason']
