"""top_grip_upper_arm_gate (user 2026-12-17 "顶吸时，关闭大臂门"): no upper-arm gate for a top-grip candidate."""
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import posture
from unloading_sim.workbench.single_carton.config import issues
from unloading_sim.workbench.single_carton.planner import (SegmentRejected, SinglePlanner, approach_upper_arm_gate,
                                                           gate_policy, top_grip_upper_arm_gate, upper_arm_gate_off)
from test_single_carton_face_unloading_20261128 import C3_FRONT, RELEASE, bound

GATE = dict(mode='NOT_APPLIED_TO_TOP_GRIP_CANDIDATES', basis='user 2026-12-17 test')
# C3_FRONT with the upper arm leaning 50 deg from vertical: only the upper-arm gate (45 deg in the example) rejects it.
C3_LEANING = np.radians([14.9, 50.0, -101.7, 84.6, 75.1, 0.1])
TOP = dict(contact_search=dict(top_contact=dict(grip='TOP_FACE')), precontact_pose=np.eye(4).tolist())
FRONT = dict(contact_search=dict(), precontact_pose=np.eye(4).tolist())


def test_setting_is_validated_and_needs_the_python_flow():
    c, _ = bound()
    assert top_grip_upper_arm_gate({}) is None and top_grip_upper_arm_gate(dict(top_grip_upper_arm_gate=GATE)) == GATE
    for bad in (dict(GATE, mode='OFF'), dict(GATE, basis=''), dict(GATE, extra=1), 'off'):
        with pytest.raises(ValueError, match='TOP_GRIP_UPPER_ARM_GATE_INVALID'):
            top_grip_upper_arm_gate(dict(top_grip_upper_arm_gate=bad))
    named = lambda config: [e for e in issues(config) if 'top_grip_upper_arm_gate' in e]
    assert not named(dict(c, top_grip_upper_arm_gate=GATE))
    assert named(dict(c, top_grip_upper_arm_gate=GATE, planning_module='NATIVE'))
    assert named(dict(c, top_grip_upper_arm_gate=dict(GATE, mode='X')))


def test_only_top_grip_candidates_lose_the_upper_arm_limit():
    _, policy = bound()
    on = dict(top_grip_upper_arm_gate=GATE)
    assert upper_arm_gate_off(on, TOP) and not upper_arm_gate_off(on, FRONT) and not upper_arm_gate_off({}, TOP)
    loose = gate_policy(on, policy, TOP)
    assert 'upper_arm_max_from_vertical_deg' not in loose and loose == {k: v for k, v in policy.items()
                                                                          if k != 'upper_arm_max_from_vertical_deg'}
    assert gate_policy(on, policy, FRONT) is policy and gate_policy({}, policy, TOP) is policy and gate_policy(on, None, TOP) is None
    # The other gates stay: a leaning configuration is still checked for facing and wrist cluster.
    assert posture.goal_violation(policy, C3_LEANING, RELEASE)['gate'] == 'UPPER_ARM_GATE'
    assert posture.goal_violation(loose, C3_LEANING, RELEASE) is None
    assert posture.goal_violation(dict(loose, wrist_cluster='DOWN'), C3_FRONT, C3_FRONT)['gate'] == 'WRIST_CLUSTER_GATE'


def test_endpoint_screen_gate_keeps_every_branch_of_a_top_grip_and_records_the_rest():
    _, policy = bound()
    branches = [list(C3_FRONT), list(C3_LEANING)]
    on = dict(top_grip_upper_arm_gate=GATE)
    kept, entry = approach_upper_arm_gate({}, policy, TOP, branches, C3_FRONT)          # switch off: as before
    removed = posture.upper_arm_gate(policy, branches, C3_FRONT)[1]
    assert kept == [list(C3_FRONT)] and entry == dict(stage='approach_upper_arm_gate', max_from_vertical_deg=45.0,
                                                      removed=removed, kept=1, conclusion='GATE_APPLIED')
    assert list(entry) == ['stage', 'max_from_vertical_deg', 'removed', 'kept', 'conclusion']    # record unchanged
    assert approach_upper_arm_gate(on, policy, FRONT, branches, C3_FRONT) == (kept, entry)      # front grip: as before
    kept, entry = approach_upper_arm_gate(on, policy, TOP, branches, C3_FRONT)
    assert kept == branches and entry['conclusion'] == 'NOT_APPLIED_TOP_GRIP_CANDIDATE' and entry['kept'] == 2
    assert entry['would_have_removed'] == removed and len(removed) == 1
    assert approach_upper_arm_gate(on, {k: v for k, v in policy.items() if k != 'upper_arm_max_from_vertical_deg'},
                                   TOP, branches, C3_FRONT) == (branches, None)
    assert approach_upper_arm_gate(on, None, TOP, branches, C3_FRONT) == (branches, None)


class Stop(Exception):
    pass


def chain(tmp_path, site, candidate):
    """(stages planned, evidence written) of _plan_candidate_chain's pose-goal approach ending at C3_LEANING; the
    contact stage stops the chain, a rejected approach raises SegmentRejected."""
    _, policy = bound()
    calls, written = [], []

    def plan(context, goal, stage, *a, **k):
        calls.append(stage)
        if stage == 'contact':
            raise Stop()
        return dict(prepared=dict(points=[dict(q=list(RELEASE)), dict(q=list(C3_LEANING))]))
    stub = SimpleNamespace(site=site, posture_policy=policy, context=lambda *a, **k: {},
                           write_evidence=lambda path, value, name, **k: written.append((path.name, value)))
    with pytest.raises(Stop):
        SinglePlanner._plan_candidate_chain(stub, RELEASE, [], {}, candidate, tmp_path, dict(screen=dict(conclusion='NOT_CONCLUSIVE')),
                                            lambda *_: None, None, [None], None, False, None, None, plan, None, 1.0, np.eye(4), [], None)
    return calls, written


def test_pose_goal_approach_of_a_top_grip_is_not_rejected_by_the_upper_arm(tmp_path):
    on = dict(top_grip_upper_arm_gate=GATE)
    for site, candidate in (({}, TOP), (on, FRONT)):
        with pytest.raises(SegmentRejected) as e:
            chain(tmp_path, site, candidate)
        assert 'POSE_GOAL_POSTURE_GATE_REJECTED' in str(e.value) and 'UPPER_ARM_GATE' in str(e.value)
    calls, written = chain(tmp_path, on, TOP)
    assert calls == ['approach', 'contact']                                  # went on to the contact stage
    (name, value), = written
    assert name == 'approach-upper-arm-gate-not-applied.json' and value['would_have_rejected']['gate'] == 'UPPER_ARM_GATE'
    assert value['status'] == 'RECORD_ONLY_TOP_GRIP_CANDIDATE'
