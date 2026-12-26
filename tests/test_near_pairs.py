"""adaptive_near_pairs: option validation and the request field (2026-12-26). Native cases: m710_clearance_test adaptive."""
from types import SimpleNamespace

import pytest

from unloading_sim.workbench.single_carton import near_pairs as np_

ON = dict(adaptive_near_pairs=dict(within_m=.05, basis='test'), adaptive_constraints='PER_BODY')


def test_option():
    assert np_.fields({}) == {} and np_.fields(None) == {} and np_.fields(ON) == dict(adaptive_near_pair_m=.05)
    assert np_.config_issues({}) == [] and np_.config_issues(ON) == []
    assert np_.config_issues(dict(ON, adaptive_constraints='PER_GROUP')) and np_.config_issues(dict(ON, planning_module='NATIVE'))


@pytest.mark.parametrize('value', [dict(within_m=.001, basis='x'), dict(within_m=1, basis='x'), dict(within_m=float('nan'), basis='x'),
                                   dict(within_m=.01, basis=' '), dict(within_m=.01), dict(within_m=.01, basis='x', extra=1), 'ON'])
def test_invalid_option_is_reported(value):
    assert np_.config_issues(dict(ON, adaptive_near_pairs=value))


@pytest.mark.parametrize('audit', ['ADAPTIVE', 'ADAPTIVE_CONTACT', 'SAMPLED'])
@pytest.mark.parametrize('on', [False, True])
def test_request_field_only_with_an_adaptive_audit(audit, on):
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    planner = SimpleNamespace(site=dict(ON) if on else dict(adaptive_constraints='PER_BODY'), audit_method=lambda context: audit)
    check, _ = SinglePlanner.joint_line_request(planner, dict(stage='approach'), [0.]*6, [1.]*6)
    assert ('adaptive_near_pair_m' in check) == (on and audit != 'SAMPLED')


@pytest.mark.parametrize('on', [False, True])
def test_blend_screen_uses_the_per_body_audit_with_near_pairs(on, tmp_path):
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    seen = []
    planner = SimpleNamespace(site=dict(ON if on else {}, via_blend={}),
                              limits=SimpleNamespace(arrays=lambda: (None, None, [1.]*6, [1.]*6)), audit_method=lambda context: 'ADAPTIVE',
                              native_call=lambda check, *a: seen.append(check) or dict(native_valid=False, path_failure=dict(reason='X')))
    import unloading_sim.workbench.single_carton.via_blend as vb
    original = vb.policy
    vb.policy = lambda site: dict(mode='X', fractions=[.4])
    try:
        assert SinglePlanner.blend_via_path(planner, {}, [[0.]*6, [.2]*6, [.2, .4, .2, .2, .2, .2]], tmp_path, 'approach', lambda text: None) is None
    finally:
        vb.policy = original
    assert len(seen) == 1 and seen[0]['sent_path_audit'] == 'ADAPTIVE'
    assert ({k: seen[0].get(k) for k in ('adaptive_near_pair_m', 'adaptive_constraints')} ==
            (dict(adaptive_near_pair_m=.05, adaptive_constraints='PER_BODY') if on else dict(adaptive_near_pair_m=None, adaptive_constraints=None)))


def test_config_tool_changes_only_its_keys():
    import importlib.util
    from pathlib import Path
    spec = importlib.util.spec_from_file_location('planning_speed_config', Path(__file__).resolve().parents[1]/'tools/planning_speed_config.py')
    tool = importlib.util.module_from_spec(spec); spec.loader.exec_module(tool)
    out = tool.switched_on(dict(transfer_line_coarse_check=dict(states=24), adaptive_constraints='PER_BODY', other=1))
    assert set(out) == {'adaptive_near_pairs', 'compact_check_context', 'binding_track_reuse', 'resident_upkeep', 'adaptive_constraints', 'other'} and np_.config_issues(out) == []
