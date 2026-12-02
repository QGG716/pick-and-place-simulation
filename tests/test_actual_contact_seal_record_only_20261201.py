"""User decision 2026-12-01 "按建议改": the measured contact seal check (0.4 mm) is recorded only."""
from test_actual_contact_lip_record_only_20261130 import CANDIDATE, tcp
from unloading_sim.workbench.single_carton import optimization_defaults
from unloading_sim.workbench.single_carton.config import issues
from unloading_sim.workbench.single_carton.runtime import actual_contact_decision

LIP = {'actual_contact_lip_penetration': {'mode': 'RECORD_ONLY', 'basis': 'test'}}
SEAL = {'actual_contact_seal': {'mode': 'RECORD_ONLY', 'basis': 'test'}}


def test_seal_gap_is_recorded_not_rejected():
    check = actual_contact_decision(tcp(dz=.002), CANDIDATE, dict(LIP, **SEAL))   # 2 mm off the face
    assert not check['seal_valid'] and check['valid'] and check['seal_decides'] is False
    assert check['seal_record'].endswith('_SEAL_RULE_NOT_MET')


def test_absent_or_reject_keeps_the_seal_decision():
    assert not actual_contact_decision(tcp(dz=.002), CANDIDATE, LIP)['valid']
    assert not actual_contact_decision(tcp(dz=.002), CANDIDATE, dict(LIP, actual_contact_seal={'mode': 'REJECT'}))['valid']


def test_lip_still_decides_when_only_the_seal_is_record_only():
    config = dict(SEAL, actual_contact_lip_penetration={'mode': 'REJECT'})
    assert not actual_contact_decision(tcp(tilt_rad=.005), CANDIDATE, config)['valid']


def test_not_a_code_default_and_validated():
    c = {}
    optimization_defaults.apply(c)
    assert 'actual_contact_seal' not in c
    assert [e for e in issues({'actual_contact_seal': {'mode': 'RECORD_ONLY'}}) if 'actual_contact_seal' in e]
    assert not [e for e in issues(dict(SEAL)) if 'actual_contact_seal' in e]
