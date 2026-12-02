"""User decision 2026-11-30 "只记录不拒绝": measured contact lip penetration is recorded only."""
import numpy as np

from unloading_sim.workbench.single_carton import optimization_defaults
from unloading_sim.workbench.single_carton.config import issues
from unloading_sim.workbench.single_carton.runtime import actual_contact_decision


def ring(x, y, z=0.):
    a = np.linspace(0, 2 * np.pi, 8, endpoint=False)
    return (np.c_[x + .01 * np.cos(a), y + .01 * np.sin(a), np.full(8, z)]).tolist()


# Face normal +Z points away from the carton (towards the tool); the suction normal points into it.
FACE = dict(center_m=[0, 0, 0], normal=[0, 0, 1], u=[1, 0, 0], v=[0, 1, 0], size_m=[.3, .3])
CANDIDATE = dict(face=FACE, rings_tcp={'seal_a': ring(0, 0)}, suction_normal_tcp=[0, 0, -1],
                 target_lip_contact_ids=['seal_a', 'lip_edge'],
                 target_lip_rings_tcp={'seal_a': ring(0, 0), 'lip_edge': ring(.1, 0)})


def tcp(dz=0., tilt_rad=0.):
    c, s = np.cos(tilt_rad), np.sin(tilt_rad)
    T = np.eye(4); T[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]; T[2, 3] = dz
    return T


def test_edge_lip_beyond_guard_is_recorded_not_rejected_while_seal_decides():
    # Tilt pushes the edge lip (x = 0.1 m) 0.5 mm through the plane; the central seal stays within 0.4 mm.
    T = tcp(tilt_rad=.005)
    config = {'actual_contact_lip_penetration': {'mode': 'RECORD_ONLY', 'basis': 'test'}}
    check = actual_contact_decision(T, CANDIDATE, config)
    lip = check['terminal_lip_contact']
    assert lip['minimum_plane_gap_m'] < -.0004 and not lip['valid']
    assert check['seal_valid'] and check['valid'] and lip['decides'] is False
    assert lip['record'].endswith('_BEYOND_0_4_MM_GUARD')
    # REJECT (and an absent policy) keep the previous combined decision.
    assert not actual_contact_decision(T, CANDIDATE, {'actual_contact_lip_penetration': {'mode': 'REJECT'}})['valid']
    assert not actual_contact_decision(T, CANDIDATE, {})['valid']


def test_seal_failure_still_rejects_in_record_only():
    config = {'actual_contact_lip_penetration': {'mode': 'RECORD_ONLY', 'basis': 'test'}}
    check = actual_contact_decision(tcp(dz=.002), CANDIDATE, config)   # 2 mm away from the face
    assert not check['seal_valid'] and not check['valid']


def test_record_only_is_a_code_default_and_validated():
    c = {}
    optimization_defaults.apply(c)
    assert c['actual_contact_lip_penetration']['mode'] == 'RECORD_ONLY'
    assert '只记录不拒绝' in c['actual_contact_lip_penetration']['basis']
    bad = [e for e in issues({'actual_contact_lip_penetration': {'mode': 'RECORD_ONLY'}}) if 'actual_contact_lip_penetration' in e]
    assert bad
    assert not [e for e in issues({'actual_contact_lip_penetration': {'mode': 'REJECT'}}) if 'actual_contact_lip_penetration' in e]
