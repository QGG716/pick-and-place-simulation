"""Cross-cycle inheritance by grip pose and the release-side once-per-job cache (user decisions 2026-12-16)."""
import json
import math

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import candidate_strategy as cs
from unloading_sim.workbench.single_carton import release_side as rs

POLICY = dict(mode='IK_SEEDS_AND_FAMILY_FIRST', basis='用户 2026-12-16', match='GRIP_POSE', release_point='INHERITED_FIRST')


def pose(x, y, z, yaw=0.):
    c, s = math.cos(yaw), math.sin(yaw)
    return [[c, s, 0., x], [s, -c, 0., y], [0., 0., -1., z], [0., 0., 0., 1.]]


def entry(task, T, point, q=0., q_start=1.):
    return dict(task_id=task, q_start=[q_start] * 6, approach_q=[q] * 6, contact_q=[q + .01] * 6, candidate_index=3, active_ids=['a'],
                lift_along_face_m=None, cycle_mode='M', contact_tcp=T, release=dict(point=point, receiver=None, q_release=[0.] * 6))


def test_inheritance_settings():
    p = cs.inheritance_policy(dict(cross_cycle_inheritance=POLICY))
    assert (p['match_position_m'], p['match_angle_deg'], p['keep_entries']) == (.10, 20., 60)
    for bad in (dict(match='NEAR'), dict(match_position_m=.5), dict(release_point='ALWAYS'), dict(keep_entries=5)):
        with pytest.raises(ValueError):
            cs.inheritance_policy(dict(cross_cycle_inheritance=dict(POLICY, **bad)))
    old = {k: v for k, v in POLICY.items() if k != 'match'}
    with pytest.raises(ValueError):
        cs.inheritance_policy(dict(cross_cycle_inheritance=old))       # release points need the grip-pose match
    unchanged = cs.inheritance_policy(dict(cross_cycle_inheritance=dict(mode='IK_SEEDS', basis='b')))
    assert not cs.by_grip_pose(unchanged) and 'match_position_m' not in unchanged


def test_entries_match_the_grip_not_the_start(tmp_path):
    """Every field round starts elsewhere: the entry is found from a start 60 deg away, and only by a near grip."""
    p = cs.inheritance_policy(dict(cross_cycle_inheritance=POLICY)); folder = tmp_path / 'task'; folder.mkdir()
    cs.record(p, folder, entry('near', pose(-.6, .1, .3), [-.34, -.09]))
    cs.record(p, folder, entry('far', pose(-.6, .45, .3), [-.1, -.3], q=.5))
    cs.record(p, folder, entry('turned', pose(-.6, .1, .3, math.pi / 2), [-.1, -.3], q=.9))
    cs.record(p, folder, dict(entry('old', None, None), contact_tcp=None))
    pool, evidence = cs.load(p, folder, [2.] * 6, 'M')
    assert evidence['status'] == 'AVAILABLE_MATCHED_PER_TARGET' and [e['task_id'] for e in pool] == ['turned', 'far', 'near']
    assert evidence['rejected'] == [dict(task_id='old', reason='NO_GRIP_POSE_RECORDED')]
    kept, rows = cs.match_grip_pose(p, pool, [pose(-.6, .13, .3), pose(-.6, .16, .3)])
    assert [e['task_id'] for e in kept] == ['near'] and rows[0]['nearest_candidate'] == 0 and abs(rows[0]['distance_m'] - .03) < 1e-9
    assert cs.match_grip_pose(p, pool, []) == ([], []) and cs.match_grip_pose(p, pool, [pose(0., 0., 1.)]) == ([], [])


def test_repeated_plans_of_one_stack_do_not_crowd_out_others():
    p = cs.inheritance_policy(dict(cross_cycle_inheritance=POLICY))
    pool = [entry(f'again{i}', pose(-.6, .1, .3), [-.34, -.09]) for i in range(5)] + [entry('other', pose(-.6, .15, .3), [-.36, -.29], q=.6)]
    assert [e['task_id'] for e in cs.match_grip_pose(p, pool, [pose(-.6, .1, .3)])[0]] == ['again0', 'other']


def test_inherited_release_points_lead_and_nothing_is_removed():
    p = cs.inheritance_policy(dict(cross_cycle_inheritance=POLICY)); points = [[-.1, -.3], [-.12, -.3], [-.3416, -.0895], [-.36155, -.293]]
    inherited = [entry('a', pose(0, 0, 0), [-.3416, -.0895]), entry('gone', pose(0, 0, 0), [9., 9.]), entry('b', pose(0, 0, 0), [-.36155, -.293])]
    order, first = cs.inherited_release_points(p, inherited, points)
    assert order == [points[2], points[3], points[0], points[1]] and first == [[-.3416, -.0895], [-.36155, -.293]]
    assert cs.inherited_release_points(p, [], points) == (points, [])
    assert cs.inherited_release_points(None, inherited, points) == (points, [])


def test_an_inherited_wrist_flip_does_not_lead_where_the_first_branch_does_not_flip():
    plain, flip = [0., 0., 0., 0., 1.2, 0.], [0., 0., 0., 3., -1.2, 0.]
    inherited = [dict(task_id='x', approach_q=flip)]
    assert cs.family_first([plain, flip], inherited, .5) == ([flip, plain], [flip])                         # unchanged rule
    assert cs.family_first([plain, flip], inherited, .5, keep_wrist_side=True) == ([plain, flip], [])
    assert cs.family_first([flip, plain], inherited, .5, keep_wrist_side=True)[0][0] == flip


# -- release side ----------------------------------------------------------------------------------------------------
SETTING = dict(release_side_cache=dict(mode='ONCE_PER_JOB', basis='用户 2026-12-16'))
LOW, HIGH = np.full(6, -2 * math.pi), np.full(6, 2 * math.pi)


def tcp(q):
    """Tool straight down at (q0, q1, q2); J6 turns the TCP about the vertical, the other joints tilt it."""
    T = np.array(pose(q[0], q[1], q[2], q[3] - q[5])); tilt = q[4]
    R = np.array([[1, 0, 0], [0, math.cos(tilt), -math.sin(tilt)], [0, math.sin(tilt), math.cos(tilt)]])
    T[:3, :3] = R @ T[:3, :3]
    return T


def test_release_ik_is_solved_once_and_turned_about_j6(tmp_path):
    cache = rs.ReleaseSideCache(tmp_path / 'c.json', rs.policy(SETTING), 'd')
    first = np.array(pose(-.1, -.3, .2, .4)); assert cache.solutions(first, tcp, LOW, HIGH) == []
    cache.store(first, [[-.1, -.3, .2, .5, 0., .1], [-.1, -.3, .2, .2, 0., -.2]])
    later = np.array(pose(-.1, -.3, .2, -1.1)); found = cache.solutions(later, tcp, LOW, HIGH)
    assert len(found) == 2 and all(np.allclose(tcp(q), later, atol=1e-9) for q in found)
    assert np.allclose([q[:5] for q in found], [[-.1, -.3, .2, .5, 0.], [-.1, -.3, .2, .2, 0.]])
    assert cache.solutions(np.array(pose(-.12, -.3, .2, .4)), tcp, LOW, HIGH) == []                          # another point: solve it
    assert cache.counts['ik_reused'] == 1


def test_a_stored_release_that_fails_fk_is_not_used(tmp_path):
    cache = rs.ReleaseSideCache(tmp_path / 'c.json', rs.policy(SETTING), 'd'); goal = np.array(pose(-.1, -.3, .2, 0.))
    cache.store(goal, [[-.1, -.3, .20003, 0., 0., 0.], [-.1, -.3, .2, 0., 3e-4, 0.]])
    assert cache.solutions(goal, tcp, LOW, HIGH) == [] and cache.counts['ik_fk_mismatch'] == 2


def test_return_line_is_known_only_for_the_same_release_start_and_layout(tmp_path):
    path = tmp_path / 'c.json'; cache = rs.ReleaseSideCache(path, rs.policy(SETTING), 'layout-a'); q, goal = np.zeros(6), np.ones(6)
    assert not cache.return_line_passed(q, goal)
    cache.store_return_line(q, goal)
    assert cache.return_line_passed(q + [0, 0, 0, 0, 0, math.radians(8)], goal + math.radians(.5))
    assert not cache.return_line_passed(q + [0, 0, 0, 0, 0, math.radians(12)], goal)
    assert not cache.return_line_passed(q + [.01, 0, 0, 0, 0, 0], goal) and not cache.return_line_passed(q, goal + math.radians(2))
    assert cache.save() is None
    other = rs.ReleaseSideCache(path, rs.policy(SETTING), 'layout-b'); other.refresh(); assert not other.return_line_passed(q, goal)


def test_the_two_planning_processes_share_one_file(tmp_path):
    path = tmp_path / 'c.json'; a, b = (rs.ReleaseSideCache(path, rs.policy(SETTING), 'd') for _ in range(2))
    A, B = np.array(pose(-.1, -.3, .2)), np.array(pose(-.12, -.3, .2))
    a.store(A, [[-.1, -.3, .2, 0., 0., 0.]]); assert a.save() is None
    b.store(B, [[-.12, -.3, .2, 0., 0., 0.]]); assert b.save() is None                                       # keeps a's point
    a.refresh(); assert a.solutions(B, tcp, LOW, HIGH) and len(json.loads(path.read_text())['ik']) == 2
    path.write_text('{broken'); c = rs.ReleaseSideCache(path, rs.policy(SETTING), 'd'); c.refresh(); assert c.ik == {}


def test_release_side_configuration():
    base = dict(SETTING, cycle_structure=dict(mode='OBSERVATION_RELEASE_SEPARATE'))
    assert rs.config_issues(base) == [] and rs.config_issues({}) == []
    assert rs.config_issues(dict(base, planning_module='NATIVE')) and rs.config_issues(SETTING)
    assert rs.config_issues(dict(base, concurrent_native_checks=dict(mode='REGION_POINT_AND_DETACH_END')))
    assert rs.config_issues(dict(release_side_cache=dict(mode='ONCE_PER_JOB')))                              # no basis


def test_static_digest_ignores_per_run_entries():
    a = dict(site_layout=dict(x=1), record_root='/a', execution=dict(snapshot='s')); assert rs.static_digest(a) == rs.static_digest(dict(a, record_root='/b'))
    assert rs.static_digest(a) != rs.static_digest(dict(a, site_layout=dict(x=2)))
