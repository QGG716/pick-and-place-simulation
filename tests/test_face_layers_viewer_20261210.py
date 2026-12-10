"""User request 2026-12-10 "先在三维里看" (on the full-face release-layer simulation of 2026-12-09): the failure states
the 3D viewer draws from an attempt's own records (transfer line losing the clearance, straight pull as far as IK
follows it, pose without IK, lift beyond its range) and the face map's statuses. Display only."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / f'tools/{name}.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


class Model:
    """Flange = translation by the first three joints; joint 1 limited to [-1, 0.3]."""
    world_from_base = np.eye(4)
    robot = SimpleNamespace(joint_limits=np.array([[-1., .3], [-1., 1.], [-1., 1.], [-3., 3.], [-3., 3.], [-3., 3.]]))

    def frames(self, q):
        T = np.eye(4); T[:3, 3] = np.asarray(q, float)[:3]; return {'link_6': T}


def pose(x, y, z):
    T = np.eye(4); T[:3, 3] = [x, y, z]; return T


NESTED = ('detach:ALL_PROFILES_REJECTED:[{"profile": "OUTWARD", "reason": "transfer:NO_RELEASE_REGION_POINT_PASSED:[{\\"point\\": [-0.1, -0.3], '
          '\\"reason\\": \\"TRANSFER_LINE:{\\\\\\"pair\\\\\\": [\\\\\\"box\\\\\\", \\\\\\"site_layout_layout_part_072\\\\\\"], \\\\\\"edge\\\\\\": 0, '
          '\\\\\\"fraction\\\\\\": 0.25, \\\\\\"surface_distance_m\\\\\\": 0.00149, \\\\\\"reason\\\\\\": \\\\\\"CLEARANCE_INSUFFICIENT\\\\\\"}\\"}]"}, '
          '{"profile": "DIAGONAL_45", "reason": "detach:NATIVE_REJECTED:NATIVE_PLANNING_FAILED"}]')


def test_nested_reasons_are_readable():
    vp = load('view_plan_in_sim')
    profiles = vp.detach_profiles(NESTED)
    assert [p for p, _ in profiles] == ['OUTWARD', 'DIAGONAL_45']
    assert vp._pair(profiles[0][1]) == ['box', 'site_layout_layout_part_072']
    assert vp._number(profiles[0][1], 'fraction') == 0.25
    assert vp._q_any("AUDIT:transfer:SENT_PATH_REJECTED:{'pair': ['a', 'b'], 'q_rad': [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]}") == [.1, .2, .3, .4, .5, .6]
    assert vp.robot_part('link_3') and vp.robot_part('part_000') and not vp.robot_part('site_layout_layout_part_072')
    assert vp.pair_others(['part_000', 'sim_L09_C1'], 'sim_L07_C2') == (['part_000', 'sim_L09_C1'], 'sim_L09_C1')
    assert vp.pair_others(['box', 'site_layout_layout_part_072'], 'box') == (['site_layout_layout_part_072'], 'site_layout_layout_part_072')


def _candidate(tmp_path):
    cdir = tmp_path / 'box-0'; cdir.mkdir()
    contact = dict(request=dict(goal_pose=pose(.5, 0, 0).tolist(), flange_from_task_tcp=np.eye(4).tolist()))
    (cdir / 'contact-native.json').write_text(json.dumps(contact))
    q0, q1 = [.2, 0, .1, 0, 0, 0], [.2, .4, .3, 0, 0, 0]
    (cdir / 'release-region-outward.json').write_text(json.dumps(dict(points=21, result='NO_REGION_POINT_PASSED', screened=[dict(
        point=[-.1, -.3], q_release=q1, screen=dict(transfer_line=dict(pair=['box', 'site_layout_layout_part_072'], edge=0, fraction=.25,
                                                                        surface_distance_m=.00149, reason='CLEARANCE_INSUFFICIENT')))])))
    (cdir / 'release-region-transfer-line-outward-0-native.json').write_text(json.dumps(dict(request=dict(probe_path=[q0, q1]))))
    (cdir / 'detach-diagonal_45-native.json').write_text(json.dumps(dict(request=dict(
        q_start=[0., 0, 0, 0, 0, 0], goal_pose=pose(.5, 0, 0).tolist(), flange_from_task_tcp=np.eye(4).tolist()),
        result=dict(status='NATIVE_PLANNING_FAILED', lin_retry=dict(attempts=[{}] * 5)))))
    return cdir, q0, q1


def test_detach_profiles_draw_the_transfer_line_and_the_reached_pull(tmp_path):
    vp = load('view_plan_in_sim')
    cdir, q0, q1 = _candidate(tmp_path)
    box = dict(id='box', pose=pose(.5, 0, -.1).tolist(), size_m=[.1, .1, .1])
    failures = [dict(stage='detach', code='ALL_PROFILES_REJECTED', candidate=0, reason=NESTED)]
    config = dict(pair_clearance=dict(clearance_m=.0015), tool_robot_clearance=dict(clearance_m=.005))
    states, used = vp.candidate_failure_states(tmp_path, 'box', [0], failures, None, {}, '◎ 头', None, {'box': box}, Model(), config, plan='方案 B')
    assert [s['kind'] for s in states] == ['TRANSFER', 'LIN_REACH'] and used == failures
    transfer, pull = states
    q = np.asarray(q0) + .25 * (np.asarray(q1) - np.asarray(q0))
    assert np.allclose(transfer['q'], q) and transfer['final'] and transfer['hide_target']
    assert [k for k, _ in transfer['hits']] == ['site_layout_layout_part_072']        # the carried target is drawn, the panel red
    carried = next(d for d in transfer['decor'] if d[0] == 'box')
    # Carried rigidly from the contact: flange(q) @ inv(flange at contact) @ rest pose.
    assert np.allclose(carried[1], pose(*q[:3]) @ np.linalg.inv(pose(.5, 0, 0)) @ np.asarray(box['pose']))
    text = '\n'.join(transfer['lines'])
    assert '25.0% 处停下' in text and '1.49 mm' in text and '要求 ≥ 1.5 mm' in text and '之后可能更近' in text
    # The straight pull reaches joint 1's limit 0.3 of 0.5: 60 %, drawn there with the carried carton.
    assert pull['kind'] == 'LIN_REACH' and abs(pull['q'][0] - .3) < 1e-3 and '60%' in pull['title'] and 'J1 到 17° 限位' in pull['title']
    assert '5 档速度都规划不出' in '\n'.join(pull['lines'])


def test_pose_without_ik_keeps_the_goal_for_the_nearest_pose(tmp_path):
    vp = load('view_plan_in_sim')
    cdir = tmp_path / 'box-0'; cdir.mkdir()
    (cdir / 'endpoint-precheck.json').write_text(json.dumps([dict(stage='approach', ik=dict(seeds=65, solutions=0), conclusion='IK_NOT_FOUND_NOT_CONCLUSIVE')]))
    (cdir / 'approach-native.json').write_text(json.dumps(dict(request=dict(q_start=[0.] * 6, goal_pose=pose(.9, 0, 0).tolist(),
                                                                            flange_from_task_tcp=pose(0, 0, .1).tolist()),
                                                               result=dict(status='NATIVE_SOLVER_BUDGET_EXHAUSTED'))))
    failures = [dict(stage='approach', code='NATIVE_REJECTED', candidate=0, reason='approach:NATIVE_REJECTED:NATIVE_SOLVER_BUDGET_EXHAUSTED')]
    (st,), _ = vp.candidate_failure_states(tmp_path, 'box', [0], failures, None, {}, '◎ 头', None, {}, Model(), None)
    assert st['kind'] == 'NO_IK' and '65 个种子' in st['title'] and st['final']
    assert np.allclose(st['reach_goal'], pose(.9, 0, 0) @ np.linalg.inv(pose(0, 0, .1)))     # the flange goal


def test_lift_beyond_its_range_is_drawn_at_the_limit():
    vp = load('view_plan_in_sim')
    r = dict(code='LIFT_OUT_OF_RANGE', stage='release',
             reason='LIFT_OUT_OF_RANGE:{"h_m": 0.588, "range_m": [-0.0878, 0.5122], "belt_top_z_m": 0.368, "z_b_m": 0.418}')
    st = vp.lift_range_state(r, 'box', 'box', dict(receiver_id='site_layout_layout_part_356'), None, None)
    assert st['kind'] == 'LIFT_RANGE' and st['layout'] == dict(receiver_ids=('site_layout_layout_part_356',), lift_h_m=0.5122)
    assert '超出上限 76 mm' in '\n'.join(st['lines']) and 'h = 588 mm' in '\n'.join(st['lines'])


def test_face_map_statuses_and_plan_conversion(tmp_path):
    fl = load('view_face_layers_in_sim')
    spec = lambda cid, layer, col: dict(id=cid, layer=layer, column=col, centre=[-.56, 0, 0], extent_m=[.113, .175, .133])
    run = dict(blocked={'sim_L01_C3': ['site_layout_layout_part_113']}, rows={
        'sim_L10_C1': (dict(result='NOT_ATTEMPTED_CARTON_ON_TOP'), tmp_path)}, stack=[])
    assert fl.carton_status(run, spec('sim_L01_C3', 1, 3))[0] == 'BLOCKED'
    assert fl.carton_status(run, spec('sim_L10_C1', 10, 1))[0] == 'ON_TOP'
    assert fl.carton_status(run, spec('sim_L05_C2', 5, 2))[0] == 'NOT_IN_RUN'
    assert fl._short_name('site_layout_layout_part_072') == '072' and fl._short_name('sim_L10_C3') == 'L10C3'
    plan = dict(segments=[dict(stage='approach', prepared=dict(points=[dict(t=0., q=[0.] * 6)]))], attachment=np.eye(4).tolist(),
                candidate=dict(index=0), release_strategy=dict(plan='TRANSVERSE_SYNC_KEEP_GRASP'), plan_a=dict(h_m=0.046))
    world = [dict(id='sim_L06_C3', pose=pose(-.56, .08, -.06).tolist(), size=[.175, .113, .133], category='carton')]
    p = fl.display_plan(plan, world, 'sim_L06_C3')
    assert p['segments'][0]['package']['prepared'] is plan['segments'][0]['prepared'] and p['q_start'] == [0.] * 6
    assert p['target']['size_m'] == [.175, .113, .133] and p['release_strategy']['plan_a_plan'] == dict(h_m=0.046)
