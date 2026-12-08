"""User request 2026-12-08 "把先有工作，做到三维查看器里给我看": plan A of the task 2026-12-07 in the 3D view
(lift at H_sync, receiver highlighted, released carton at the plan's landing pose; plan B names why plan A failed).
Display only."""
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import scene_motion as M
from unloading_sim.workbench.single_carton import transverse_view as tv

ROOT = Path(__file__).resolve().parents[1]
SITE_LAYOUT = {
    'manifest': 'assets/layout/derived/0b5be70827083977/site-layout.json',
    'roles': 'configs/workcells/eco65_site_layout_roles_20261127.yaml',
    'transform_source': 'CAD_DESIGN_USER_CONFIRMED', 'transform_basis': 'test: CAD design transform',
    'excluded_part_ids': [], 'exclusion_basis': 'test: none',
    'lift': {'h_m': -0.046, 'h_basis': 'test: current field h'},
    'rgbd_depth_policy': {'mode': 'STEP_PARTS_REPLACE_RGBD', 'margin_m': 0.02, 'basis': 'test', 'margin_basis': 'test'},
    'fixed_mount_interfaces': [{'link': 'base_link', 'part_id': 'layout_part_006', 'basis': 'test: base mount plate'}]}
BOUNDS = [[-1.0, -0.8, -0.15], [0.8, 0.8, 1.3]]


def tool():
    spec = importlib.util.spec_from_file_location('view_plan_in_sim', ROOT / 'tools/view_plan_in_sim.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


class Model:
    """Flange = translation by the first three joints."""
    world_from_base = np.eye(4)

    def frames(self, q):
        T = np.eye(4); T[:3, 3] = np.asarray(q, float)[:3]; return {'link_6': T}

    def tcp(self, q):
        return self.frames(q)['link_6']


def segment(stage, a, b, duration, n=11):
    q0, q1 = np.asarray(a, float), np.asarray(b, float)
    return dict(stage=stage, package=dict(prepared=dict(points=[dict(t=duration * k / (n - 1), q=(q0 + (q1 - q0) * k / (n - 1)).tolist())
                                                               for k in range(n)], send_duration_s=duration)))


LANDING = np.eye(4); LANDING[:3, 3] = [-.37, -.07, .32]


def plan_a_plan(h=0.437):
    Q = [[0., 0, 0, 0, 0, 0], [.4, 0, 0, 0, 0, 0], [.5, 0, 0, 0, 0, 0], [.5, 0, .2, 0, 0, 0], [0, .5, .2, 0, 0, 0], [0, .5, .3, 0, 0, 0]]
    stages = ['approach', 'contact', 'detach', 'transfer', 'withdraw', 'return_empty']
    segs = [segment(s, Q[k], Q[(k + 1) % 6], 2.) for k, s in enumerate(stages)]
    rest = np.eye(4); rest[:3, 3] = [.5, 0, -.2]; att = np.eye(4); att[:3, 3] = [0, 0, -.2]
    release = dict(landing_pose=LANDING.tolist(), drop_envelope_m=0.05, drop_measured_m=0.061, attitude_change_rad=6e-7,
                   support_id='site_layout_layout_part_356', fit=dict(kind='EXTRA_PULL_THEN_SHIFT', extra_pull_m=0.15, shift_y_m=0.081))
    return dict(segments=segs, q_start=Q[0], target=dict(id='box-1', pose=rest.tolist(), size_m=[.17, .13, .11]),
                binding=dict(physical_cycle=dict(attachment=att.tolist())),
                release_strategy=dict(plan=tv.PLAN_A, plan_a=dict(receiver_id='site_layout_layout_part_356'),
                                      plan_a_plan=dict(h_m=h, belt_top_z_m=0.217, release=release)))


def test_plan_a_released_carton_lands_on_the_belt_and_is_named():
    p = plan_a_plan(); t = M.PlanTimeline(p, Model())
    state, pose = t.carton_pose(t.total)
    assert state == 'released' and np.allclose(pose, LANDING)
    state, pose = t.carton_pose(t.grip_t + .5)                       # carried: by the attachment, unchanged
    assert state == 'carried' and not np.allclose(pose, LANDING)
    text = '\n'.join(t.strategy_lines)
    assert '方案 A' in text and 'h = 437 mm' in text and '续拉 150 mm' in text and '横移 +81 mm' in text and '50.0 mm' in text
    assert '不可执行' in text


def test_plan_b_and_plans_without_a_strategy_keep_the_release_pose():
    p = plan_a_plan(); p['release_strategy'] = dict(plan=tv.PLAN_B); t = M.PlanTimeline(p, Model())
    assert t.landing is None and tv.layout_args(type('m', (), dict(plan=p))) == {}
    assert t.strategy_lines and '方案 B' in t.strategy_lines[0]
    p.pop('release_strategy'); t = M.PlanTimeline(p, Model())
    state, pose = t.carton_pose(t.total)
    assert state == 'released' and t.strategy_lines == [] and not np.allclose(pose, LANDING)


def test_layout_args_follow_the_manager_plan():
    m = type('m', (), dict(plan=plan_a_plan(0.4449)))
    assert tv.layout_args(m) == dict(lift_h_m=0.4449, receiver_ids=('site_layout_layout_part_356',))
    assert tv.layout_args(type('m', (), dict(plan=None))) == {}


def _policy_config():
    spec = importlib.util.spec_from_file_location('tsync', ROOT / 'tests/test_transverse_sync_20261207.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module.policy_config()['release_strategy']


def test_display_layout_at_lift_equals_the_planning_call():
    if not (ROOT / SITE_LAYOUT['manifest']).exists():
        pytest.skip('private site layout assets not present')
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton import transverse_sync as ts
    from unloading_sim.workbench.single_carton.scene_view import load_display_layout
    from unloading_sim.workbench.single_carton.site_layout import load_layout
    from unloading_sim.workbench.single_carton.transverse_plan import mechanism
    config = dict(site_layout=SITE_LAYOUT, site=dict(workspace_bounds_m=BOUNDS), release_strategy=_policy_config())
    home, note0 = load_display_layout(config)
    assert 'site_layout_layout_part_356' not in {o['id'] for o in home['kept']}       # home: belt below the workspace
    layout, note = load_display_layout(config, lift_h_m=0.437, receiver_ids=('site_layout_layout_part_356',))
    assert layout['receiver_ids'] == ['site_layout_layout_part_356'] and layout['lift_h_m'] == 0.437
    assert 'h = 437 mm' in note and '离地 814 mm' in note
    # The kept parts are exactly planning's world_at_lift of the task world's STEP layer (transverse_plan._plan_a).
    mech, T, _, rec = mechanism(SimpleNamespace(site=config))
    planned = ts.world_at_lift(load_layout(config, ROOT)['world'], mech, T, 0.437, rec['excluded_part_ids'], rec['source_sha256'], BOUNDS)
    assert [o['id'] for o in layout['kept']] == [o['id'] for o in planned]
    assert all(np.array_equal(a['pose'], b['pose']) for a, b in zip(layout['kept'], planned))
    assert {o['id'] for o in layout['kept']} | {o['id'] for o in layout['pruned']} == {o['id'] for o in home['kept'] + home['pruned']}


def test_record_tool_reads_offline_plans_and_names_why_plan_a_failed(tmp_path):
    vp = tool()
    rec = tmp_path / 'abc12345'; rec.mkdir()
    assert vp.plan_file(rec) is None and not vp.is_record(rec)
    (rec / 'complete-plan-NOT-EXECUTABLE.json').write_text('{}')
    assert vp.plan_file(rec).name == 'complete-plan-NOT-EXECUTABLE.json' and vp.is_record(rec)
    group = rec / 'box-plan-a-0'; group.mkdir()
    world = [dict(id='site_layout_layout_part_155', role='LIFT_TOP', lift_h_m=0.438, category='site_layout_cad'),
             dict(id='observed_1', category='observed')]
    (group / 'native-scene-box-plan-a.json').write_text(json.dumps(dict(world=world)))
    strategy = dict(lift_interface=dict(status='OFFLINE_PLAN_A_NOT_EXECUTABLE'), plan_a=dict(status='NO_PLAN', groups=[dict(
        h_m=0.438, folder=group.name, failures=[dict(code='PLAN_A_NO_SEGMENT', stage='contact',
                                                    reason="contact: {'pair': ['link_3', 'site_layout_layout_part_155']}")])],
        reasons=[dict(code='RECEIVER_FIT_FAILED', stage='release', reason='RECEIVER_FIT_FAILED:NOT_INSIDE_AFTER_SHIFT')]))
    notes = vp.plan_a_failure_notes(rec, strategy)
    assert '438 mm' in notes[0] and '接触' in notes[0] and '撞升起的横带机构 link_3 ↔ part_155' in notes[0]
    assert 'RECEIVER_FIT_FAILED' in notes[1]
    assert vp.plan_a_scene(rec, 0.438)['world'] == world and vp.plan_a_scene(rec, 0.5) is None
    assert vp.plan_a_failure_notes(rec, dict(lift_interface=dict(status='NOT_AVAILABLE'))) == ['◎ 方案 A 未搜索（升降接口不可用）']


def test_task_scene_does_not_draw_the_target_twice():
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton.scene_gpu import task_objects
    box = dict(id='box-1', pose=np.eye(4).tolist(), size_m=[.1, .1, .1])
    scene = dict(world=[dict(id='box-1', category='carton', pose=np.eye(4).tolist(), size=[.1, .1, .1]),
                        dict(id='box-2', category='carton', pose=np.eye(4).tolist(), size=[.1, .1, .1]),
                        dict(id='site_layout_x', category='site_layout_cad', pose=np.eye(4).tolist(), size=[.1, .1, .1])])
    keys = [o[0] for o in task_objects(SimpleNamespace(scene=scene, boxes=[box]))]
    assert keys == ['box-2', 'box-1']                       # scene copy of the measured box skipped, the box drawn once
    keys = [o[0] for o in task_objects(SimpleNamespace(scene=scene, boxes=[box]), hide='box-1')]
    assert keys == ['box-2']                                # carried / released: drawn by the motion only


# User request 2026-12-08 "把方案A失败的案例也呈现到三维查看器": the plan A failure states of a plan B record.

def _record_with_failures(tmp_path):
    rec = tmp_path / 'rec00001'; rec.mkdir()
    (rec / 'complete-plan-NOT-EXECUTABLE.json').write_text('{}')
    group = rec / 'box-1-plan-a-0'; group.mkdir(); cdir = group / 'box-1-0'; cdir.mkdir()
    world = [dict(id='site_layout_layout_part_155', name='_BAS01-B200-L300-FZ_kj^整体模型', role='LIFT_TOP', lift_h_m=0.438,
                  category='site_layout_cad', pose=np.eye(4).tolist(), size=[.34, .04, .26]),
             dict(id='site_layout_layout_part_321', name='支架（剪叉机端）', role='LIFT_TOP', lift_h_m=0.438, category='site_layout_cad',
                  pose=np.eye(4).tolist(), size=[.03, .1, .03])]
    (group / 'native-scene-box-1-plan-a.json').write_text(json.dumps(dict(world=world)))
    q_hit, q_gate, q_start2 = [-.1, -.38, -1.93, 2.34, 1.62, -1.57], [-.1, -2.2, 1.93, .29, 1.62, -1.57], [.1, .2, .3, .4, .5, .6]
    fail = dict(pair=['link_3', 'site_layout_layout_part_155'], reason='INTERSECTION_OR_CONTACT', required_pair_clearance_m=0.0015)
    (cdir / 'endpoint-precheck.json').write_text(json.dumps([
        dict(stage='approach_upper_arm_gate', max_from_vertical_deg=45.0, removed=[dict(q=q_gate, upper_from_up_deg=126.0)], kept=1),
        dict(stage='approach', q=q_hit, native_valid=False, failure=fail, conclusion='NOT_CONCLUSIVE')]))
    (cdir / 'contact-native.json').write_text(json.dumps(dict(
        request=dict(q_start=q_start2, goal_pose=np.eye(4).tolist()),
        result=dict(status='INVALID_START_CLEARANCE', failure=dict(pair=['link_2', 'site_layout_layout_part_321'])))))
    gate_reason = 'approach:POSE_GOAL_POSTURE_GATE_REJECTED:' + json.dumps(dict(gate='UPPER_ARM_GATE', q=q_gate, upper_from_up_deg=126.0))
    contact_reason = "contact:NATIVE_REJECTED:{'pair': ['link_2', 'site_layout_layout_part_321']}"
    failures = [dict(code='PLAN_A_NO_SEGMENT', stage='approach', candidate=0, reason=gate_reason),
                dict(code='PLAN_A_NO_SEGMENT', stage='contact', candidate=0, reason=contact_reason)]
    strategy = dict(target='box-1', lift_interface=dict(status='OFFLINE_PLAN_A_NOT_EXECUTABLE'),
                    plan_b=dict(home_lift=dict(h_m=-0.046)),
                    plan_a=dict(status='NO_PLAN', receiver_id='site_layout_layout_part_356', reasons=list(failures),
                                groups=[dict(h_m=0.438, belt_top_z_m=0.218, top_plate_above_ground_mm=815.3, candidates=[0],
                                             folder=group.name, failures=failures)]))
    (rec / 'box-1-release-strategy.json').write_text(json.dumps(strategy))
    return rec, q_hit, q_gate, q_start2


def test_failure_states_show_the_recorded_joints_and_the_colliding_parts(tmp_path):
    vp = tool()
    rec, q_hit, q_gate, q_start2 = _record_with_failures(tmp_path)
    states = vp.plan_a_failure_states(rec, vp.strategy_records(rec))
    kinds = [s['kind'] for s in states]
    assert kinds == ['COLLISION', 'GATE', 'COLLISION']                    # precheck hit, gate-removed branch, contact start
    hit, gate, start = states
    assert hit['q'] == q_hit and [k for k, _ in hit['hits']] == ['link_3', 'site_layout_layout_part_155']
    assert '小臂 link_3' in hit['hits'][0][1] and 'part_155 BAS01-B200-L300-FZ_kj · 随升降升起' in hit['hits'][1][1]
    assert hit['layout'] == dict(lift_h_m=0.438, receiver_ids=('site_layout_layout_part_356',)) and hit['world'][0]['id'].endswith('155')
    assert not hit['final'] and gate['final'] and '126.0°' in '\n'.join(gate['lines'])   # the final gate reason merged into the branch
    assert start['final'] and start['q'] == q_start2 and [k for k, _ in start['hits']] == ['link_2', 'site_layout_layout_part_321']
    assert any('INVALID_START_CLEARANCE' in t and '该段起点' in t for t in start['lines'])
    # The gate rejection is explained by the branch that passed the gate and collided: shown first.
    assert vp.default_state(states) == 2                                  # a final non-gate reason wins
    assert vp.default_state([gate, hit]) == 1
    assert '★' in vp.state_title(1, states) and 'h 438 mm' in vp.state_title(0, states)
    assert vp.failure_summary(vp.strategy_records(rec)) == 'A 败：接近姿态门'


def test_failure_state_manager_draws_the_state_and_not_the_plan(tmp_path):
    vp = tool()
    from unloading_sim.workbench.single_carton import scene_view as sv
    from unloading_sim.workbench.single_carton.scene_view import display_joints
    rec, q_hit, *_ = _record_with_failures(tmp_path)
    st = vp.plan_a_failure_states(rec, vp.strategy_records(rec))[0]
    plan = dict(q_start=[0.] * 6)
    m = vp.state_manager(plan, dict(world=[]), [dict(id='box-1', pose=np.eye(4).tolist(), size_m=[.1, .1, .1])], ['记录'], st)
    assert m.plan is None and m.scene['world'] is st['world']             # nothing to play back; plan A's own scene
    q, source = display_joints(None, m, {})
    assert np.allclose(q, q_hit) and '不是实测' in source
    assert tv.layout_args(m) == dict(lift_h_m=0.438, receiver_ids=('site_layout_layout_part_356',))
    assert sv.display_hits(m) == st['hits'] and sv.hit_key('robot:link_3', {'link_3'}) and not sv.hit_key('robot:link_2', {'link_3'})
    assert vp.layout_key(m) == (0.438, ('site_layout_layout_part_356',))


def test_receiver_fit_failure_is_a_sketch_with_planning_extents():
    if not (ROOT / SITE_LAYOUT['manifest']).exists():
        pytest.skip('private site layout assets not present')
    from unloading_sim.workbench.single_carton import transverse_sync as ts
    config = dict(site_layout=SITE_LAYOUT, site=dict(workspace_bounds_m=BOUNDS), release_strategy=_policy_config())
    R = np.array([[np.cos(.3), -np.sin(.3), 0], [np.sin(.3), np.cos(.3), 0], [0, 0, 1]])
    box = dict(id='box-1', pose=np.eye(4), size_m=[.175, .133, .113]); box['pose'][:3, :3] = R; box['pose'][:3, 3] = [-.6, -.2, .3]
    sk = tv.receiver_fit_sketch(config, box, -0.046)
    assert np.allclose(sk['pose'][:3, :3], R)                             # plan A's attitude kept
    # Extents are planning's own containment of the carton (independent of the position).
    from unloading_sim.workbench.single_carton.transverse_plan import mechanism
    from types import SimpleNamespace
    mech, T, _, _ = mechanism(SimpleNamespace(site=config))
    frame = ts.mechanism_part_frame(mech, T, config['release_strategy']['transverse']['receiver_part_pattern'], -0.046)
    ref = ts.containment(ts.corners(box['pose'], box['size_m']), frame, config['release_strategy']['transverse']['edge_reserve_m'])
    assert sk['extent_m'] == ref['extent_m'] and sk['usable_m'] == ref['usable_m']
    inside = ts.containment(ts.corners(sk['pose'], box['size_m']), frame, 0.)
    # Centred across the belt and the sync drop above it (a sketch: 0.1 mm, the belt axes are not exactly level).
    assert abs(inside['shortfall_m']['x_minus'] - inside['shortfall_m']['x_plus']) < 1e-4
    assert abs(ts.corners(sk['pose'], box['size_m'])[:, 2].min() - (frame['top_z'] + 0.05)) < 1e-4
