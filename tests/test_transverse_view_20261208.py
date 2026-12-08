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
