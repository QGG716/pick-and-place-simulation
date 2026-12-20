"""Offline regression checks for exposed tops, scissor sweep and side delivery."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from test_layered_pick_20261219 import front_box
from unloading_sim.workbench.single_carton import (
    layered_job as job, layered_lift as lift, layered_release as release, loaded_merge,
)


@pytest.mark.parametrize("enabled,raw,robot,expected", [
    (False, False, False, "SWEEP_STACK_BLOCKED"),
    (True, False, False, "CLEAR"),
    (True, True, False, "SWEEP_STACK_BLOCKED"),
    (True, False, True, "SWEEP_ROBOT_BLOCKED"),
])
def test_stack_permission_is_limited_to_idle_stack_sweep(monkeypatch, enabled, raw, robot, expected):
    monkeypatch.setattr(lift, 'robot_sweep_model', lambda *args: NS(world_solids=lambda q: [{}]))
    monkeypatch.setattr(lift, 'swept_hit', lambda *args: dict(pair=['arm', 'scissor']) if robot else None)
    part = dict(id='lift_interior_envelope', role='LIFT_TOP', pose=np.eye(4), size=[.1]*3)
    height = NS(sensor=dict(uncertainty_m=.005), T_base_cad=np.eye(4),
                mechanism=NS(boxes=lambda *args: [part]))
    planner = NS(init=dict(parameters=dict(robot_description='fixture')), coordinate_model=None,
                 site=dict(pair_clearance=dict(clearance_m=.0015), layered_pick=dict(lift_stack_record_only=enabled)))
    stack = dict(id='support', category='confirmed_stack_support', pose=np.eye(4), size=[.1]*3)
    world = [stack] + ([dict(stack, id='obstacle', category='observed')] if raw else [])
    box = dict(id='carton', pose=np.eye(4), size_m=[.1]*3)
    report = lift.sweep(planner, height, np.zeros(6), 0, .1, [box], dict(world=world))
    assert report['status'] == expected
    if enabled and raw:
        assert report['pair'][1]=='obstacle'
    if expected=='CLEAR':
        assert {r['pair'][1] for r in report['record_only']} == {'support','carton'}
        assert all(len(r['samples'])==3 for r in report['record_only'])


def test_refresh_requires_unique_geometric_match_with_measured_top():
    previous = front_box()
    fresh = dict(front_box(), detection_index=8)
    assert job.match_exposed_top(previous,[fresh])==8
    assert job.match_exposed_top(previous,[fresh,dict(fresh, detection_index=9)]) is None
    fresh['observed_plane_models'].pop()
    assert job.match_exposed_top(previous,[fresh]) is None
    assert job.match_exposed_top(previous,[]) is None


def test_bottom_margin_independent_of_bound_face_and_includes_belt_uncertainty():
    box = dict(front_box(), grip_face='front')
    z = job.release_margin(box, .005, .0015)
    assert z['bottom_extension_m']==pytest.approx(.007)
    assert z['remaining_m']==pytest.approx(.0365)
    box['size_m'][0] += .08
    assert job.release_margin(box, .005, .0015)['remaining_m']<0


def test_upper_followup_keeps_front_grip_and_bounded_transverse_points():
    b = dict(front_box(), grip_face='front', layer_measurement=dict(layer='UPPER'))
    policy = dict(position_region=dict(x_m=[-.15,-.05], y_m=[-.32,-.28]))
    belts = [dict(id='belt',x_m=[-.5,-.25], y_m=[-.5,-.12], reserve_m=.01)]
    assert all(p['receiver'] is None for p in release.points([b],policy,belts))
    b['layer_measurement']['upper_followup_transverse']=True
    rows = release.points([b],policy,belts)
    assert len({tuple(p['xy']) for p in rows})==3
    assert all(p['receiver']==belts[0] for p in rows)


def test_yz_curve_preserves_axis_and_clearance_without_a_wrist_flip():
    from unloading_sim.workbench.ui import URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import CoordinateModel
    tool = np.eye(4)
    tool[2,3] = .14275
    model = CoordinateModel(URDF,URDF_SHA,np.eye(4),NS(matrix=tool))
    start = np.radians([-17., 66., -116., -130., -107., -179.])
    goal = np.radians([73., -5., -117., -58., -17., -179.])
    q = loaded_merge.yz_transfer(start,goal)
    assert np.allclose(q[[0,-1]], [start,goal])
    assert np.max(abs(np.diff(q,axis=0))) <= loaded_merge.SAMPLE_STEP_RAD
    poses = np.array([model.tcp(row) for row in q[::10]])
    assert np.max(abs(poses[:,:3,2]-[-1.,0.,0.]))<1e-4
    assert poses[:,0,3].min() > model.tcp((start+goal)/2)[0,3]+.025
    assert poses[:,2,3].max() < .34
    seed = release.yz_seed(model, model.tcp(goal), start)
    assert model.tcp(seed)[:3,3] == pytest.approx(model.tcp(goal)[:3,3],abs=.0001)


@pytest.mark.parametrize("condition,expected", [
    ("matching", True), ("wrong_removal", False), ("same_observation", False),
    ("gap", False), ("another_job", False), ("ambiguous", False),
])
def test_recorded_refresh_never_skips_rounds_or_guesses_identity(monkeypatch, tmp_path, condition, expected):
    import importlib.util
    from pathlib import Path
    folder = Path(__file__).resolve().parents[1]/"docs/evidence/20261220_layered_r3"
    monkeypatch.syspath_prepend(str(folder))
    spec = importlib.util.spec_from_file_location("r4_replay_chain", folder/"chain.py")
    chain = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(chain)
    initial = dict(key="old", job="A", round=1, task=str(tmp_path), preplan=False, historical_target=2)
    follower = dict(key="following", job="A", round=2, preplan=True, historical_target=3)
    new = dict(key="fresh", job="B" if condition=="another_job" else "A",
               round=4 if condition=="gap" else 3, preplan=False, historical_target=1)
    (tmp_path/"observation.json").write_text('{"observation_id":"old"}')
    monkeypatch.setattr(chain,"cases",lambda: iter([initial, follower, new]))
    scene = dict(observation_id="old" if condition=="same_observation" else "fresh")
    fresh = [dict(front_box(), detection_index=1)]
    if condition=="ambiguous":
        fresh.append(dict(front_box(), detection_index=2))
    monkeypatch.setattr(chain,"inputs",lambda row: ({},scene,fresh,tmp_path))
    old = dict(front_box(),id="pending",detection_index=5)
    boxes = [dict(id="first",detection_index=2), dict(id="second",detection_index=3), old]
    session = NS(taken={"first"} if condition=="wrong_removal" else {"first","second"})
    link = chain.next_observation(initial, boxes, session, [old])
    assert (link is not None) is expected
    if link:
        assert link[-1]["matched_indices"]==[[5,1]]
        assert link[-1]["removed"]==[2,3]
