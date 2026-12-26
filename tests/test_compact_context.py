"""compact_check_context: option validation, request scope, scene delta and the vectorised box prefilter (2026-12-26).
Native equivalence: tools/check_compact_context.py; docs/evidence/20261226_compact_context."""
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import compact_context as cc
from unloading_sim.workbench.single_carton.geometry import obb_overlap_depth, possible_overlaps

ON = dict(compact_check_context=dict(basis='test'), scene_handles=True, collision_check_mode='TWO_LEVEL', adaptive_constraints='PER_BODY')
REQUEST = dict(op='validate', allowed_pairs_source='NATIVE_FROM_SPEC', single_carton_contact={}, scene_fingerprint='u',
               clearance_policy=dict(schema='eco65_native_single_carton_clearance_v1'))
SENT = dict(check_context='COMPACT')


def test_option():
    assert not cc.enabled({}) and not cc.enabled(None) and cc.enabled(ON) and cc.config_issues({}) == [] and cc.config_issues(ON) == []
    for change in (dict(scene_handles=False), dict(collision_check_mode='EXACT'), dict(adaptive_constraints='PER_GROUP'), dict(planning_module='NATIVE'),
                   dict(compact_check_context='ON'), dict(compact_check_context=dict(basis=' ')), dict(compact_check_context=dict(basis='x', extra=1))):
        assert cc.config_issues(dict(ON, **change)), change


@pytest.mark.parametrize('change,sent', [
    ({}, True), (dict(op='plan', pipeline_id='pilz_industrial_motion_planner'), True), (dict(op='plan', pipeline_id='ompl'), False), (dict(op='plan'), False),
    (dict(op='sc_ik_batch'), False), (dict(allowed_pairs=[]), False), (dict(probe_states=[]), False), (dict(process_policy={}), False),
    (dict(allowed_pairs_source='REQUEST'), False), (dict(single_carton_contact=None), False), (dict(clearance_policy=dict(schema='other')), False)])
def test_only_requests_the_worker_accepts(change, sent):
    assert cc.fields(ON, dict(REQUEST, **change)) == (SENT if sent else {}) and cc.fields({}, dict(REQUEST, **change)) == {}


def test_scene_delta_is_the_same_world_or_nothing():
    uploaded = [dict(id=str(i)) for i in range(30)]; released = dict(id='3', category='released_carton')
    world = [o for o in uploaded if o['id'] != '3']+[released]
    delta = cc.scene_delta(uploaded, world)
    assert delta == dict(remove=['3'], add=[released])
    assert [o for o in uploaded if o['id'] not in delta['remove']]+delta['add'] == world
    assert cc.scene_delta(uploaded, list(uploaded)) is None                       # no change: not a delta
    assert cc.scene_delta(uploaded, [dict(o) for o in uploaded]) is None          # other objects
    assert cc.scene_delta(uploaded, uploaded[1:3]+uploaded[:1]+uploaded[3:]) is None  # another order
    assert cc.scene_delta(uploaded, [released]+world[:-1]) is None                # added in front
    assert cc.scene_delta(uploaded, uploaded+[dict(id=f'n{i}') for i in range(9)]) is None


def test_requests_carry_the_handle_or_the_change():
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    uploaded = [dict(id=str(i)) for i in range(5)]; world = uploaded[1:]+[dict(id='0', category='released_carton')]
    def planner(site):
        p = SimpleNamespace(site=site, scene_world=uploaded, scene_fingerprint='u', scene_handle=lambda *a: 'h')
        p.with_scene_delta = lambda *a: SinglePlanner.with_scene_delta(p, *a)
        return p
    send = lambda site, **k: SinglePlanner.with_scene_handle(planner(site), dict(REQUEST, **k), None, None)
    assert send(ON, world=uploaded) == dict(REQUEST, scene_handle='h', **SENT)
    assert send({}, world=uploaded) == dict(REQUEST, scene_handle='h')
    assert send(ON, world=world, scene_fingerprint='r') == dict(REQUEST, scene_fingerprint='r', scene_handle='h', scene_delta=dict(remove=['0'], add=world[-1:]), **SENT)
    whole = dict(REQUEST, world=world, scene_fingerprint='r')
    assert send({}, world=world, scene_fingerprint='r') == whole and send(dict(ON), world=world) == dict(REQUEST, world=world)
    assert send(ON, world=world, scene_fingerprint='r', op='plan', pipeline_id='ompl') == dict(whole, op='plan', pipeline_id='ompl')


def rotation(rng):
    q = np.linalg.qr(rng.normal(size=(3, 3)))[0]
    return q*np.sign(np.linalg.det(q))


def test_prefilter_never_drops_a_box_the_exact_rule_accepts():
    rng = np.random.default_rng(6518); seen = 0
    for k in range(40):
        A = np.eye(4); A[:3, :3] = rotation(rng) if k % 4 else np.eye(3); half = rng.uniform(.05, .2, 3); boxes = []
        for i in range(60):
            T = np.eye(4); T[:3, :3] = rotation(rng) if i % 3 else A[:3, :3]; T[:3, 3] = rng.uniform(-.5, .5, 3)
            boxes.append(dict(id=str(i), pose=T.tolist(), size=rng.uniform(.02, .3, 3).tolist()))
        boxes.append(dict(id='mesh', convex_mesh={}))
        for above in (0., -.05):
            near = possible_overlaps(A, half, boxes, above)
            exact = {id(o) for o in boxes[:-1] if obb_overlap_depth(A, half, o['pose'], np.asarray(o['size'])/2) > above}
            assert exact == near; seen += len(exact)
    assert seen > 500 and possible_overlaps(np.eye(4), [1, 1, 1], [], 0.) == set()


def test_debug_removal_equals_the_unfiltered_rule(monkeypatch):
    from unloading_sim.workbench.single_carton import debug_obstacles as d
    rng = np.random.default_rng(1); site = dict(debug_near_target_obstacles=dict(mode=d.MODE, near_m=.03, front_corridor_m=.2, basis='t'))
    world = []
    for i in range(300):
        T = np.eye(4); T[:3, :3] = rotation(rng) if i % 2 else np.eye(3); T[:3, 3] = rng.uniform(-.5, .5, 3)
        world.append(dict(id=str(i), category='observed' if i % 5 else 'carton', pose=T.tolist(), size=rng.uniform(.01, .1, 3).tolist()))
    boxes = [dict(id='a', pose=np.eye(4).tolist(), size_m=[.2, .3, .25])]
    fast = d.apply(site, world, boxes, lambda w, b: [])
    monkeypatch.setattr(d, 'possible_overlaps', lambda *a: {id(o) for o in world})
    assert fast == d.apply(site, world, boxes, lambda w, b: []) and fast[1]['removed_count'] > 5
    assert {e['rule'] for o in fast[1]['removed'] for e in o['near_targets']} == {'NEAR_ENVELOPE', 'FRONT_CORRIDOR'}


def test_config_tool_switches_it_on():
    import importlib.util
    from pathlib import Path
    spec = importlib.util.spec_from_file_location('planning_speed_config', Path(__file__).resolve().parents[1]/'tools/planning_speed_config.py')
    tool = importlib.util.module_from_spec(spec); spec.loader.exec_module(tool)
    out = tool.switched_on({k: v for k, v in ON.items() if k != 'compact_check_context'})
    assert cc.enabled(out) and cc.config_issues(out) == []


def test_shared_upload_has_the_bytes_of_the_plain_one():
    from unloading_sim.workbench import binary_frames as b
    mesh = [[float(i), .5, -1.] for i in range(40)]
    world = [dict(id=f'o{i}', pose=np.eye(4).tolist(), size=[.1, .2, .3], **(dict(convex_mesh=dict(vertices=mesh)) if i % 3 == 0 else {})) for i in range(7)]
    request = dict(op='sc_scene_upload', identity=dict(z=1, a='布局'), world=world, scene_fingerprint='f', request_id='3', zz=1)
    shared = b.Shared(world)
    assert b.encode(b.REQUEST, 9, dict(request, world=shared)) == b.encode(b.REQUEST, 9, request) == b.encode(b.REQUEST, 9, dict(request, world=shared))
    path = dict(request, probe_path=mesh)                                       # another block: plain numbering
    assert b.encode(b.REQUEST, 9, dict(path, world=shared)) == b.encode(b.REQUEST, 9, path)


def _random_world(rng, n, spread=.5):
    world = []
    for i in range(n):
        T = np.eye(4); T[:3, :3] = rotation(rng) if i % 2 else np.eye(3); T[:3, 3] = rng.uniform(-spread, spread, 3)
        o = dict(id=str(i), pose=T.tolist())
        if i % 7 == 0:
            o['convex_mesh'] = dict(vertices=rng.uniform(-.1, .1, (12, 3)).tolist())
        elif i % 11 == 0:
            o = dict(id=str(i), category='no geometry')
        else:
            o['size'] = rng.uniform(.01, .2, 3).tolist()
        world.append(o)
    return world


def test_passive_cups_equal_the_test_of_every_object(monkeypatch):
    from unloading_sim.workbench.single_carton import passive_cups as pc
    rng = np.random.default_rng(3); hits = 0
    for _ in range(12):
        world = _random_world(rng, 150); T = np.eye(4); T[:3, :3] = rotation(rng)
        angle = np.linspace(0, 2*np.pi, 16, endpoint=False)
        rings = {f'c{k}': (np.c_[.015*np.cos(angle), .015*np.sin(angle), 0*angle]+[.05*k-.1, 0, 0]).tolist() for k in range(5)}
        candidate = dict(tcp_pose=T.tolist(), target_lip_rings_tcp=rings, expected_passively_closed_ids=list(rings))
        policy = pc.policy(dict(passive_cup_neighbour=dict(mode=pc.MODE, basis='t')))
        fast = pc.facing(candidate, world, dict(id='1'), policy)
        with monkeypatch.context() as m:
            m.setattr(pc, '_bounds', lambda o: (np.full((len(o), 3), -np.inf), np.full((len(o), 3), np.inf)))
            assert fast == pc.facing(candidate, world, dict(id='1'), policy)
        hits += fast['count']
    assert hits > 10


def test_landing_pose_equals_the_scan_of_every_object():
    from unloading_sim.workbench.single_carton import cycle_structure as cs
    rng = np.random.default_rng(4)
    for k in range(60):
        world = _random_world(rng, 80)+[dict(id='floor', pose=(np.eye(4)+np.outer([0, 0, 1, 0], [0, 0, 0, -1.])).tolist(), size=[4., 4., .1])]
        P = np.eye(4); P[:3, :3] = rotation(rng) if k % 2 else np.eye(3); P[:3, 3] = rng.uniform(-.3, .3, 3); size = [.2, .15, .1]
        half = np.asarray(size)/2; signs = np.array([[i, j, m] for i in (-1, 1) for j in (-1, 1) for m in (-1, 1)], float)
        corners = (P[:3, :3]@(signs*half).T).T+P[:3, 3]; bottom = float(corners[:, 2].min())
        feet = corners[np.argsort(corners[:, 2])[:4]][:, :2].tolist()+[P[:2, 3].tolist()]; best = support = None
        for o in world:
            if o['id'] == '5':
                continue
            for x, y in feet:
                top = cs._vertical_line_top(o, x, y)
                if top is not None and top <= bottom+1e-6 and (best is None or top > best):
                    best, support = top, o['id']
        Q, evidence = cs.landing_pose(P, size, world, exclude=('5',))
        assert (evidence['landing_top_z_m'], evidence['support_id']) == (best, support) and Q[2, 3] == P[2, 3]+(best-bottom)
