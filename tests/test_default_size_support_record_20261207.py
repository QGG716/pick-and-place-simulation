"""User decisions 2026-12-07 (field job d1845009, frame be8ad081):
"缺失边界、取最大尺寸这条要取消掉，缺失边界，按默认尺寸" -> geometry.missing_boundary_policy DEFAULT_SIZE;
"与支撑体的碰撞，只记录，不否决" (scope "只限被抓的箱子") -> payload_support_contact RECORD_ONLY."""
import numpy as np
import pytest

from test_single_carton_planner import case  # noqa: F401
from test_single_carton_candidate_strategy import example
from test_single_carton_variable_geometry import measured_box
from unloading_sim.workbench.single_carton.config import issues
from unloading_sim.workbench.single_carton.geometry import recover, corners
from unloading_sim.workbench.single_carton.measured_envelope import (default_axis_extents, edge_summary,
                                                                     missing_boundary_policy)
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from unloading_sim.workbench.single_carton.rest_overlap import RULE as REST_OVERLAP_RULE

SINGLE = dict(mode='BOUND_BY_MAX_CARTON_EXTENT', basis='SYNTHETIC')
DEFAULT = dict(mode='DEFAULT_SIZE', size_m=[.17, .128, .101], basis='SYNTHETIC')
SUPPORT = dict(mode='PAYLOAD_SUPPORT_CONTACT_RECORD_ONLY', basis='SYNTHETIC')


def test_missing_boundary_policy_is_explicit_and_validated():
    assert missing_boundary_policy({}) is None
    assert missing_boundary_policy(dict(missing_boundary_policy=dict(mode='MAXIMUM_EXTENT'))) is None
    g = dict(max_carton_extent_m=.2, max_carton_extent_basis='X', missing_boundary_policy=DEFAULT)
    assert missing_boundary_policy(g)['size_m'] == [.17, .128, .101]
    for bad in (dict(DEFAULT, basis=' '), dict(DEFAULT, mode='X'), dict(DEFAULT, size_m=[.17, .128]),
                dict(DEFAULT, size_m=[.17, .128, 0]), dict(DEFAULT, size_m=[.25, .128, .101]), dict(DEFAULT, extra=1)):
        with pytest.raises(ValueError):
            missing_boundary_policy(dict(g, missing_boundary_policy=bad))
    c = example()
    assert not any('missing_boundary_policy' in e for e in issues(dict(c, geometry=dict(c['geometry'], missing_boundary_policy=DEFAULT))))
    assert any('missing_boundary_policy' in e for e in issues(dict(c, geometry=dict(c['geometry'], missing_boundary_policy=dict(DEFAULT, basis='')))))


def test_length_width_face_toward_the_robot_keeps_the_height_as_the_thickness():
    # user 2026-12-07: 175 x 133 x 113 mm, "最近的测试都是长宽这一面面向机械臂"
    size, facing = [.175, .133, .113], 'LENGTH_WIDTH_FACE_TOWARD_ROBOT'
    assert default_axis_extents(size, [.173, .131, .001], facing)[0] == [.175, .133, .113]
    assert default_axis_extents(size, [.130, .173, .001], facing)[0] == [.133, .175, .113]
    # a partly hidden face (spans 0.11 x 0.13): the closest-span rule would make the thickness 0.175
    assert default_axis_extents(size, [.11, .13, .001])[0][2] == .175
    assert default_axis_extents(size, [.11, .13, .001], facing)[0][2] == .113
    g = dict(max_carton_extent_m=.2, max_carton_extent_basis='X')
    assert missing_boundary_policy(dict(g, missing_boundary_policy=dict(DEFAULT, size_m=size, facing=facing)))['facing'] == facing
    with pytest.raises(ValueError):
        missing_boundary_policy(dict(g, missing_boundary_policy=dict(DEFAULT, facing='X')))


def test_default_dimensions_follow_the_visible_face_and_the_thickness_takes_the_third():
    # field frame be8ad081: the left carton's face 0.173 x 0.131, the right one's 0.130 x 0.173
    assert default_axis_extents([.17, .128, .101], [.173, .131, .001])[0] == [.17, .128, .101]
    assert default_axis_extents([.17, .128, .101], [.130, .173, .001])[0] == [.128, .17, .101]
    # a carton showing its 170 x 101 face: the thickness is the 128
    assert default_axis_extents([.17, .128, .101], [.168, .099, .001])[0] == [.17, .101, .128]


def test_a_lone_face_gets_the_default_thickness_instead_of_the_maximum_extent():
    size = (.17, .128, .101)
    p, m, c, R = measured_box(size, angles=(0, 0, 0))
    old = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.2, single_face=SINGLE)
    new = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.2, single_face=SINGLE, missing_policy=DEFAULT)
    back = lambda b: next(i for i in b['uncertainty']['intervals'] if (i['axis'], i['side']) == (2, -1))
    assert back(old)['method'] == 'MISSING_BOUNDARY_MAXIMUM_EXTENT' and old['size_m'][2] >= .2
    assert back(new)['method'] == 'MISSING_BOUNDARY_DEFAULT_SIZE'
    assert back(new)['default_size']['default_m'] == .101 and back(new)['default_size']['basis'] == 'SYNTHETIC'
    assert .101 <= new['size_m'][2] <= .101+.01
    defaults = new['uncertainty']['missing_boundary_policy']['axis_defaults_m']   # face axes follow the measured spans
    assert sorted(defaults[:2]) == [.128, .17] and defaults[2] == .101
    assert '缺边按默认尺寸' in edge_summary(new)
    # visible-face edges with direct evidence are unchanged
    direct = lambda b: [(i['axis'], i['side'], i['outer_m']) for i in b['uncertainty']['intervals'] if i['method'] == 'DIRECT_DEPTH_BOUNDARY']
    assert direct(new) == direct(old)
    pose = np.eye(4); pose[:3, :3] = R; pose[:3, 3] = c
    T = np.asarray(new['pose'], float); local = (corners(pose, size)-T[:3, 3])@T[:3, :3]
    assert np.all(abs(local) <= np.asarray(new['size_m'])/2+1e-9)   # a carton of the default size stays inside


def _world(box):
    plane = dict(normal_world=[0., 0., 1.], offset_m=float(np.min(np.asarray(box['corners_m'])[:, 2])))
    world = [dict(id=box['id'], pose=box['pose'], size=box['size_m'], category='carton'),
             dict(id='stack_sup', pose=np.eye(4).tolist(), size=[.1, .1, .1], category='confirmed_stack_support', supports_target_id='other'),
             dict(id='obs_sup', pose=np.eye(4).tolist(), size=[.1, .1, .1], category='observed_support'),
             dict(id='rest_piece', pose=np.eye(4).tolist(), size=[.1, .1, .1], category='adjacent_contact', rule=REST_OVERLAP_RULE),
             dict(id='neighbour_adj', pose=np.eye(4).tolist(), size=[.1, .1, .1], category='adjacent_contact', supports_target_id='x'),
             dict(id='obstacle', pose=np.eye(4).tolist(), size=[.1, .1, .1], category='observed')]
    supports = [dict(id='rest_piece', plane=plane), dict(id='neighbour_adj', plane=plane, kind='ADJACENT_CONTACT')]
    return world, supports


def test_payload_support_contact_is_validated():
    c = example()
    assert not any('payload_support_contact' in e for e in issues(dict(c, payload_support_contact=SUPPORT)))
    for bad in (dict(SUPPORT, basis=''), dict(SUPPORT, mode='X'), dict(SUPPORT, extra=1)):
        assert any('payload_support_contact' in e for e in issues(dict(c, payload_support_contact=bad))), bad
    assert any('payload_support_contact' in e for e in issues(dict(c, planning_module='NATIVE', payload_support_contact=SUPPORT)))


def test_loaded_requests_allow_every_support_body_for_the_carried_carton_only(case):
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box)
    connected = p.site['topology']['connected_cup_ids']
    candidate = dict(target_lip_contact_ids=connected[:2], active_ids=connected[:1], face=box['faces'][0])
    attach = np.eye(4)
    before = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    assert 'payload_support_record_only' not in before
    assert [s['id'] for s in before['single_carton_contact']['supports']] == ['rest_piece', 'neighbour_adj']
    p.site = dict(p.site, payload_support_contact=SUPPORT)
    ctx = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    pairs = {tuple(x) for x in ctx['allowed_pairs']}
    for sid in ('stack_sup', 'obs_sup', 'rest_piece'):
        assert (box['id'], sid) in pairs
    assert (box['id'], 'obstacle') not in pairs
    # a measured touching neighbour keeps its plane rule; the support pieces have none
    assert [s['id'] for s in ctx['single_carton_contact']['supports']] == ['neighbour_adj']
    record = ctx['payload_support_record_only']
    assert record['basis'] == 'SYNTHETIC' and record['object_ids'][0] == 'rest_piece'
    assert sorted(record['object_ids']) == ['obs_sup', 'rest_piece', 'stack_sup']
    assert ctx['single_carton_contact']['payload_support_record_only'] == dict(basis='SYNTHETIC', object_ids=record['object_ids'])
    # pair order as the worker derives it: lips, the kept supports, then the record-only support bodies
    s0 = record['pairs_start']
    assert ctx['allowed_pairs'][s0:s0+4] == [[box['id'], x] for x in ['neighbour_adj'] + record['object_ids']]
    # the record re-check restores exactly the unchanged request (same pairs in the same order)
    restored = SinglePlanner.without_payload_support_permission(ctx)
    assert restored['allowed_pairs'] == before['allowed_pairs']
    assert restored['single_carton_contact'] == before['single_carton_contact']
    assert 'payload_support_record_only' not in restored
    # unloaded stages (robot, tool and cups) are unchanged
    for stage in ('approach', 'contact'):
        a = p.context([0.]*6, world, box, candidate, stage)
        assert 'payload_support_record_only' not in a
        assert not any(x[0] == box['id'] and x[1] in ('stack_sup', 'obs_sup') for x in a['allowed_pairs'])
    assert p.record_runner('payload_support_contact') == p.record_payload_support_contacts
    ready = dict(capabilities=dict(bounded_single_carton_planning=True))
    with pytest.raises(ValueError, match='NATIVE_WORKER_UPDATE_REQUIRED_FOR_PAYLOAD_SUPPORT_RECORD_ONLY'):
        p.worker_ready(ready)
