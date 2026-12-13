"""User 2026-12-13 "最近的几个对话都在调试真机测试中的顶3、中2、下3这8箱的连续卸货问题，问题主要集中在'隔远了底层顶吸够不着'和'隔近了
上层箱子无法脱垛'这两大问题上，我要你去解决这两个问题，目前所有的条件、门控和layout都允许你修改": detach_outward_rise.amount_m,
contact_search.top_contact.precontact_m and grip_face_policy (top grip at or below a height, front grip above it). Literal
geometry; no feasibility claim."""
import numpy as np
import pytest

from test_base_shift_layers_20261212 import front_samples, top_bound_box
from test_stack_closer_top_grip_20261211 import BASIS, CENTRE, MEASURED, PLANE_ABOVE, front_box, search, tool, top_samples, topology
from unloading_sim.workbench.single_carton import planner as P
from unloading_sim.workbench.single_carton import top_grip as TG
from unloading_sim.workbench.single_carton.geometry import contact_candidates, contact_search_settings, top_contact_settings

TOP_Z = CENTRE[2]+MEASURED[0]/2+PLANE_ABOVE          # the test carton's measured top plane: 0.288 m


def front_with_support():
    """A front-bound carton whose front face carries measured seal support (the front rebinding of a top-bound one)."""
    top = top_bound_box(); pts, valid = front_samples(top)
    return TG.rebind_to_front_face(top, pts, valid, np.ones(valid.shape, bool))[0]


def rise(**kw):
    return dict(detach_outward_rise=dict(dict(mode='WORLD_Z', basis=BASIS), **kw))


def test_rise_amount_default_and_validation():
    assert P.detach_outward_rise_amount({}) == .01 and P.detach_outward_rise_amount(rise()) == .01
    assert P.detach_outward_rise_amount(rise(amount_m=.04, amount_basis=BASIS)) == .04
    assert P.detach_outward_rise(rise(amount_m=.04, amount_basis=BASIS)) == 'WORLD_Z'
    for bad, reason in ((rise(amount_m=.04), 'BASIS_REQUIRED'), (rise(amount_m=.2, amount_basis=BASIS), 'AMOUNT_INVALID'),
                        (rise(amount_m=.005, amount_basis=BASIS), 'AMOUNT_INVALID'), (rise(amount_m='4cm', amount_basis=BASIS), 'AMOUNT_INVALID')):
        with pytest.raises(ValueError, match=reason):
            P.detach_outward_rise(bad)
    # The default keeps the original arithmetic: at least 10 mm world Z.
    g = np.eye(4); P.add_outward_rise(g, np.eye(4), dict(pose=np.eye(4).tolist()), 'WORLD_Z'); assert g[2, 3] == .01
    g = np.eye(4); g[2, 3] = .03; P.add_outward_rise(g, np.eye(4), dict(pose=np.eye(4).tolist()), 'WORLD_Z', .04)
    assert np.isclose(g[2, 3], .04)


def test_outward_profiles_rise_the_configured_amount():
    from types import SimpleNamespace
    box = front_with_support(); cand = contact_candidates(box, tool(), topology(), search(top=False))[0]
    T = np.asarray(cand['tcp_pose'])
    base = dict(detach_outward_clearance_m=[.06, .02], detach_pull_extent=dict(mode='ALONG_PULL_DIRECTION', basis=BASIS))
    for amount in (None, .04):
        site = dict(base, **(rise(amount_m=amount, amount_basis=BASIS) if amount else rise()))
        fake = SimpleNamespace(site=site, detach_goals=P.SinglePlanner.detach_goals, cycle_policy=None)
        goals = dict(P.SinglePlanner.allowed_detach_goals(fake, T, box, cand))
        for name in ('OUTWARD', 'OUTWARD_020MM'):
            assert np.isclose(goals[name][2, 3]-T[2, 3], amount or .01)
        # The vertical exit profiles are not OUTWARD profiles: unchanged.
        assert np.isclose(goals['VERTICAL_CLEARANCE'][0, 3], T[0, 3])
    rec = P.detach_rise_record(rise(amount_m=.04, amount_basis='x'), box)
    assert rec['amount_rule'] == 'AT_LEAST_AMOUNT_M_WORLD_Z_RISE' and rec['amount_m'] == .04 and rec['amount_basis'] == 'x'
    assert P.detach_rise_record(rise(), box)['amount_rule'] == 'UP_TO_10_MM_WORLD_Z_RISE_UNCHANGED_AMOUNT'


def test_top_precontact_only_for_top_grips():
    box = front_box(); pts, valid = top_samples(box)
    top, _ = TG.rebind_to_top_face(box, pts, valid, np.ones(valid.shape, bool))
    s = search(); s['top_contact'] = dict(s['top_contact'], precontact_m=.02, precontact_basis=BASIS)
    for c in contact_candidates(top, tool(), topology(), s):
        assert np.allclose(np.asarray(c['precontact_pose'])[:3, 3]-np.asarray(c['tcp_pose'])[:3, 3], [0, 0, .02])
        assert c['contact_search']['top_contact']['precontact_m'] == .02
    # A front grip keeps contact_search.precontact_m (6 cm along the face normal).
    c = contact_candidates(front_with_support(), tool(), topology(), s)[0]
    assert np.isclose(np.linalg.norm(np.asarray(c['precontact_pose'])[:3, 3]-np.asarray(c['tcp_pose'])[:3, 3]), .06)
    for bad in (dict(precontact_m=.02), dict(precontact_m=.01, precontact_basis=BASIS), dict(precontact_m=.2, precontact_basis=BASIS)):
        with pytest.raises(ValueError, match='CONTACT_TOP_CONTACT_PRECONTACT_INVALID'):
            contact_search_settings(dict(search(), top_contact=dict(search()['top_contact'], **bad)))
    assert 'precontact_m' not in top_contact_settings(search()['top_contact'])


def policy(z):
    return dict(mode='TOP_FACE_AT_OR_BELOW_HEIGHT_ELSE_FRONT', max_top_z_m=z, basis=BASIS)


def test_grip_face_policy_rebinds_by_the_measured_top_height():
    assert np.isclose(TG.measured_top_z(front_box()), TOP_Z) and TG.bound_face_kind(front_box()) == 'front'
    box = front_box(); pts, valid = top_samples(box); mask = [np.ones(valid.shape, bool)]
    # Top at or below the limit: the front-bound carton is gripped on its measured top.
    out, rec = TG.apply_grip_face_policy([box], policy(.36), pts, valid, mask)
    assert rec[0]['result'] == 'REBOUND_TO_TOP' and TG.bound_face_kind(out[0]) == 'top'
    assert out[0]['faces'][0]['face'] == 'measured_top_rebound' and out[0]['quality']['grip_face_policy']['wanted_face'] == 'top'
    assert np.isclose(TG.measured_top_z(out[0]), TOP_Z)
    # Above it: kept on its front (the same object).
    out, rec = TG.apply_grip_face_policy([box], policy(.25), pts, valid, mask)
    assert rec[0]['result'] == 'KEPT_BOUND_FACE' and out[0] is box
    # A top-bound carton above the limit is bound to its measured front.
    top = top_bound_box(); fpts, fvalid = front_samples(top)
    out, rec = TG.apply_grip_face_policy([top], policy(.25), fpts, fvalid, [np.ones(fvalid.shape, bool)])
    assert rec[0]['result'] == 'REBOUND_TO_FRONT' and TG.bound_face_kind(out[0]) == 'front'
    # Without a measured top plane the carton stays on its front; a refused rebinding keeps the binding.
    lone = dict(front_box(), observed_plane_models=front_box()['observed_plane_models'][:1])
    assert TG.apply_grip_face_policy([lone], policy(.36), pts, valid, mask)[1][0]['result'] == 'KEPT_BOUND_FACE'
    few = np.zeros(valid.shape, bool)
    out, rec = TG.apply_grip_face_policy([box], policy(.36), pts, valid, [few])
    assert rec[0]['result'] == 'REBINDING_REFUSED_BOUND_FACE_KEPT' and out[0] is box


def test_grip_face_policy_validation():
    assert TG.grip_face_settings(policy(.36))['max_top_z_m'] == .36
    for bad in (dict(policy(.36), mode='TOP'), dict(policy(.36), basis=''), policy(1.5), dict(policy(.36), extra=1), policy('0.36')):
        with pytest.raises(ValueError, match='GRIP_FACE_POLICY_INVALID'):
            TG.grip_face_settings(bad)


# ---- one base position (user 2026-12-13 "机械臂底座的位置只能有一个"): detach_side_step lift_m ----
from test_detach_side_step_20261210 import FACE, SETTING, _carton, _Line, _lin  # noqa: E402
from unloading_sim.workbench.single_carton import loaded_merge as lm  # noqa: E402
from unloading_sim.workbench.single_carton import side_detach as S  # noqa: E402

LIFT = dict(SETTING, step_m=.14, lift_m=.03, lift_basis='SYNTHETIC')


def test_side_step_lift_settings():
    p = S.policy(dict(detach_side_step=LIFT))
    assert p['lift_m'] == .03 and p['step_m'] == .14 and p['lift_basis'] == 'SYNTHETIC'
    assert 'lift_m' not in S.policy(dict(detach_side_step=SETTING))          # absent: unchanged
    assert S.issues(dict(SETTING, step_m=.14))                               # a long step only with a lift
    for bad in (dict(LIFT, lift_basis=''), dict(LIFT, lift_m=.1), dict(LIFT, lift_m=.001), dict(LIFT, lift_m=True),
                dict(LIFT, step_m=.25)):
        assert S.issues(bad), bad


def _right_with_lower_piece(top):
    """The right carton (y -0.023..0.127 of 102f3c75's right one, bottom 0.30) and an own adjacent contact plane on its
    -Y side made of the lower layer's top (normal +Y into the carton), reaching up to ``top``."""
    right = _carton(0, .052)
    v = np.array([[sx, sy, sz] for sx in (-.74, -.66) for sy in (-.12, -.023) for sz in (top - .1, top)])
    piece = dict(id='lower_top_adj', pose=np.eye(4).tolist(), convex_mesh=dict(vertices=v.tolist(), faces=[]), category='adjacent_contact',
                 supports_target_id='c0', support_plane=dict(normal_world=[0., 1., 0.], offset_m=.023))
    return right, piece


def test_lifted_carton_passes_over_the_lower_layer_top():
    right, piece = _right_with_lower_piece(.305)                            # 5 mm above the carton's bottom (0.30)
    out = S.side_step([right, piece], right, FACE, S.policy(dict(detach_side_step=SETTING)))
    assert not out['applies'] and out['reason'] == 'OWN_ADJACENT_CONTACT_PLANE_ON_THE_STEPPING_SIDE'
    out = S.side_step([right, piece], right, FACE, S.policy(dict(detach_side_step=LIFT)))
    assert out['applies'] and out['direction'][1] < -.99 and out['step_m'] == pytest.approx(.14)
    assert out['lift_m'] == .03 and out['own_planes_passed_over'] == ['lower_top_adj'] and out['lifted_bottom_z_m'] == pytest.approx(.33)
    # a piece reaching within the pass margin of the lifted bottom still forbids the step
    right, piece = _right_with_lower_piece(.33 - S.LIFT_PASS_MARGIN_M / 2)
    out = S.side_step([right, piece], right, FACE, S.policy(dict(detach_side_step=LIFT)))
    assert not out['applies'] and out['reason'] == 'OWN_ADJACENT_CONTACT_PLANE_ON_THE_STEPPING_SIDE'
    # the free gap is measured with the lifted height range: a carton beside whose top is under the lifted bottom by
    # more than the overlap rule no longer limits the step
    right, piece = _right_with_lower_piece(.2)
    low = _carton(5, -.12, z=.2)                                            # z 0.14..0.26, beside the carton on -Y
    assert S.side_step([right, piece, low], right, FACE, S.policy(dict(detach_side_step=LIFT)))['step_m'] == pytest.approx(.14)


def test_chain_corner_path_two_lines_equals_corner_path_three_lines_join():
    q0 = [0., 0., 0., 0., 0., 0.]; qa = [0., .03, 0., 0., 0., 0.]; qb = [.19, .03, 0., 0., 0., 0.]
    two = lm.corner_path(_lin(q0, qa), _lin(qa, qb, 60), _Line.tcp)
    chained = lm.chain_corner_path([_lin(q0, qa), _lin(qa, qb, 60)], _Line.tcp)
    assert np.array_equal(np.asarray(two['samples']), np.asarray(chained['samples']))
    for k in ('side_m', 'outward_m', 'corner_back_m', 'corner_cut_m', 'corner_angle_deg', 'line_start', 'line_axis'):
        assert np.allclose(two[k], chained[k]), k
    # lift 3 cm, side step 14 cm towards -Y, pull 25 cm: two rounded corners, no stop
    up = [0., 0., .03, 0., 0., 0.]; over = [0., -.14, .03, 0., 0., 0.]; out = [.25, -.14, .04, 0., 0., 0.]
    path = lm.chain_corner_path([_lin(q0, up, 6), _lin(up, over, 28), _lin(over, out, 50)], _Line.tcp)
    s = np.asarray(path['samples'])
    assert np.allclose(s[0], q0) and np.allclose(s[-1], out) and path['curved']
    assert path['leg_lengths_m'] == pytest.approx([.03, .14, float(np.hypot(.25, .01))]) and path['side_m'] == pytest.approx(.17)
    assert [c['angle_deg'] for c in path['corners']] == pytest.approx([90., 90.], abs=.5)
    step = np.linalg.norm(np.diff(s, axis=0), axis=1)
    assert step.max() <= lm.SAMPLE_STEP_RAD + 1e-12 and step.min() > 0
    for junction in (up, over):                                             # the junctions are cut, never reached
        assert np.linalg.norm(s - np.asarray(junction), axis=1).min() > 1e-3
    vmax = np.ones(6) * .1; amax = np.ones(6) * .2
    points, _ = lm.retime(path, _Line.tcp, vmax, amax, dict(velocity_m_s=.05, acceleration_m_s2=.1, rotation_rad_s=.5), .95)
    speeds = [np.linalg.norm(p['v']) for p in points]
    assert speeds[0] == 0 and speeds[-1] == 0 and min(speeds[1:-1]) > 0
    with pytest.raises(lm.MergeUnavailable, match='CORNER_CHAIN_NEEDS_TWO_LINES'):
        lm.chain_corner_path([_lin(q0, up)], _Line.tcp)


def test_after_lift_rules_split_the_detach_audit():
    """The passed-over own planes are dropped from the detach supports from the first state risen lift_m - back_m."""
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    original = [dict(id='lower_top_adj', plane={}), dict(id='rest', plane={})]
    side = dict(lift_m=.03, own_planes_passed_over=['lower_top_adj'])
    assert SinglePlanner.after_lift_supports(original, side) == [dict(id='rest', plane={})]
    assert SinglePlanner.after_lift_supports(original, dict(lift_m=.03)) == original
    ns = SimpleNamespace(coordinate_model=SimpleNamespace(tcp=_Line.tcp))
    path = [[0., 0., z, 0., 0., 0.] for z in np.linspace(0., .03, 31)] + [[0., -y, .03, 0., 0., 0.] for y in np.linspace(.001, .14, 20)]
    split = SinglePlanner.lift_split(ns, path, path[0], side, .01)
    assert split['state'] == 20 and path[20][2] == pytest.approx(.02) and split['rise_m'] == pytest.approx(.02)
    assert SinglePlanner.lift_split(ns, path[:15], path[0], side, .01) is None          # never risen enough
