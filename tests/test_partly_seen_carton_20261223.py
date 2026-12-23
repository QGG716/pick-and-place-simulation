"""Field job aa31c423, round 3 (2026-12-23): the fourth layer (210 x 138 x 113 mm cartons) was refused before any search. The
fronts ran out of the image (35 / 67 / 95 mm of 113 seen), two cartons matched the 168 mm high type, and the envelopes
overlapped the CAD cross belts 12-18 mm. User: "箱体看不全是常态，算法要能从已有的测定去匹配已知的箱型" and "与剪叉和横带的重叠，
现实中都不存在，全部豁免"."""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton import measured_envelope as me
from unloading_sim.workbench.single_carton import payload_neighbour as pn
from test_front_over_lower_carton_20261223 import geometry

WHOLE = [False, False]


def missing():
    return me.missing_boundary_policy(geometry())


@pytest.mark.parametrize('span,seen', [((.204, .139), .035), ((.203, .139), .067), ((.206, .139), .095)])
def test_field_fronts_get_the_type_height(span, seen):
    height, record = me.type_height(missing(), span, seen, WHOLE)
    assert height == pytest.approx(.113) and record['carton_type'] == 'LARGE_213'


@pytest.mark.parametrize('span,seen,cut,result', [
    # the whole 107 mm side of a small carton; the same top also fits the 168 type standing 233 mm high
    ((.168, .131), .107, WHOLE, 'SEEN_TO_THE_TYPE_THICKNESS'),
    ((.168, .131), .050, WHOLE, 'MATCHING_TYPES_DIFFER_IN_THICKNESS'),
    ((.206, .139), .104, WHOLE, 'SEEN_TO_THE_TYPE_THICKNESS'),
    ((.206, .139), .130, WHOLE, 'FACE_MATCHES_NO_TYPE'),
    ((.206, .139), .035, [True, False], 'FACE_CUT_BY_THE_IMAGE'),
    ((.195, .185), .035, WHOLE, 'FACE_MATCHES_NO_TYPE')])
def test_height_is_not_guessed(span, seen, cut, result):
    height, record = me.type_height(missing(), span, seen, cut)
    assert height is None and record['result'] == result


def border(option, face_reaches_border):
    """Top face 206 x 139 mm, its front (axis 0, +) toward the image bottom; the front below it runs out of the image."""
    h, w = 60, 40
    mask = np.ones((h, w), bool); mask[:8] = False; mask[:, :6] = mask[:, -6:] = False
    local = np.zeros((h, w, 3)); local[..., 1] = np.linspace(-.0695, .0695, w)[None]
    if face_reaches_border:
        local[..., 0] = np.linspace(-.103, .103, h)[:, None]
        local[..., 2] = .05
    else:
        local[..., 0] = np.minimum(np.linspace(-.103, .25, h), .103)[:, None]
        local[..., 2] = np.where(np.arange(h) < 36, .05, np.linspace(.05, -.09, h))[:, None]
    policy = dict(mode=me.IMAGE_BORDER_MODE, basis='T', **(dict(partly_seen_carton=me.PARTLY_SEEN_MODE) if option else {}))
    return me.image_border_axes(dict(quality=dict(image_border=dict(policy=policy))), local, mask, np.ones((h, w), bool), [.103, .0695, .05])


def test_front_returns_do_not_cut_the_top_face():
    assert border(False, False) == [True, False]
    assert border(True, False) == [False, False]


def test_a_face_that_runs_out_of_the_image_stays_cut():
    assert border(False, True)[0] and border(True, True)[0]


LIFT = dict(mode=pn.NO_LIMIT, basis='T', lift_layout_basis='U')


def world():
    pose = np.eye(4).tolist()
    row = lambda i, category, **k: dict(id=i, category=category, pose=pose, size=[.1, .1, .1], **k)
    return [row('target', 'carton'), row('beside', 'carton'), row('belt', 'site_layout_cad', role='LIFT_TOP'),
            row('scissor', 'site_layout_cad', role='LIFT_INTERIOR'), row('frame', 'site_layout_cad', role='FIXED'),
            row('incline', 'site_layout_cad', role='BELT_INCLINED'), row('seen', 'observed', role='LIFT_TOP')]


def test_only_the_lift_and_its_cross_belts_are_exempt():
    box = dict(id='target', pose=np.eye(4).tolist(), size_m=[.1, .1, .1])
    named = lambda value: [i for i, _, _ in pn.neighbours(world(), box, pn.policy(dict(payload_neighbour_contact=value)))]
    assert named(LIFT) == ['beside', 'belt', 'scissor']
    assert named({k: v for k, v in LIFT.items() if k != 'lift_layout_basis'}) == ['beside']


def test_exemption_needs_its_own_basis():
    assert pn.issues(LIFT) == [] and pn.issues(dict(LIFT, lift_layout_basis=' ')) != []
    assert 'lift_layout_basis' not in pn.policy(dict(payload_neighbour_contact=dict(mode=pn.NO_LIMIT, basis='T')))


def test_image_border_option_is_checked():
    good = dict(image_border_policy=dict(mode=me.IMAGE_BORDER_MODE, basis='T', partly_seen_carton=me.PARTLY_SEEN_MODE))
    fn = next(getattr(me, n) for n in ('image_border_policy',))
    assert fn(dict(geometry(), **good))
    with pytest.raises(ValueError):
        fn(dict(geometry(), image_border_policy=dict(mode=me.IMAGE_BORDER_MODE, basis='T', partly_seen_carton='YES')))
