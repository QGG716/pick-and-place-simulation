"""A piece over the target's top cut from ANOTHER carton's adjacent-contact piece (field job 3e664f7c round 3,
2026-12-14: the right carton 8 mm taller than the left, its seam returns over the left carton's top at the back) stays
that neighbour under payload_neighbour_contact (user decision 2026-12-10 "脱垛段允许被抓箱与其临箱接触"); without the
switch it is unchanged (its original category). Fake data only."""
import numpy as np

from unloading_sim.workbench.single_carton.geometry import corners
from unloading_sim.workbench.single_carton.payload_neighbour import neighbours, CATEGORIES
from unloading_sim.workbench.single_carton.rest_overlap import MODE, NEIGHBOUR_PIECE_RULE, target_world

SETTING = dict(mode=MODE, basis='SYNTHETIC')
NEIGHBOUR = dict(mode='PAYLOAD_NEIGHBOUR_CONTACT_DETACH_RECORD_ONLY', reach_m=.02, basis='SYNTHETIC')


def target():
    T = np.eye(4); T[:3, 3] = [-.6, -.13, .34]           # left carton, top at z 0.40, +Y face at y -0.06
    return dict(id='left', pose=T.tolist(), size_m=[.2, .14, .12], corners_m=corners(T, [.2, .14, .12]).tolist())


def seam_piece(category='adjacent_contact', bound='right'):
    """The right carton's seam returns: 5 mm into the left envelope across its +Y face, up to z 0.41 at the back."""
    T = np.eye(4); T[:3, 3] = [-.69, -.0625, .35]
    o = dict(id='seam', pose=T.tolist(), size=[.02, .005, .12], category=category, original_category='observed',
             geometry_uncertain=True)
    if bound is not None:
        o.update(supports_target_id=bound, support_plane=dict(normal_world=[0., 1., 0.], offset_m=-.06))
    return o


def over_top(world):
    return [o for o in world if o.get('original_id') == 'seam' and np.asarray(o['convex_mesh']['vertices'])[:, 2].min() >= .4 - 1e-9]


def test_without_the_flag_the_piece_over_the_top_keeps_its_original_category():
    t = target()
    world, _ = target_world([t, seam_piece()], t, SETTING)
    piece, = over_top(world)
    assert piece['category'] == 'observed' and 'supports_target_id' not in piece
    assert not any(i == piece['id'] for i, _, _ in neighbours(world, t, NEIGHBOUR))


def test_with_the_flag_another_cartons_piece_over_the_top_stays_its_adjacent_contact_neighbour():
    t = target()
    world, _ = target_world([t, seam_piece()], t, SETTING, neighbour_pieces=True)
    piece, = over_top(world)
    assert piece['category'] == 'adjacent_contact' and piece['supports_target_id'] == 'right'
    assert piece['original_category'] == 'observed' and piece['neighbour_piece_rule'] == NEIGHBOUR_PIECE_RULE
    assert piece['support_plane'] == seam_piece()['support_plane'] and 'rule' not in piece   # not a support piece
    named = {i: (c, g) for i, c, g in neighbours(world, t, NEIGHBOUR)}
    assert named[piece['id']][0] in CATEGORIES and named[piece['id']][1] == 0.


def test_the_flag_leaves_other_pieces_over_the_top_unchanged():
    t = target()
    for o in (seam_piece(category='observed', bound=None), seam_piece(bound='left'),
              dict(seam_piece(category='unresolved_carton_volume', bound=None), original_category=None)):
        plain, _ = target_world([t, o], t, SETTING)
        flagged, _ = target_world([t, o], t, SETTING, neighbour_pieces=True)
        assert plain == flagged
