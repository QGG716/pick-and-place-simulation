"""User 2026-12-15 "一是“第三层右箱的箱顶后边缘有十几个点高出顶面约 4 mm，整个顶面的包络跟着抬高到平面上方 5.45 mm”，这个处理明显是因
小失大，不合理，要改": grip_face_policy.rebound_face_envelope - the rebound face's envelope is raised above plane + allowance only
by a coherent group of accepted samples outside the mask's edge band. Literal synthetic geometry; no feasibility claim."""
import numpy as np
import pytest

from test_stack_closer_top_grip_20261211 import BASIS, MEASURED, PLANE_ABOVE, front_box
from unloading_sim.workbench.single_carton import top_grip as TG

N = 60                     # samples per face axis
ALLOW = .003               # measured_envelope.DEPTH_NOISE_ALLOWANCE_M
SETTING = dict(mode='EDGE_BAND_AND_ISOLATED_SAMPLES_DO_NOT_RAISE', edge_band_px=7, coherent_pixels=30, basis=BASIS)


def policy(**envelope):
    p = dict(mode='TOP_FACE_AT_OR_BELOW_HEIGHT_ELSE_FRONT', max_top_z_m=.36, basis=BASIS)
    if envelope: p['rebound_face_envelope'] = envelope
    return p


def top_image(box, raised=()):
    """World points of the measured top plane as an (N+2) x (N+2) image whose mask is the inner N x N block (the outer ring is
    the mask border); ``raised``: (row slice, column slice, metres above the plane) of the inner block."""
    M = np.asarray(box['measured_box']['pose']); h = MEASURED/2
    ys = np.linspace(-h[1]+.001, h[1]-.001, N); zs = np.linspace(-h[2]+.001, h[2]-.001, N)
    above = np.zeros((N, N))
    for r, c, dz in raised: above[r, c] = dz
    pts = np.zeros((N+2, N+2, 3)); mask = np.zeros((N+2, N+2), bool); mask[1:-1, 1:-1] = True
    for i, y in enumerate(ys):
        for j, z in enumerate(zs):
            pts[i+1, j+1] = M[:3, 3]+M[:3, 0]*(h[0]+PLANE_ABOVE+above[i, j])+M[:3, 1]*y+M[:3, 2]*z
    return pts, mask.copy(), mask


def above_face(box, pts, valid, mask, envelope=None):
    out, rec = TG.apply_grip_face_policy([box], policy(**(envelope or {})), pts, valid, [mask])
    assert rec[0]['result'] == 'REBOUND_TO_TOP'
    return rec[0]['rebinding'], out[0]


def test_settings_validation():
    assert TG.envelope_settings(SETTING) == SETTING
    assert TG.grip_face_settings(policy(**SETTING))['rebound_face_envelope'] == SETTING
    assert 'rebound_face_envelope' not in TG.grip_face_settings(policy())
    for bad in (dict(SETTING, mode='MAX'), dict(SETTING, basis=' '), dict(SETTING, edge_band_px=0), dict(SETTING, edge_band_px=21),
                dict(SETTING, edge_band_px=7.), dict(SETTING, coherent_pixels=0), dict(SETTING, coherent_pixels=True),
                dict(SETTING, extra=1), {k: v for k, v in SETTING.items() if k != 'coherent_pixels'}, 'ON'):
        with pytest.raises(ValueError, match='GRIP_FACE_POLICY_REBOUND_FACE_ENVELOPE_INVALID'):
            TG.grip_face_settings(dict(policy(), rebound_face_envelope=bad))


def test_flat_top_is_plane_plus_allowance_either_way():
    box = front_box(); pts, valid, mask = top_image(box)
    old, _ = above_face(box, pts, valid, mask)
    new, _ = above_face(box, pts, valid, mask, SETTING)
    assert np.isclose(old['envelope_top_above_face_m'], ALLOW) and np.isclose(new['envelope_top_above_face_m'], ALLOW)
    assert 'rebound_face_envelope' not in old
    assert new['rebound_face_envelope']['samples_above_plane_plus_allowance'] == 0


def test_edge_band_strip_raises_only_without_the_setting():
    # Field frame bf8a51ea: the samples above plane + allowance lay 1-7 px from the mask border along the back edge.
    box = front_box(); pts, valid, mask = top_image(box, [(slice(None), slice(0, 3), .0038)])
    old, _ = above_face(box, pts, valid, mask)
    new, out = above_face(box, pts, valid, mask, SETTING)
    assert np.isclose(old['envelope_top_above_face_m'], .0038, atol=1e-9)
    assert np.isclose(new['envelope_top_above_face_m'], ALLOW)
    e = new['rebound_face_envelope']
    assert e['edge_band_samples_above'] == 3*N and e['coherent_samples'] == 0 and e['bound_above_allowance_m'] == 0.
    assert np.isclose(e['edge_band_max_above_allowance_m'], .0008, atol=1e-9)
    assert np.isclose(e['every_accepted_sample_above_face_m'], .0038, atol=1e-9)
    # The interval and the envelope follow the bound; the rule name says which.
    item = next(i for i in out['uncertainty']['intervals'] if (i['axis'], i['side']) == (2, 1))
    assert 'COHERENT_GROUP' in item['gripped_face_rule']['rule'] and item['gripped_face_rule']['basis'] == BASIS
    assert np.isclose(item['outer_m']-item['measured_m'], ALLOW)
    assert np.isclose(out['quality']['top_grip_rebinding']['rebound_face_envelope']['bound_above_allowance_m'], 0.)


def test_isolated_interior_group_does_not_raise_a_coherent_one_does():
    box = front_box()
    # A 3 x 3 interior spike (9 px < 30): noise, recorded only.
    pts, valid, mask = top_image(box, [(slice(30, 33), slice(30, 33), .0038)])
    new, _ = above_face(box, pts, valid, mask, SETTING)
    e = new['rebound_face_envelope']
    assert np.isclose(new['envelope_top_above_face_m'], ALLOW)
    assert e['isolated_groups'] == 1 and e['isolated_samples'] == 9 and e['coherent_groups'] == 0
    # A 6 x 6 interior patch (36 px >= 30) is evidence: it raises the bound to its highest sample.
    pts, valid, mask = top_image(box, [(slice(20, 26), slice(20, 26), .0035), (slice(30, 33), slice(30, 33), .0038)])
    new, _ = above_face(box, pts, valid, mask, SETTING)
    e = new['rebound_face_envelope']
    assert np.isclose(new['envelope_top_above_face_m'], .0035, atol=1e-9)
    assert e['coherent_groups'] == 1 and e['coherent_samples'] == 36 and e['isolated_samples'] == 9
    # Inside the edge band the same patch does not raise it (band 7 px reaches the patch at columns 0-6 of the block).
    pts, valid, mask = top_image(box, [(slice(20, 26), slice(0, 6), .0035)])
    new, _ = above_face(box, pts, valid, mask, SETTING)
    assert np.isclose(new['envelope_top_above_face_m'], ALLOW)


def test_bound_helper_counts_and_floor():
    mask = np.zeros((20, 20), bool); mask[2:18, 2:18] = True
    rows, cols = np.nonzero(mask); heights = np.zeros(len(rows))
    inner = (rows >= 7) & (rows < 13) & (cols >= 7) & (cols < 13)          # 36 px, 6 px or more from the mask border
    heights[inner] = .5
    b, r = TG._envelope_face_bound(heights, rows, cols, mask, .1, dict(SETTING, edge_band_px=3))
    assert b == .5 and r['coherent_samples'] == 36 and np.isclose(r['bound_above_allowance_m'], .4)
    b, r = TG._envelope_face_bound(heights, rows, cols, mask, .1, dict(SETTING, edge_band_px=3, coherent_pixels=37))
    assert b == .1 and r['isolated_samples'] == 36 and r['coherent_max_above_allowance_m'] is None
    b, r = TG._envelope_face_bound(np.zeros(len(rows)), rows, cols, mask, .1, SETTING)
    assert b == .1 and r['samples_above_plane_plus_allowance'] == 0 and r['isolated_groups'] == 0
