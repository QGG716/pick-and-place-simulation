"""User decision 2026-12-17 "方案 1：按接缝切开" (job 6c9672cc, frame d409d628: the fourth layer's middle carton and the
carton below shared one mask, front 0.291 m high, the recovery refused it and the layer stopped). Synthetic frames only;
physical acceptance NOT_RUN."""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import stacked_mask_split as S

GEOMETRY = dict(max_carton_extent_m=0.25, stacked_mask_split=dict(mode=S.MODE, basis='test'))
H, W = 240, 200


def scene(top_z=0.12, seam_z=-0.04, bottom_z=-0.17, normal_tilt=0.0, seam=True):
    """A front plane x = -0.5 (+ tilt) seen straight on: image row r -> z, column c -> y; the mask covers it all."""
    rows, cols = np.indices((H, W))
    z = top_z - (top_z - bottom_z) * rows / (H - 1)
    y = -0.08 + 0.16 * cols / (W - 1)
    x = -0.5 + np.tan(np.radians(normal_tilt)) * y
    world = np.stack([x, y, z], -1)
    rgb = np.full((H, W, 3), 150, np.uint8)
    rgb += (np.random.default_rng(0).integers(0, 6, (H, W, 1))).astype(np.uint8)
    if seam:
        line = np.argmin(np.abs(z[:, 0] - seam_z))
        rgb[line - 1:line + 2] = 40
    return world, rgb, np.ones((H, W), bool)


def run(world, rgb, mask):
    setting = S.policy(GEOMETRY)
    gradient = S._vertical_gradient(rgb)
    return S.find_split(mask, world, np.ones(mask.shape, bool), gradient, setting)


def test_policy_is_explicit_and_validated():
    assert S.policy({}) is None and S.policy(dict(stacked_mask_split=dict(mode='DISABLED'))) is None
    assert S.policy(GEOMETRY)['max_front_height_m'] == pytest.approx(0.262)
    for bad in (dict(mode='X', basis='b'), dict(mode=S.MODE, basis=' '), dict(mode=S.MODE, basis='b', extra=1)):
        with pytest.raises(ValueError, match='STACKED_MASK_SPLIT_POLICY_INVALID'):
            S.policy(dict(max_carton_extent_m=0.25, stacked_mask_split=bad))
    with pytest.raises(ValueError, match='NEEDS_MAX_CARTON_EXTENT'):
        S.policy(dict(stacked_mask_split=dict(mode=S.MODE, basis='b')))


def test_two_stacked_fronts_are_cut_at_the_seam():
    world, rgb, mask = scene()
    lower, ev = run(world, rgb, mask)
    assert ev['status'] == 'SPLIT' and lower is not None
    assert ev['seam_z_m'] == pytest.approx(-0.04, abs=0.006)
    upper_z = world[mask & ~lower][:, 2]; lower_z = world[lower][:, 2]
    assert upper_z.min() > -0.05 and lower_z.max() < -0.035
    assert ev['upper_front_height_m'] == pytest.approx(0.16, abs=0.01)


def test_left_alone_one_carton_no_seam_or_not_toward_the_robot():
    world, rgb, mask = scene(top_z=0.12, bottom_z=-0.04, seam=False)          # one carton's front, 0.16 m
    assert run(world, rgb, mask)[1]['status'] == 'FRONT_NOT_TALLER_THAN_A_CARTON'
    world, rgb, mask = scene(seam=False)                                       # too high, but no seam
    assert run(world, rgb, mask)[1]['status'] == 'NO_SEAM'
    world, rgb, mask = scene(seam_z=0.07)                                      # a line 5 cm below the top: no carton
    assert run(world, rgb, mask)[1]['status'] in ('NO_SEAM', 'UPPER_FRONT_STILL_TOO_HIGH')
    world, rgb, mask = scene(normal_tilt=60.)                                  # a side face, not toward the robot
    assert run(world, rgb, mask)[1]['status'] == 'NOT_A_FRONT_FACING_THE_ROBOT'


def test_split_lists_appends_the_lower_part_and_keeps_indices(monkeypatch):
    world, rgb, mask = scene()
    monkeypatch.setattr('unloading_sim.workbench.detection.metric_points', lambda f: world * np.array([1, 1, 1]) + np.array([0, 0, 1.]))
    # metric_points gives camera points; with T = identity minus the +1 m shift the base points are the scene's.
    T = np.eye(4); T[2, 3] = -1.
    other = np.zeros((H, W), bool); other[:5, :5] = True
    detections = [dict(label='box', score=.5, frame_id='camera_optical', bbox_xyxy=[0, 0, W, H]), dict(label='box', score=.4)]
    frame = SimpleNamespace(rgb=rgb)
    d, m, records = S.split_lists(frame, T, detections, [mask, other], GEOMETRY)
    assert len(d) == len(m) == 3 and m[1] is other and d[1] == detections[1]
    assert d[0]['stacked_mask_split']['part'] == 'UPPER' and d[2]['stacked_mask_split']['part'] == 'LOWER'
    assert d[2]['stacked_mask_split']['upper_detection_index'] == 0 and d[0]['stacked_mask_split']['lower_detection_index'] == 2
    assert not (m[0] & m[2]).any() and ((m[0] | m[2]) == mask).all()
    assert [r['status'] for r in records if 'lower_detection_index' in r] == ['SPLIT']
    d2, m2, _ = S.split_lists(frame, T, detections, [mask, other], dict(max_carton_extent_m=0.25))
    assert len(m2) == 2 and m2[0] is mask                                     # switch absent: unchanged


@pytest.mark.parametrize('case', ['under','too_short','too_few','not_inside','ambiguous','unresolved','not_under','disabled'])
def test_refit_only_for_a_proven_lower_with_one_measured_upper(case):
    from unloading_sim.workbench.single_carton.geometry import corners
    geometry=dict(GEOMETRY,resting_contact_policy=dict(mode='GENERAL_RESTING_CONTACT',basis='test'))
    if case=='disabled':geometry.pop('stacked_mask_split')
    def box(i,z):
        T=np.eye(4)
        T[:3,3]=[0.,0.,z]
        size=[.2,.15,.15]
        return dict(detection_index=i,id=f'box-{i}',pose=T.tolist(),size_m=size,
                    corners_m=corners(T,size).tolist(),faces=[dict(center_m=[0.,0.,z])])
    upper=box(0,.7)
    face=dict(normal=[1.,0.,0.],u=[0.,0.,1.],v=[0.,1.,0.],
              size_m=[.20 if case=='too_short' else .29,.14])
    rejected=[dict(detection_index=1,reason='HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD',evidence=dict(observed_face=face))]
    masks=np.zeros((3,60,40),bool)
    masks[0,:30]=True
    masks[1,28 if case=='too_few' else 20:]=True
    masks[2]=masks[0]
    original=masks.copy()
    xyz=np.zeros((60,40,3))
    xyz[...,2]=.7
    if case=='not_inside':xyz[22,4,2]=.8
    boxes=[upper,box(2,.7)] if case=='ambiguous' else [upper]
    def recover(i,fit):
        assert i==1 and np.array_equal(fit[1],original[1]&~original[0])
        if case=='unresolved':return ('REJECTED','unknown',{})
        return 'BOX',box(i,.55 if case!='not_under' else .25)
    out=S.refit_obscured_lowers(boxes,rejected,masks,xyz,np.eye(4),geometry,recover)
    assert np.array_equal(masks,original)
    assert len(out)==1
    if case=='under':
        assert out[0]['reason']=='RESTING_UNDER_RESOLVED_UPPER'
        assert out[0]['evidence']['overlapping_upper_mask']['checked_returns']==400
    else:assert out==rejected
