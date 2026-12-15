"""no_depth_detection_policy.own_far_returns (user 2026-12-15 "真机跑了一次，两轮规划都失败"): a detection whose own returns all
lie beyond the 3 m validity cap and outside the workspace is outside the workspace, before its ring is looked at."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import perception as P

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = [[-1.0, -0.8, -0.15], [0.8, 0.8, 1.3]]          # real_site.field_xmin1p0_20261126.json
BASE = dict(mode=P.NO_DEPTH_RING_MODE, ring_px=8, min_ring_points=20, basis='test')
FAR = dict(mode=P.OWN_FAR_RETURNS_MODE, basis='test far')


def _policy(far=True):
    return P.no_depth_detection_policy(dict(no_depth_detection_policy=dict(BASE, **({'own_far_returns': FAR} if far else {}))))


def _frame(mask_depth, ring_depth):
    """Camera at the base origin looking along base -X (camera z = base -x); a 20x20 px mask and everything around it
    at the given depths (np.nan = no return)."""
    h = w = 80
    v, u = np.mgrid[0:h, 0:w]
    mask = np.zeros((h, w), bool); mask[30:50, 30:50] = True
    z = np.where(mask, mask_depth, ring_depth).astype(float)
    points = np.stack(((u - 40) * z / 600., (v - 40) * z / 600., z), -1)
    world_camera = np.array([[0, 0, -1, 0], [1, 0, 0, 0], [0, -1, 0, 0.3], [0, 0, 0, 1]], float)
    return points, world_camera, mask


def test_option_is_explicit_and_validated():
    assert 'own_far_returns' not in _policy(far=False)                         # absent = unchanged
    assert _policy()['own_far_returns'] == dict(mode=P.OWN_FAR_RETURNS_MODE, basis='test far')
    for bad in (dict(FAR, mode='FAR'), dict(FAR, basis=' '), dict(FAR, extra=1), 'yes', dict(mode=P.OWN_FAR_RETURNS_MODE)):
        with pytest.raises(ValueError, match='NO_DEPTH_DETECTION_POLICY_INVALID'):
            P.no_depth_detection_policy(dict(no_depth_detection_policy=dict(BASE, own_far_returns=bad)))


def test_own_returns_beyond_the_range_and_outside_the_workspace_are_outside():
    points, world_camera, mask = _frame(3.5, 3.8)               # field: mask 3.3-4.4 m, ring beyond 3 m as well
    assert P.no_depth_ring_outside(points, world_camera, mask, WORKSPACE, _policy(far=False)) is None   # 12-14: no ring
    evidence = P.no_depth_ring_outside(points, world_camera, mask, WORKSPACE, _policy())
    far = evidence['own_far_returns']
    assert evidence['rule'] == P.NO_DEPTH_RING_MODE and evidence['obstacle_generated'] is False   # site_scene's rule
    assert far['returns'] == 400 == far['mask_pixels'] and far['returns_inside_workspace'] == 0
    assert far['base_x_m'][1] < -3.0 and far['depth_m'][0] == pytest.approx(3.5)


def test_too_few_own_returns_or_one_inside_the_workspace_falls_back_to_the_ring():
    points, world_camera, mask = _frame(3.5, 3.8)
    points[30:41, 30:50] = np.nan                                # 180 of 400 mask pixels return: under half the mask
    assert P.no_depth_ring_outside(points, world_camera, mask, WORKSPACE, _policy()) is None
    wide = [[-5.0, -0.8, -0.15], [0.8, 0.8, 1.3]]                # the same returns inside a workspace reaching x -5 m
    assert P.no_depth_ring_outside(_frame(3.5, 3.8)[0], world_camera, mask, wide, _policy()) is None
    ring_outside = P.no_depth_ring_outside(_frame(3.5, 1.77)[0], world_camera, mask, wide, _policy())
    assert ring_outside is None                                   # ring at 1.77 m is inside x -5 m too
    evidence = P.no_depth_ring_outside(_frame(np.nan, 1.77)[0], world_camera, mask, WORKSPACE, _policy())
    assert evidence is not None and 'own_far_returns' not in evidence   # no own returns: the 12-14 ring rule as before


def _make_variant():
    spec = importlib.util.spec_from_file_location('smooth_variant', ROOT / 'docs/evidence/20261214_field_smooth/make_variant.py')
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


def test_far_variant_adds_only_the_option():
    mod = _make_variant()
    c = dict(geometry=dict(no_depth_detection_policy=dict(BASE)), other=1)
    out = mod.far(c)
    assert out['other'] == 1 and c['geometry']['no_depth_detection_policy'] == BASE        # input untouched
    policy = out['geometry']['no_depth_detection_policy']
    assert {k: v for k, v in policy.items() if k != 'own_far_returns'} == BASE
    assert P.no_depth_detection_policy(out['geometry'])['own_far_returns']['mode'] == P.OWN_FAR_RETURNS_MODE


@pytest.mark.skipif(not (ROOT / 'outputs/workbench/single_carton.field_obsR_20261214_eight_norecheck.json').is_file(),
                    reason='source variant not in this checkout')
def test_built_variants_carry_the_option_for_both_cameras(tmp_path):
    paths = _make_variant().build(ROOT / 'outputs/workbench/single_carton.field_obsR_20261214_eight_norecheck.json', tmp_path)
    d = json.loads(paths['single_carton.field_obsR_20261215_eight_far.json'].read_text(encoding='utf-8'))
    g = json.loads(paths['single_carton.field_obsR_20261215_eight_far_gemini335l.json'].read_text(encoding='utf-8'))
    for c in (d, g):
        assert c['geometry']['no_depth_detection_policy']['own_far_returns']['mode'] == P.OWN_FAR_RETURNS_MODE
    assert sorted(k for k in set(d) | set(g) if d.get(k) != g.get(k)) == [
        'camera', 'camera_extrinsics', 'camera_extrinsics_basis', 'camera_extrinsics_field_correction',
        'execution_config', 'field_variant_basis']


def test_a_skipped_duplicate_of_a_no_depth_outside_detection_is_outside_too():
    # field 2026-12-15 job 7bc31ae9: det 9 ("box" 0.26) = det 8 ("box" 0.30) on one red bag, mask IoU 0.969; box recovery
    # skipped det 9 without a record and it became a whole-range camera-ray obstacle.
    from unloading_sim.workbench.single_carton import site_scene as S
    h = w = 80
    valid = np.ones((h, w), bool)
    far = np.zeros((h, w), bool); far[30:50, 30:50] = True; valid[far] = False
    dup = far.copy(); dup[30:50, 49] = False                       # IoU 0.95
    near = np.zeros((h, w), bool); near[0:10, 0:10] = True          # a detection with valid depth
    other = np.zeros((h, w), bool); other[60:70, 60:70] = True; valid[other] = False   # no depth, overlaps nothing
    masks = [near, far, dup, other]
    rejected = [dict(detection_index=1, reason='OUTSIDE_WORKSPACE_IGNORED', evidence=dict(rule=P.NO_DEPTH_RING_MODE))]
    out = S.no_depth_outside_duplicates(masks, valid, [], rejected, [1], [1])
    assert [(o['detection_index'], o['duplicate_of']) for o in out] == [(2, 1)] and out[0]['mask_iou'] >= P.DUPLICATE_MASK_IOU
    assert S.no_depth_outside_duplicates(masks, valid, [], rejected, [1], []) == []          # nothing outside: unchanged
    dup2 = far.copy(); dup2[30:50, 45:50] = False                  # IoU 0.75: a different detection, kept
    assert S.no_depth_outside_duplicates([near, far, dup2, other], valid, [], rejected, [1], [1]) == []
