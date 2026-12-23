"""Field job 5d3df01b, round 4 (2026-12-23): two 233 x 133 x 168 mm cartons measured 205 / 230 mm high because the mask ran
over the seam onto the coplanar front of the carton below; a horizontal upper-arm branch was searched for a top grip."""
import copy

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import geometry as geo
from unloading_sim.workbench.single_carton import measured_envelope as me
from unloading_sim.workbench.single_carton import planner as pl
from test_single_carton_face_unloading_20261128 import bound

TYPES = [dict(name='SMALL_175', size_m=[.175, .133, .113]), dict(name='LARGE_213', size_m=[.213, .14, .113]),
         dict(name='LARGE_233', size_m=[.233, .16, .133]), dict(name='LARGE_233_168', size_m=[.233, .168, .133])]
CUT = dict(mode=me.SIDE_CUT_MODE, basis='T')


def geometry(**cut):
    return dict(max_carton_extent_m=.25, max_carton_extent_basis='T', side_beyond_type_thickness_policy=dict(CUT, **cut),
                missing_boundary_policy=dict(mode='DEFAULT_SIZE', size_m=[.175, .133, .113], facing='LENGTH_WIDTH_FACE_TOWARD_ROBOT',
                    basis='T', thickness_check=dict(mode='GROW_TO_TYPE_EDGE', tolerance_m=.012, basis='T'),
                    carton_types=dict(types=copy.deepcopy(TYPES), basis='T', face_match='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION')))


def test_option_is_explicit_and_checked():
    assert 'clipped_by_image' not in me.side_cut_policy(geometry())
    assert me.side_cut_policy(geometry(clipped_by_image=me.SIDE_CUT_CLIPPED))['clipped_by_image'] == me.SIDE_CUT_CLIPPED
    with pytest.raises(ValueError):
        me.side_cut_policy(geometry(clipped_by_image='YES'))


@pytest.mark.parametrize('span,measured', [((.2277, .1392), .2054), ((.2250, .1371), .2297)])
def test_field_spans_are_cut_at_168(span, measured):
    g = geometry(clipped_by_image=me.SIDE_CUT_CLIPPED)
    depth, _, record = geo._side_within_type_thickness((me.side_cut_policy(g), me.missing_boundary_policy(g)), span, measured,
                                                       np.zeros((0, 3)), np.array([0., 0., 1.]), np.zeros(3))
    assert record['carton_type'] == 'LARGE_233_168' and depth == pytest.approx(.173)


def test_unknown_face_is_not_cut():
    g = geometry(clipped_by_image=me.SIDE_CUT_CLIPPED)
    depth, _, record = geo._side_within_type_thickness((me.side_cut_policy(g), me.missing_boundary_policy(g)), (.20, .19), .2054,
                                                       np.zeros((0, 3)), np.array([0., 0., 1.]), np.zeros(3))
    assert record is None and depth == .2054


def test_top_grip_gate_can_be_applied():
    top = dict(contact_search=dict(top_contact=dict(grip='TOP_FACE')))
    policy = dict(bound()[1], upper_arm_max_from_vertical_deg=80.)
    off = dict(top_grip_upper_arm_gate=dict(mode=pl.TOP_GRIP_UPPER_ARM_GATE_MODE, basis='T'))
    on = dict(top_grip_upper_arm_gate=dict(mode=pl.TOP_GRIP_UPPER_ARM_GATE_APPLIED, basis='T'))
    vertical = [.1324, -.5578, -1.0978, .0865, 1.5431, -1.4363]
    level = [.1324, -1.6067, 1.0978, -1.0602, 1.5431, -1.4363]
    assert len(pl.approach_upper_arm_gate(off, policy, top, [vertical, level], vertical)[0]) == 2
    kept, record = pl.approach_upper_arm_gate(on, policy, top, [vertical, level], vertical)
    assert [list(q) for q in kept] == [vertical] and record['conclusion'] == 'GATE_APPLIED'
    assert pl.gate_policy(on, policy, top) is policy
    with pytest.raises(ValueError):
        pl.top_grip_upper_arm_gate(dict(top_grip_upper_arm_gate=dict(mode='X', basis='T')))
