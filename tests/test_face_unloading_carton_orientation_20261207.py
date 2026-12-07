"""Field carton in the face-unloading simulation, 2026-12-07: "长175mm×宽133mm×高113mm",
"最近的测试都是长宽这一面面向机械臂" (both long side horizontal and vertical seen in
one layer). Literal geometry of tools/simulate_eco65_face_unloading.py; no planning."""
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
FRONT_X = -0.5676
X, Y, Z = np.eye(3)


def sim():
    spec = importlib.util.spec_from_file_location('face_unloading_sim_20261207', ROOT/'tools/simulate_eco65_face_unloading.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


S = sim()


def by_id(specs):
    return {s['id']: s for s in specs}


def test_default_is_the_field_carton_with_its_length_width_face_toward_the_robot():
    a = S.build_parser().parse_args(['--output', 'x'])
    assert a.face_orientation == 'LONG_HORIZONTAL' and a.carton_size_m is None and a.min_column_gap_m == 0.005
    assert S.carton_size(a) == (0.175, 0.133, 0.113)
    legacy = S.build_parser().parse_args(['--output', 'x', '--face-orientation', 'LEGACY_LONG_ALONG_X'])
    assert S.carton_size(legacy) == (0.180, 0.130, 0.110)
    # Base-axis extents: x = thickness into the stack, y = face width, z = face height.
    assert S.carton_extent((0.175, 0.133, 0.113), 'LONG_HORIZONTAL').tolist() == [0.113, 0.175, 0.133]
    assert S.carton_extent((0.175, 0.133, 0.113), 'LONG_VERTICAL').tolist() == [0.113, 0.133, 0.175]
    assert S.carton_extent((0.180, 0.130, 0.110), 'LEGACY_LONG_ALONG_X').tolist() == [0.180, 0.130, 0.110]
    with pytest.raises(ValueError):
        S.carton_extent((0.175, 0.133, 0.113), 'ALTERNATE')


def test_columns_and_layers_from_the_face_between_the_panels_and_under_the_cover():
    # Lane 707 mm between part_072 (y -0.497) and part_341 (y 0.210), 1589 mm floor to cover.
    specs, grid = S.stack_specs(FRONT_X, 0, 'LONG_HORIZONTAL', (0.175, 0.133, 0.113))
    assert grid['columns'] == 3 and grid['columns_fit_without_gap_rule'] == 4      # 4 x 175 leaves 1.4 mm gaps
    assert grid['column_gap_m'] == pytest.approx(0.0455) and grid['full_layers'] == 11 and len(specs) == 33
    c = by_id(specs)['sim_L01_C1']
    assert c['centre'] == pytest.approx([FRONT_X-0.0565, -0.364, -0.7225]) and c['extent_m'] == [0.113, 0.175, 0.133]
    tight, grid0 = S.stack_specs(FRONT_X, 0, 'LONG_HORIZONTAL', (0.175, 0.133, 0.113), 0.0)
    assert grid0['columns'] == 4 and grid0['column_gap_m'] == pytest.approx(0.0014)
    specs, grid = S.stack_specs(FRONT_X, 2, 'LONG_VERTICAL', (0.175, 0.133, 0.113))
    assert (grid['columns'], grid['full_layers'], grid['layers']) == (5, 9, 7) and grid['column_gap_m'] == pytest.approx(0.007)
    assert by_id(specs)['sim_L07_C3']['centre'] == pytest.approx([FRONT_X-0.0565, -0.1435, 0.3485])
    specs, grid = S.stack_specs(FRONT_X, 2, 'ALTERNATE', (0.175, 0.133, 0.113))
    assert grid['column_orientations'] == ['LONG_HORIZONTAL', 'LONG_VERTICAL']*2
    assert grid['column_full_layers'] == [11, 9, 11, 9] and grid['column_layers'] == [9, 7, 9, 7]
    assert grid['column_gap_m'] == pytest.approx(0.0182) and len(specs) == 32
    assert by_id(specs)['sim_L07_C2']['extent_m'] == [0.113, 0.133, 0.175]


def test_legacy_placement_reproduces_the_2026_11_27_stack():
    specs, grid = S.stack_specs(FRONT_X, 2, 'LEGACY_LONG_ALONG_X', (0.180, 0.130, 0.110))
    assert (grid['columns'], grid['full_layers'], grid['layers']) == (5, 14, 12) and grid['column_gap_m'] == pytest.approx(0.0095)
    assert by_id(specs)['sim_L12_C5']['centre'] == pytest.approx([FRONT_X-0.09, 0.1355, 0.476])
    assert [s['id'] for s in S.order(specs)][:5] == ['sim_L12_C3', 'sim_L12_C2', 'sim_L12_C4', 'sim_L12_C1', 'sim_L12_C5']
    assert [s['id'] for s in S.order(specs)] == [s['id'] for s in sorted(specs, key=lambda s: (-s['layer'], abs(s['column']-3), s['column']))]
    top = S.sim_box(by_id(specs)['sim_L12_C5'], 'TOP', 0)
    assert np.array_equal(np.asarray(top['pose'])[:3, :3], np.eye(3)) and top['size_m'] == [0.18, 0.13, 0.11]
    assert S.sim_box(by_id(specs)['sim_L12_C5'], 'FRONT', 0)['size_m'] == pytest.approx([0.13, 0.11, 0.18])
    assert S.hanging_extent(specs[0], 'FRONT') == 0.18 and S.hanging_extent(specs[0], 'TOP') == 0.11


@pytest.mark.parametrize('orientation,front,top', [
    ('LONG_HORIZONTAL', [0.175, 0.133, 0.113], [0.175, 0.113, 0.133]),
    ('LONG_VERTICAL', [0.133, 0.175, 0.113], [0.133, 0.113, 0.175]),
])
def test_suction_faces_follow_the_orientation(orientation, front, top):
    specs, _ = S.stack_specs(FRONT_X, 2, orientation, (0.175, 0.133, 0.113))
    spec = specs[-1]; c = np.asarray(spec['centre']); e = np.asarray(spec['extent_m'])
    for mode, size, axes in (('FRONT', front, (Y, Z, X)), ('TOP', top, (Y, -X, Z))):
        box = S.sim_box(spec, mode, 0); T = np.asarray(box['pose']); f, = box['faces']
        assert box['size_m'] == pytest.approx(size) and f['size_m'] == pytest.approx(size[:2])
        assert np.array_equal(T[:3, :3], np.column_stack(axes)) and np.linalg.det(T[:3, :3]) == pytest.approx(1.)
        assert f['normal'] == T[:3, 2].tolist()                       # local +Z = gripped face normal
        assert np.asarray(f['center_m']) == pytest.approx(c+T[:3, 2]*size[2]/2)
        assert np.abs(T[:3, :3])@np.asarray(box['size_m']) == pytest.approx(e)   # same base box either way
        corners = np.asarray(box['corners_m'])
        assert corners.min(0) == pytest.approx(c-e/2) and corners.max(0) == pytest.approx(c+e/2)
    # Hanging below the tool-down cups: along the gripped normal.
    assert S.hanging_extent(spec, 'FRONT') == 0.113 and S.hanging_extent(spec, 'TOP') == e[2]
    o = S.obstacle(spec)
    assert np.array_equal(np.asarray(o['pose'])[:3, :3], np.eye(3)) and o['size'] == spec['extent_m'] and o['category'] == 'carton'


def test_order_highest_first_then_middle_left_right():
    specs, _ = S.stack_specs(FRONT_X, 2, 'LONG_HORIZONTAL', (0.175, 0.133, 0.113), 0.0)
    assert [s['id'] for s in S.order(specs)][:5] == ['sim_L09_C2', 'sim_L09_C3', 'sim_L09_C1', 'sim_L09_C4', 'sim_L08_C2']
    specs, _ = S.stack_specs(FRONT_X, 2, 'ALTERNATE', (0.175, 0.133, 0.113))
    first = [s['id'] for s in S.order(specs)][:4]    # long-vertical tops 0.436, long-horizontal 0.408: one 0.05 m layer
    assert first == ['sim_L07_C2', 'sim_L09_C3', 'sim_L09_C1', 'sim_L07_C4']


def test_the_field_cup_array_seals_on_both_new_faces():
    from unloading_sim.workbench.single_carton import optimization_defaults as D
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.geometry import contact_candidates
    tool = json.loads((ROOT/'configs/local/eco65_desktop/tool.json').read_text())
    topology = load(ROOT/'configs/workbench/single_carton.example.json', code_defaults=False)['topology']
    front = dict(reference_face_roll_deg=90, j6_rotation_deg=180, lift_offsets_m=[0.0], max_candidates=1, precontact_m=.06,
                 basis='TEST', single_contact=dict(D.SINGLE_CONTACT))
    top = dict(reference_face_roll_deg=0, j6_rotation_deg=180, lift_offsets_m=[0.0], max_candidates=1, precontact_m=.06, basis='TEST')
    specs, _ = S.stack_specs(FRONT_X, 2, 'LONG_HORIZONTAL', (0.175, 0.133, 0.113))
    spec = specs[-1]
    cand, = contact_candidates(S.sim_box(spec, 'FRONT', 0), tool, topology, front)
    assert len(cand['active_ids']) >= 4 and np.asarray(cand['tcp_pose'])[:3, 2] == pytest.approx(-X)
    cand = contact_candidates(S.sim_box(spec, 'TOP', 0), tool, topology, top)[0]
    assert len(cand['active_ids']) >= 4 and np.asarray(cand['tcp_pose'])[:3, 2] == pytest.approx(-Z)
