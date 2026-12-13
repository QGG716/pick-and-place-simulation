"""2026-12-13 offline what-ifs: robot base moved along -Y (layout shift + replay --stack-shift-y-m) and the release on a
transverse belt with the tool parallel to the base YZ plane (release_pose.transverse_belts.tool_orientation)."""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import release_pose as rp
from unloading_sim.workbench.single_carton.site_layout import offline_robot_base_shift

ROOT = Path(__file__).resolve().parents[1]
BELT = dict(id='layout_part_356', x_m=[-0.4416, -0.2416], y_m=[-0.1605, 0.1815], top_z_m=-0.2661, geometry_basis='test')


def test_offline_robot_base_shift_moves_the_layout_opposite_to_the_base():
    assert offline_robot_base_shift({}) is None
    S, record = offline_robot_base_shift(dict(offline_robot_base_shift=dict(xyz_m=[0., -0.1, 0.], basis='user')))
    assert np.allclose(S[:3, 3], [0., 0.1, 0.]) and np.allclose(S[:3, :3], np.eye(3))
    assert record['scope'] == 'OFFLINE_WHAT_IF_NOT_A_FIELD_LAYOUT'
    for bad in (dict(xyz_m=[0., -0.1], basis='x'), dict(xyz_m=[0., -0.1, 0.]), dict(xyz_m=[0., -0.6, 0.], basis='x'),
                dict(xyz_m=[0., -0.1, 0.], basis='x', extra=1)):
        with pytest.raises(ValueError):
            offline_robot_base_shift(dict(offline_robot_base_shift=bad))


def policy(tool=None):
    t = dict(mode=rp.BELTS_MODE, belts=[BELT], step_m=0.02, reserve_m=0.01, basis='test')
    if tool is not None:
        t['tool_orientation'] = tool
    return dict(mode=rp.MODE, basis='test', transverse_belts=t)


def test_belt_tool_orientation_is_an_explicit_switch():
    assert rp.belt_tool_yz(policy()) is None
    o = rp.belt_tool_yz(policy(dict(mode='TOOL_FACE_PARALLEL_TO_BASE_YZ', basis='user')))
    assert o['mode'] == rp.TOOL_YZ_MODE and o['tool_axis_base'] == [-1., 0., 0.]
    for bad in (dict(mode='TOOL_DOWN', basis='user'), dict(mode=rp.TOOL_YZ_MODE), dict(mode=rp.TOOL_YZ_MODE, basis=' ')):
        with pytest.raises(ValueError):
            rp.belt_tool_yz(policy(bad))


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def front_contact():
    """A front-face contact: tool +Z (suction) along base -X with 3 deg of yaw, the measured carton behind the face."""
    R = rz(np.radians(3)) @ np.column_stack([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])
    C = np.eye(4); C[:3, :3] = R; C[:3, 3] = [-0.55, -0.18, 0.25]
    B = np.eye(4); B[:3, :3] = rz(np.radians(3)); B[:3, 3] = C[:3, 3] + R @ [0.02, 0., 0.0665]
    return C, np.linalg.inv(C) @ B, [0.133, 0.233, 0.16]


def test_tool_yz_goal_puts_the_tool_along_minus_x_and_the_carton_on_the_belt_point():
    C, T_rel, size = front_contact()
    G, ev = rp.tool_yz_goal((-0.3416, 0.0105), C, T_rel, size, 0.20)
    assert np.allclose(G[:3, 2], [-1., 0., 0.], atol=1e-12)
    carton = G @ T_rel
    assert np.allclose(carton[:2, 3], [-0.3416, 0.0105], atol=1e-12)
    assert ev['carton_vertical_axis_tilt_deg'] < 1e-6 and abs(ev['carton_depth_below_tool_down_m'] - 0.0665 - 0.0665) < 1e-9
    corners = (carton[:3, :3] @ (rp._SIGNS * np.asarray(size) / 2).T).T + carton[:3, 3]
    assert abs(corners[:, 2].min() - (0.20 - ev['carton_depth_below_tool_down_m'])) < 1e-9
    f = rp.footprint_on_belt(G, T_rel, size, dict(BELT, reserve_m=0.01))
    assert f['inside']
    ok = rp.check_tool_yz(G, G, T_rel[:3, :3])
    assert ok['valid'] and abs(ok['carton_edge_from_base_xy_deg']) < 1e-6
    off = G.copy(); off[:3, :3] = rz(np.radians(1.)) @ G[:3, :3]
    assert not rp.check_tool_yz(G, off, T_rel[:3, :3])['valid']


def test_replay_lists_the_stack_shift_y_option():
    out = subprocess.run([sys.executable, str(ROOT / 'tools/replay_single_carton_record.py'), '--help'],
                         capture_output=True, text=True, cwd=ROOT, check=True).stdout
    assert '--stack-shift-y-m' in out and '--stack-closer-m' in out


def test_y_variants_move_every_machine_coordinate_with_the_layout():
    base = json.loads((ROOT / 'outputs/workbench/single_carton.field_obsR_20261211_box233.json').read_text())
    path = ROOT / 'outputs/workbench/single_carton.field_obsR_20261211_box233_ybase10_analysis_20261213.json'
    if not path.is_file():
        pytest.skip('variant not generated (docs/evidence/20261213_base_shift_y/make_variants.py)')
    v = json.loads(path.read_text())
    assert v['site_layout']['offline_robot_base_shift']['xyz_m'] == [0., -0.1, 0.]
    assert np.allclose(v['release_pose']['position_region']['y_m'], np.add(base['release_pose']['position_region']['y_m'], 0.1))
    for a, b in zip(v['release_pose']['transverse_belts']['belts'], base['release_pose']['transverse_belts']['belts']):
        assert np.allclose(a['y_m'], np.add(b['y_m'], 0.1)) and a['x_m'] == b['x_m']
    assert np.allclose(v['detach_side_step']['walls_base_y_m'], np.add(base['detach_side_step']['walls_base_y_m'], 0.1))
    assert np.allclose(v['continuous_job']['target_order']['channel_lateral_bounds_m'],
                       np.subtract(base['continuous_job']['target_order']['channel_lateral_bounds_m'], 0.1))
