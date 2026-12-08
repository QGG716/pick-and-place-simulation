"""Display helpers of tools/view_support_front_pull_in_sim.py (user 2026-12-08 "把目前的进展，呈现到三维查看器中").

Display only: the section copy and the own-support colouring never touch a planning scene."""
import importlib.util
from pathlib import Path

import numpy as np
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('view_sfp', ROOT/'tools/view_support_front_pull_in_sim.py')
view = importlib.util.module_from_spec(spec); spec.loader.exec_module(view)

T = 'abc-carton-0'


def pose(x=0., y=0., z=0.):
    P = np.eye(4); P[:3, 3] = (x, y, z); return P.tolist()


def test_own_support_takes_parts_not_shared_lower_pieces():
    assert view.own_support(f'rgbd_resting_support_2_for_{T}', T)
    assert view.own_support(f'rgbd_resting_support_2_for_{T}_top', T)
    assert view.own_support(f'rgbd_resting_support_2_for_{T}_body', T)
    assert not view.own_support(f'rgbd_resting_support_2_for_x-carton-1_top_adj_for_{T}', T)
    assert not view.own_support(f'rgbd_resting_support_2_for_{T}_beside_0', T)
    assert not view.own_support(f'rgbd_support_{T}', T)


def test_section_cuts_own_support_to_the_target_width_and_drops_the_rest():
    box = dict(id=T, pose=pose(-.7, .05, .38), size_m=[.12, .15, .18])
    scene = dict(world=[
        dict(id=f'rgbd_resting_support_2_for_{T}_body', category=view.OWN_BODY, pose=pose(-.82, .06, .07), size=[.42, 1.62, .45]),
        dict(id=f'rgbd_resting_support_2_for_{T}_top', category=view.OWN_TOP, pose=pose(-.82, .06, .30), size=[.42, 1.62, .046]),
        dict(id='other', category='confirmed_stack_support', pose=pose(), size=[1., 1., 1.]),
        dict(id='obstacle', category='observed', pose=pose(), size=[.1, .1, .1])])
    cut, boxes = view.section_scene(scene, [box, dict(id='n', pose=pose(), size_m=[.1, .1, .1])], T, np.array([1., 0., 0.]))
    assert [b['id'] for b in boxes] == [T]
    assert len(cut['world']) == 2 and all(o['category'].startswith('本箱') for o in cut['world'])
    for o in cut['world']:
        P = np.asarray(o['pose'])
        # face normal +X: lateral is base Y; the cut keeps the target's 0.15 m plus 2 x 0.03 m around y 0.05
        assert abs(o['size'][1] - (.15 + 2 * view.SECTION_MARGIN_M)) < 1e-9 and abs(P[1, 3] - .05) < 1e-9
        assert o['size'][0] == .42 and P[0, 3] == -.82
    # the source scene is unchanged (display copy)
    assert scene['world'][0]['size'] == [.42, 1.62, .45]


def test_section_needs_the_target_box():
    assert view.section_scene(dict(world=[]), [], None, None) == (None, None)


def test_fact_lines_of_a_missing_batch_carton():
    assert view.fact_lines('0f', dict(missing=True, batch_size=1, stop='QUEUE_DONE')) == ['这一批只有 1 箱（QUEUE_DONE），没有这一箱']


def test_gpu_view_task_boxes_take_their_rotation():
    """scene_gpu draws a rotated task object (tilted support, measured carton) with its rotation, not axis-aligned."""
    import mujoco
    import pytest
    pytest.importorskip('mujoco')
    from unloading_sim.workbench.single_carton.scene_gpu import DisplayModel
    d = DisplayModel(None, None)
    a = np.deg2rad(3.)
    R = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]]) @ np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    P = np.eye(4); P[:3, :3] = R; P[:3, 3] = (-.7, .01, .4)
    d.set_task([('k', 'l', P, np.array([.1, .07, .06]), [1, 1, 0, 1])])
    mujoco.mj_kinematics(d.model, d.data)
    g = d.geom_ids['task0']
    assert np.allclose(d.data.geom_xpos[g], P[:3, 3]) and np.allclose(d.data.geom_xmat[g].reshape(3, 3), R, atol=1e-9)
