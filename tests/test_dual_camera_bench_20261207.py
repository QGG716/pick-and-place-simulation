"""Dual Gemini 335L vision bench (tools/dual_camera_vision_bench.py, user 2026-12-07 "我自己搭了个架子，
先用真实纸箱跑一次双相机视觉"): the flat-board calibration and the vision run, on synthetic images.
No camera, no robot, no GPU server."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('dual_camera_vision_bench', ROOT / 'tools/dual_camera_vision_bench.py')
bench = importlib.util.module_from_spec(spec); spec.loader.exec_module(bench)
W, H, F = 848, 480, 405.


def look_at(position, target):
    z = np.asarray(target, float) - position; z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.]); x /= np.linalg.norm(x); y = np.cross(z, x)
    T = np.eye(4); T[:3, :3] = np.column_stack((x, y, z)); T[:3, 3] = position
    return T


def view(board, T_world_camera, serial):
    K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.]])
    rgb = board.render(np.linalg.inv(T_world_camera), K, (W, H))
    return SimpleNamespace(observation_id=serial, device_id=serial, rgb=rgb, depth=np.zeros((H, W), np.uint16), depth_scale_m=.001,
                           intrinsics=dict(width=W, height=H, fx=F, fy=F, ppx=W / 2, ppy=H / 2, model='none', coeffs=[0.] * 5))


# The field AprilGrid (80 mm tags). The A3 print (60 mm tags) gave 16 mm relative camera position
# error at about 1.3 m in this synthetic view (beyond the 15 mm fusion tolerance): the bench warns.
@pytest.mark.parametrize('name,tolerance_m', [('field', .003)])
def test_flat_board_gives_both_cameras_in_one_upright_frame(name, tolerance_m):
    board = bench.boards()[name]
    lo, hi = board.extent(); centre = (np.asarray(lo) + np.asarray(hi)) / 2
    up = board.front_z   # cameras look at the printed face (the board lies face up)
    upper = look_at(centre + [.05, -.9, 1.0 * up], centre)
    lower = look_at(centre + [-.10, -1.0, .45 * up], centre)
    poses, record = bench.calibrate({'U': view(board, upper, 'U'), 'L': view(board, lower, 'L')}, board)
    assert record['premise'] == bench.BOARD_FLAT_NOTE
    # The world is the board frame turned so that +Z points to the cameras (up).
    flip = np.eye(4) if up > 0 else np.diag([1., -1., -1., 1.])
    upper, lower = flip @ upper, flip @ lower
    for serial, truth in (('U', upper), ('L', lower)):
        assert record['cameras'][serial]['pnp_rms_px'] < bench.PNP_WARN_PX
        assert abs(poses[serial][2, 3] - truth[2, 3]) < tolerance_m              # height above the board
        assert abs(poses[serial][2, 2] - truth[2, 2]) < .003                     # tilt of the optical axis
    relative = np.linalg.inv(poses['U']) @ poses['L']; truth = np.linalg.inv(upper) @ lower
    assert np.linalg.norm(relative[:3, 3] - truth[:3, 3]) < tolerance_m + .001
    assert np.degrees(np.arccos(np.clip((np.trace(relative[:3, :3].T @ truth[:3, :3]) - 1) / 2, -1, 1))) < .3
    assert abs(record['camera_distance_m'] - np.linalg.norm(upper[:3, 3] - lower[:3, 3])) < tolerance_m + .001


def test_a_camera_that_cannot_see_the_board_is_reported():
    board = bench.boards()['a3']
    lo, hi = board.extent(); centre = (np.asarray(lo) + np.asarray(hi)) / 2
    up = board.front_z
    away = look_at(centre + [0, -1., up], centre + [2., 0, up])
    with pytest.raises(ValueError, match='只识别到 0 个标签'):
        bench.calibrate({'U': view(board, look_at(centre + [0, -.9, up], centre), 'U'), 'L': view(board, away, 'L')}, board)


def test_vision_run_recovers_fuses_and_summarises_like_the_rig():
    from test_dual_camera_vision_20261207 import two_views, GEOMETRY
    observation, results = two_views()
    frames = {'upper': observation.frame, 'lower': observation.secondary[0].frame}
    poses = {'upper': np.asarray(observation.world_camera), 'lower': np.asarray(observation.secondary[0].world_camera)}
    per_camera, fused, rejected, record = bench.run_vision(frames, {'upper': results['upper'], 'lower': results['lower']},
                                                            poses, ['upper', 'lower'], GEOMETRY)
    assert [(b['camera_id'], b['detection_index']) for b in fused] == [('upper', 0), ('lower', 1)]
    assert record['pairs'][0]['status'] == 'PASS' and set(record['recovery_s']) == {'upper', 'lower'}
    lines = bench.summary_lines(per_camera, fused, rejected, record, {'upper': 1.2, 'lower': 1.3})
    assert lines[0].startswith('融合：') and any('核对通过' in l for l in lines) and any('补测' in l for l in lines)
    image = frames['upper'].rgb.copy()
    bench.draw_box(image, fused[0], poses['upper'], frames['upper'].intrinsics, (60, 255, 120), 'U0')
    assert (image != frames['upper'].rgb).any()
    bench.write_json(Path(__import__('tempfile').mkdtemp()) / 'g.json', dict(boxes=fused, record=record))


def test_approximate_poses_take_the_floor_for_one_camera_and_the_operator_values_for_the_other():
    import field_like_scene as fl
    from test_dual_camera_vision_20261207 import synthetic_view, OBJECTS
    lower = look_at(np.array([.3, 0, 1.0]), [-.6, 0, .2])   # looks down at the floor (base z = 0.20) and the stack
    f_low, _ = synthetic_view(lower, 'L')
    # A level camera facing a wall 1.5 m away: no plane facing up.
    f_level = SimpleNamespace(**{**vars(f_low), 'observation_id': 'U', 'depth': np.full((fl.H, fl.W), 1500, np.uint16)})
    fit = bench.floor_fit(f_low)
    assert fit is not None and abs(fit['height_m'] - (lower[2, 3] - .20)) < .01
    truth_down = np.degrees(np.arcsin(-lower[2, 2]))
    assert abs(fit['pitch_down_deg'] - truth_down) < 1.
    assert bench.floor_fit(f_level) is None
    poses, record = bench.approximate_poses({'L': f_low, 'U': f_level}, 1.455, 0.)
    assert record['cameras']['U']['source'] == 'OPERATOR_HEIGHT_AND_PITCH' and record['cameras']['L']['source'] == 'FLOOR_FIT'
    assert abs(poses['U'][2, 3] - 1.455) < 1e-12 and abs(poses['U'][2, 2]) < 1e-12          # level optical axis
    assert abs(poses['L'][2, 3] - (lower[2, 3] - .20)) < .01
    assert record['premise'] == bench.APPROX_NOTE
    down = bench.level_pose(1., 30.)
    assert abs(np.degrees(np.arcsin(-down[2, 2])) - 30.) < 1e-9
