"""Dual-camera vision (PER_CAMERA_OVERLAP_FUSION, user decisions 2026-12-06/07): every camera is
detected, segmented and recovered on its own frame; the same carton seen by both cameras is taken
from the camera with fewer missing edges and checked by the other. Fake models only, no device."""
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from time import monotonic_ns
from types import SimpleNamespace
import threading
import time
import numpy as np
import pytest
from unloading_sim.workbench.contracts import DetectionResult, Source
from unloading_sim.workbench.single_carton import cameras as rig
from unloading_sim.workbench.single_carton import dual_vision as DV
from unloading_sim.workbench.single_carton.geometry import corners
from unloading_sim.workbench.single_carton.live import LiveVision
from unloading_sim.workbench.single_carton.perception import SecondaryView
from unloading_sim.workbench.single_carton.runtime import TaskManager
import field_like_scene as fl
from test_single_carton_live import exposure, until

ORDER = ['upper', 'lower']
GEOMETRY = dict(size_policy='MEASURED_PER_INSTANCE', size_policy_basis='SYNTHETIC_DUAL_CAMERA')


def pose(x, y, z):
    T = np.eye(4); T[:3, 3] = (x, y, z); return T.tolist()


def box(cid, index, centre, size, missing=0, measured_size=None):
    """A recovered-box record with the fields the fusion reads."""
    measured_size = list(size) if measured_size is None else list(measured_size)
    intervals = [dict(axis=a, side=s, method='MISSING_BOUNDARY_DEFAULT_SIZE' if k < missing else 'DIRECT_DEPTH_BOUNDARY')
                 for k, (a, s) in enumerate((a, s) for a in range(3) for s in (-1, 1))]
    return dict(id=f'{cid}-obs-carton-{index}', detection_index=index, pose=pose(*centre), size_m=list(size),
                corners_m=corners(pose(*centre), size).tolist(),
                measured_box=dict(pose=pose(*centre), size_m=measured_size, corners_m=corners(pose(*centre), measured_size).tolist()),
                uncertainty=dict(kind='MEASURED_BOUNDARY_INTERVALS', intervals=intervals))


def rejected(index, face=None, reason='HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD'):
    evidence = {} if face is None else dict(observed_face=dict(center_m=list(face), normal=[-1, 0, 0]))
    return dict(detection_index=index, reason=reason, evidence=evidence)


# --- fusion rule ---------------------------------------------------------------------

def test_single_camera_cartons_pass_through_tagged_and_inputs_unchanged():
    per = {'upper': ([box('upper', 0, (-.5, 0, .4), (.18, .14, .12))], [rejected(1)]),
           'lower': ([box('lower', 0, (-.5, .6, .2), (.18, .14, .12))], [])}
    before = deepcopy(per)
    boxes, out_rejected, record = DV.fuse(per, ORDER)
    assert per == before
    assert [(b['camera_id'], b['id']) for b in boxes] == [('upper', 'upper-obs-carton-0'), ('lower', 'lower-obs-carton-0')]
    assert [(r['camera_id'], r['detection_index']) for r in out_rejected] == [('upper', 1)]
    assert record['pairs'] == [] and record['superseded'] == [] and record['scene'] == 'NOT_FUSED_YET_PLANNING_REFUSED'
    assert not any('cross_camera' in b for b in boxes)


def test_same_carton_takes_the_camera_with_fewer_missing_edges_and_the_other_checks_it():
    upper = box('upper', 0, (-.5, 0, .4), (.20, .16, .14), missing=2, measured_size=(.17, .13, .08))
    lower = box('lower', 3, (-.502, .003, .401), (.19, .15, .13), missing=0, measured_size=(.17, .13, .11))
    boxes, out_rejected, record = DV.fuse({'upper': ([upper], []), 'lower': ([lower], [])}, ORDER)
    assert [b['id'] for b in boxes] == ['lower-obs-carton-3'] and out_rejected == []
    check = boxes[0]['cross_camera']
    assert check['status'] == 'PASS' and check['other_camera_id'] == 'upper' and check['other_missing_edges'] == 2
    assert check['tolerance_m'] == DV.CROSS_CAMERA_TOLERANCE_M
    (pair,) = record['pairs']
    assert pair['status'] == 'PASS' and pair['chosen']['camera_id'] == 'lower' and pair['other']['camera_id'] == 'upper'


@pytest.mark.parametrize('upper_measured,lower_measured,chosen', [
    ((.17, .13, .11), (.17, .13, .10), 'upper'),   # same missing edges: larger measured box
    ((.17, .13, .10), (.17, .13, .10), 'upper'),   # full tie: camera order (primary first)
    ((.17, .13, .09), (.17, .13, .10), 'lower'),
])
def test_ties_are_decided_by_measured_size_then_camera_order(upper_measured, lower_measured, chosen):
    upper = box('upper', 0, (-.5, 0, .4), (.19, .15, .13), missing=1, measured_size=upper_measured)
    lower = box('lower', 0, (-.5, 0, .4), (.19, .15, .13), missing=1, measured_size=lower_measured)
    boxes, _, _ = DV.fuse({'upper': ([upper], []), 'lower': ([lower], [])}, ORDER)
    assert [b['camera_id'] for b in boxes] == [chosen]


def test_disagreeing_measurements_are_a_conflict_kept_only_as_obstacles():
    # The chosen camera (no missing edge) closed its envelope 4 cm short of what the other camera measured.
    upper = box('upper', 0, (-.5, 0, .4), (.18, .14, .12), missing=0, measured_size=(.17, .13, .11))
    lower = box('lower', 1, (-.5, .03, .4), (.26, .16, .14), missing=2, measured_size=(.24, .13, .11))
    boxes, out_rejected, record = DV.fuse({'upper': ([upper], []), 'lower': ([lower], [])}, ORDER)
    assert boxes == []
    assert [(r['camera_id'], r['detection_index'], r['reason']) for r in out_rejected] == [
        ('upper', 0, 'CROSS_CAMERA_MEASUREMENT_CONFLICT'), ('lower', 1, 'CROSS_CAMERA_MEASUREMENT_CONFLICT')]
    evidence = out_rejected[0]['evidence']
    assert evidence['target'] is False and evidence['obstacle_kept'] is True and evidence['own_box']['id'] == 'upper-obs-carton-0'
    assert evidence['other_measured_corner_outside_chosen_envelope_m'] > DV.CROSS_CAMERA_TOLERANCE_M
    assert record['pairs'][0]['status'] == 'CONFLICT'


def test_cartons_apart_are_not_paired_and_each_carton_pairs_once():
    a = box('upper', 0, (-.5, 0, .4), (.18, .14, .12))
    b = box('upper', 1, (-.5, .3, .4), (.18, .14, .12))
    c = box('lower', 0, (-.5, .004, .4), (.18, .14, .12), missing=1)
    d = box('lower', 1, (-.5, .001, .4), (.18, .14, .12), missing=1)   # a second lower detection of carton a
    boxes, _, record = DV.fuse({'upper': ([a, b], []), 'lower': ([c, d], [])}, ORDER)
    assert len(record['pairs']) == 1 and record['pairs'][0]['other']['box_id'] == 'lower-obs-carton-1'   # nearest
    assert [x['id'] for x in boxes] == ['upper-obs-carton-0', 'upper-obs-carton-1', 'lower-obs-carton-0']


def test_a_rejection_inside_a_carton_the_other_camera_measured_is_that_carton():
    measured = box('upper', 0, (-.5, 0, .4), (.18, .14, .12))
    per = {'upper': ([measured], [rejected(2, face=(-.62, .30, .40))]),
           'lower': ([], [rejected(0, face=(-.59, .01, .41)), rejected(1, face=(-.62, .30, .40)),
                          rejected(4, reason='OUTSIDE_WORKSPACE_IGNORED')])}
    boxes, out_rejected, record = DV.fuse(per, ORDER)
    assert [b['id'] for b in boxes] == ['upper-obs-carton-0']
    (item,) = record['superseded']
    assert item['camera_id'] == 'lower' and item['detection_index'] == 0 and item['status'] == 'MEASURED_BY_OTHER_CAMERA'
    assert item['measured_by'] == dict(camera_id='upper', box_id='upper-obs-carton-0', detection_index=0)
    # Rejected by both cameras (or without an observed face): every camera's obstacle stays.
    assert [(r['camera_id'], r['detection_index']) for r in out_rejected] == [('upper', 2), ('lower', 1), ('lower', 4)]
    assert '另一台已测出而本台未恢复 1 个' in DV.summary(record, {'upper': '上相机', 'lower': '下相机'})


def test_cameras_must_match_the_configured_rig():
    with pytest.raises(ValueError, match='CAMERA_FUSION_CAMERAS_DIFFER'):
        DV.fuse({'upper': ([], [])}, ORDER)


# --- real recovery on two synthetic views ---------------------------------------------

OBJECTS = [fl.upper_box(), fl.lower_box(.015), fl.side_neighbour(+1, .03, 0.)]


def synthetic_view(cam, name):
    p, ident, _ = fl.render(OBJECTS, cam=cam)
    p = fl.stereo_shadow(fl.add_noise(p))
    depth = np.round(np.nan_to_num(p[..., 2], nan=0.) * 1000).astype(np.uint16)
    frame = SimpleNamespace(observation_id=name, rgb=fl.gray(ident), depth=depth, depth_scale_m=.001, device_id=name,
                            intrinsics=dict(width=fl.W, height=fl.H, fx=fl.FX, fy=fl.FY, ppx=fl.CX, ppy=fl.CY,
                                            model='SYNTHETIC_PINHOLE', coeffs=[0.] * 5))
    masks, items = [], []
    for i in range(len(OBJECTS)):
        mask = ident == i
        ys, xs = np.nonzero(mask)
        masks.append(mask)
        items.append(dict(label='carton', score=.9, frame_id='camera_optical', center_m=None, bbox_xyxy=[float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max())]))
    result = DetectionResult(name, Source.LIVE, monotonic_ns(), tuple(items), tuple(masks), 'SYNTHETIC_TEST')
    return frame, result


def two_views(drop_m=.04):
    upper = fl.T_base_cam(); lower = upper.copy(); lower[2, 3] -= drop_m
    (fu, ru), (fl_, rl) = synthetic_view(upper, 'upper-obs'), synthetic_view(lower, 'lower-obs')
    view = SecondaryView('lower', fl_, (0.,) * 6, {}, tuple(map(tuple, lower)), {})
    observation = SimpleNamespace(frame=fu, world_camera=tuple(map(tuple, upper)), generation=0, secondary=(view,))
    return observation, {'upper': ru, 'lower': rl}


def test_two_synthetic_views_recover_one_carton_each_side_and_fuse_the_overlap():
    observation, results = two_views()
    per = DV.recover_all(observation, results, 'upper', GEOMETRY)
    boxes, out_rejected, record = DV.fuse(per, ORDER)
    # The upper carton: both cameras measure it; the upper camera (no missing edge) gives the box, checked.
    (pair,) = record['pairs']
    assert pair['status'] == 'PASS' and pair['chosen']['camera_id'] == 'upper' and pair['chosen']['detection_index'] == 0
    assert pair['other_measured_corner_outside_chosen_envelope_m'] <= DV.CROSS_CAMERA_TOLERANCE_M
    # The lower carton: only the lower camera measures it; the upper camera's rejection is that carton.
    assert [(s['camera_id'], s['detection_index'], s['measured_by']['camera_id']) for s in record['superseded']] == [('upper', 1, 'lower')]
    assert [(b['camera_id'], b['detection_index']) for b in boxes] == [('upper', 0), ('lower', 1)]
    # The fused upper carton is the upper camera's own recovery, unchanged apart from the tags.
    own = next(b for b in per['upper'][0] if b['detection_index'] == 0)
    assert {k: v for k, v in boxes[0].items() if k not in ('camera_id', 'cross_camera')} == own
    truth_pose, truth_size = OBJECTS[0]
    assert DV.excess(boxes[0], fl.truth_corners(truth_pose, truth_size)) <= 0
    # Only the neighbour no camera could bound stays unresolved, from both cameras.
    assert sorted((r['camera_id'], r['detection_index']) for r in out_rejected) == [('lower', 2), ('upper', 2)]


def test_a_further_camera_result_of_another_frame_is_refused():
    observation, results = two_views()
    results['lower'] = replace(results['lower'], observation_id='other-frame')
    with pytest.raises(ValueError, match='SAME_FRAME_REAL_SEGMENTATION_REQUIRED:lower'):
        DV.recover_all(observation, results, 'upper', GEOMETRY)


# --- task flow ------------------------------------------------------------------------

def rig_config(perception='PER_CAMERA_OVERLAP_FUSION'):
    devices = [dict(id='upper', model='GEMINI_335L', position='UPPER', serial='A', width=848, height=480, fps=30,
                    undistort='PINHOLE_REMAP'),
               dict(id='lower', model='GEMINI_335L', position='LOWER', serial='B', width=848, height=480, fps=30,
                    undistort='PINHOLE_REMAP', camera_extrinsics='lower.json')]
    return dict(cameras=dict(mode='DUAL_GEMINI_335L', basis='test', perception=perception, primary='upper', devices=devices),
                geometry=GEOMETRY)


def test_perception_mode_is_explicit_and_selects_the_fusion():
    c = rig_config()
    assert rig.fusion(c) and rig.camera_order(c) == ORDER and rig.camera_labels(c) == {'upper': '上相机', 'lower': '下相机'}
    assert not rig.fusion(rig_config('PRIMARY_ONLY')) and not rig.fusion({})
    assert not any('perception' in e for e in rig.issues(c))
    assert any(e.startswith('cameras.perception') for e in rig.issues(rig_config('FUSE_EVERYTHING')))


def manager(config):
    m = TaskManager.__new__(TaskManager)
    m.config = config; m.backend = SimpleNamespace(observation_generation=0); m.precompute_lock = threading.Lock()
    m.box_pool = None; m.detector = None
    return m


def test_perceive_recovers_every_camera_records_both_and_builds_no_scene():
    observation, results = two_views()
    m = manager(rig_config()); records = {}; arrays = {}
    target = SimpleNamespace(boxes=None, scene='untouched')
    out_rejected = m.perceive(observation, results['upper'], target, lambda name, value, **_: records.__setitem__(name, value),
                              lambda name, value: arrays.__setitem__(name, value), lambda _: None, lambda: False, lambda _: None,
                              secondary_results={'lower': results['lower']})
    assert target.scene is None and [b['camera_id'] for b in target.boxes] == ['upper', 'lower']
    assert target.camera_fusion['pairs'][0]['status'] == 'PASS'
    assert set(records) == {'detections.json', 'detections.camera-lower.json', 'geometry.json'}
    assert set(arrays) == {'segmentation.npz', 'segmentation.camera-lower.npz'}
    assert records['detections.camera-lower.json']['observation_id'] == 'lower-obs'
    geometry = records['geometry.json']
    assert geometry['camera_fusion'] is target.camera_fusion and set(geometry['per_camera_geometry']) == set(ORDER)
    assert geometry['rejected'] == out_rejected
    phase, reason = m.classify(target.boxes, out_rejected, target.scene)
    assert phase == DV.PHASE and '不能规划' in reason


def test_without_the_fusion_mode_nothing_is_inferred_for_further_cameras():
    m = manager(rig_config('PRIMARY_ONLY'))
    observation, _ = two_views()
    assert m.infer_secondary(observation, lambda: False) == {}


def test_infer_secondary_uses_the_shared_model_for_each_further_frame():
    observation, results = two_views()
    calls = []
    class Vision:
        def infer_frozen(self, frame, generation, cancelled, progress=None, camera=None):
            calls.append(('frozen', frame.observation_id, camera)); return results[camera]
        def infer_standing(self, frame, generation, cancelled, camera=None):
            calls.append(('standing', frame.observation_id, camera)); return results[camera]
    m = manager(rig_config()); m.backend.vision = Vision()
    assert m.infer_secondary(observation, lambda: False) == {'lower': results['lower']}
    assert m.infer_secondary(observation, lambda: False, standing=True) == {'lower': results['lower']}
    assert calls == [('frozen', 'lower-obs', 'lower'), ('standing', 'lower-obs', 'lower')]


# --- live loop ------------------------------------------------------------------------

class Model:
    def __init__(self, **kw): self.seen = []; self.gate = threading.Event(); self.gate.set()
    def detect_boxes(self, f):
        self.seen.append(f.observation_id)
        return DetectionResult(f.observation_id, f.stamp.source, 1,
                               ({'label': 'box', 'score': .9, 'bbox_xyxy': [0, 0, 20, 15], 'center_m': None, 'frame_id': 'camera_optical'},))
    def segment(self, f, d):
        self.gate.wait(2)
        return replace(d, masks=(np.ones(f.depth.shape, bool),))


def side(i):
    return replace(exposure(i), observation_id=f'lower-{i}', device_id='LOWER')


def test_live_loop_serves_further_cameras_in_turn_and_keeps_their_results_apart():
    model = Model(); model.gate.clear(); v = LiveVision({}, factory=lambda **_: model); v.side_cameras = {'lower'}; v.start()
    try:
        v.offer(exposure(1), None, 0)
        until(lambda: v.current is not None)
        v.offer(exposure(2), None, 0); v.offer(side(3), None, 0, camera='lower')
        v.offer(side(4), None, 0, camera='unknown')   # not a configured further camera: ignored
        model.gate.set()
        until(lambda: v.completed >= 3)
        assert model.seen == ['frame-1', 'frame-2', 'lower-3'] or model.seen == ['frame-1', 'lower-3', 'frame-2']
        outputs, _, _ = v.snapshot()
        assert outputs['segmentation'].frame.observation_id == 'frame-2'
        lower = v.camera_snapshot()['lower']
        assert lower['segmentation'].frame.observation_id == 'lower-3' and 'unknown' not in v.camera_snapshot()
    finally:
        v.close(); model.gate.set()


def test_frozen_and_standing_frames_of_a_further_camera_are_inferred_and_kept_apart():
    model = Model(); v = LiveVision({}, factory=lambda **_: model); v.side_cameras = {'lower'}; v.start()
    try:
        result = v.infer_frozen(side(7), 0, camera='lower')
        assert result.observation_id == 'lower-7' and 'segmentation' not in v.snapshot()[0]
        assert v.camera_snapshot()['lower']['segmentation'].frame.observation_id == 'lower-7'
        model.gate.clear(); v.offer(side(8), None, 0, camera='lower')
        until(lambda: v.current is not None)
        waiter = {}
        thread = threading.Thread(target=lambda: waiter.update(r=v.infer_standing(side(8), 0, camera='lower')))
        thread.start(); time.sleep(.05); model.gate.set(); thread.join(3)
        assert waiter['r'].observation_id == 'lower-8' and model.seen.count('lower-8') == 1
        assert v.last_result is None and v.last_side_results['lower'][0] == 'lower-8'
    finally:
        v.close(); model.gate.set()


def test_pause_and_invalidate_drop_further_camera_frames():
    model = Model(); model.gate.clear(); v = LiveVision({}, factory=lambda **_: model); v.side_cameras = {'lower'}; v.start()
    try:
        v.offer(exposure(1), None, 0); until(lambda: v.current is not None)
        v.offer(side(2), None, 0, camera='lower'); assert 'lower' in v.side_pending
        v.pause('运动中暂停实时检测'); assert v.side_pending == {}
        v.resume(); v.offer(side(3), None, 0, camera='lower'); assert 'lower' in v.side_pending
        v.invalidate(1); assert v.side_pending == {} and v.camera_snapshot() == {}
    finally:
        v.close(); model.gate.set()


def test_frame_to_camera_map_is_bounded_and_keeps_queued_frames():
    v = LiveVision({}, factory=Model)
    with v.condition:
        v.side_pending['lower'] = (side(0), None, 0, None); v._remember('lower-0', 'lower')
        for i in range(1, 200):
            v._remember(f'f{i}', 'lower')
    assert len(v.frame_camera) == LiveVision.FRAME_CAMERA_LIMIT
    assert 'lower-0' in v.frame_camera and 'f199' in v.frame_camera and 'f1' not in v.frame_camera


def test_the_per_frame_target_cap_is_an_explicit_detector_option():
    from unloading_sim.workbench.single_carton.perception import detection_result, MAX_TARGETS
    from unloading_sim.workbench.single_carton.hf_detector_core import MAX_TARGETS_LIMIT
    frame = SimpleNamespace(observation_id='f', stamp=SimpleNamespace(source=Source.LIVE))
    boxes = [dict(label='box', score=.3, bbox_xyxy=[i, 0., i + 5., 5.]) for i in range(25)]
    assert MAX_TARGETS == 20 and MAX_TARGETS_LIMIT >= 100
    with pytest.raises(ValueError, match='TOO_MANY_TARGETS'):
        detection_result(frame, boxes)                       # absent: unchanged 20
    assert len(detection_result(frame, boxes, max_targets=40).detections) == 25
