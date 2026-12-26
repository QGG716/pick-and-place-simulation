"""The stops of jobs 0354be46 and b1745f8f: retake an unmeasurable frame, a face beyond the side panel, a lone top face.
Every option is off by default. Fakes and synthetic numbers only; physical acceptance NOT_RUN."""
import time

import numpy as np
import pytest

from test_continuous_job import FakeManager, box, config, events, frame, front_face, run, top_face
from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton import far_edge_length as F
from unloading_sim.workbench.single_carton import layered

RETRY = dict(mode=J.UNMEASURABLE_FRAME_RETRY_MODE, attempts=2, wait_s=1, basis='test')
TYPES = [dict(name=n, size_m=s) for n, s in (('SMALL_175', [.175, .133, .113]), ('LARGE_213', [.213, .140, .113]),
                                              ('LARGE_233', [.233, .160, .133]), ('LARGE_233_168', [.233, .168, .133]))]
GEOMETRY = dict(missing_boundary_policy=dict(
    mode='DEFAULT_SIZE', size_m=[.175, .133, .113], basis='test', thickness_check=dict(mode='GROW_TO_TYPE_EDGE', tolerance_m=.012, basis='test'),
    carton_types=dict(types=TYPES, basis='test', face_match='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION')))
LENGTH = dict(mode=F.LENGTH_MODE, basis='test'); LONE = dict(mode=F.LONE_TOP_MODE, basis='test')


def unmeasurable():
    return [], [front_face(0, (-0.575, 0, 0.05))], 1


def test_an_unmeasurable_frame_is_taken_again(tmp_path):
    m = FakeManager([unmeasurable(), frame(0)])
    started = time.monotonic(); job = J.ContinuousJob(m, config(tmp_path, max_cartons=1, unmeasurable_frame_retry=RETRY)); status = run(job)
    assert status['end']['reason'] == 'CARTON_COUNT_REACHED' and m.observed == 2 and m.executed == 1
    assert time.monotonic() - started >= 1.
    assert [e['attempt'] for e in events(job) if e['kind'] == 'unmeasurable_frame_retry'] == [1]


def test_the_retries_are_bounded_and_nothing_moves(tmp_path):
    m = FakeManager([unmeasurable() for _ in range(5)])
    status = run(J.ContinuousJob(m, config(tmp_path, unmeasurable_frame_retry=RETRY)))
    assert status['end']['reason'] == 'NO_PLANNABLE_TARGET' and m.observed == 3 and m.executed == 0


def test_an_empty_frame_is_not_retried(tmp_path):
    m = FakeManager([([], [], 0), frame(0)])
    assert run(J.ContinuousJob(m, config(tmp_path, unmeasurable_frame_retry=RETRY)))['end']['reason'] == 'NO_TARGET_DETECTED' and m.observed == 1


def test_stop_ends_the_wait(tmp_path):
    m = FakeManager([unmeasurable(), frame(0)]); J.ContinuousJob.POLL_S = .002
    job = J.ContinuousJob(m, config(tmp_path, unmeasurable_frame_retry=dict(RETRY, wait_s=30))); job.start()
    time.sleep(.3); job.stop(); job.thread.join(5.)
    assert not job.running and m.observed == 1 and m.executed == 0


@pytest.mark.parametrize('bad', (dict(RETRY, attempts=0), dict(RETRY, wait_s=.5), dict(RETRY, basis=' '), dict(mode='X'), True))
def test_the_retry_setting_is_validated(tmp_path, bad):
    with pytest.raises(ValueError, match='UNMEASURABLE_FRAME_RETRY_INVALID'):
        J.settings(config(tmp_path, unmeasurable_frame_retry=bad))
    assert 'unmeasurable_frame_retry' not in J.settings(config(tmp_path))


def queue(tmp_path, rejected, **extra):
    order = dict(mode='TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT', layer_tolerance_m=.05, basis='test', channel_lateral_bounds_m=[-.4, .4],
                 channel_basis='test', facing_base_xy=[-1., 0.], facing_basis='test', unresolved_top_face=dict(mode=J.UNRESOLVED_TOP_FACE_MODE, basis='test'), **extra)
    job = J.ContinuousJob(FakeManager([]), config(tmp_path, target_order=order))
    boxes = [box(0, (-.58, .10, -.10), size=(.21, .14, .11)), box(1, (-.58, -.10, -.10), size=(.21, .14, .11))]
    camera = np.array([0., 0., .4])
    result = J.target_order(boxes, rejected, job.settings['target_order'], camera_position=camera)
    return job._batch_queue(result, boxes, rejected, camera)


OUTSIDE = dict(unresolved_outside_channel=dict(mode=J.UNRESOLVED_OUTSIDE_CHANNEL_MODE, basis='test'))


@pytest.mark.parametrize('y', (.56, -.56))
def test_a_face_beyond_the_side_panel_does_not_cut_the_batch(tmp_path, y):
    corner = [top_face(3, (-.54, y, -.05), .09, .09)]
    before = queue(tmp_path, corner)[1]; members, record = queue(tmp_path, corner, **OUTSIDE)
    assert 'unresolved_outside_channel' not in before
    assert sorted(members) == [0, 1] and record['stopped_at_unresolved'] is None and record['unresolved_outside_channel'] == [3]


def test_the_batch_still_stops_at_a_carton_reaching_into_the_channel(tmp_path):
    inside = [top_face(3, (-.54, .42, -.05), .2, .14)]
    assert queue(tmp_path, inside, **OUTSIDE) == queue(tmp_path, inside)
    assert 'unresolved_outside_channel' not in queue(tmp_path, inside, **OUTSIDE)[1]


def test_the_outside_setting_needs_the_channel(tmp_path):
    with pytest.raises(ValueError, match='UNRESOLVED_OUTSIDE_CHANNEL_INVALID'):
        J.settings(config(tmp_path, target_order=dict(mode='TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT', basis='test', **OUTSIDE)))


def test_the_recovery_options_are_off_by_default_and_depend_on_each_other():
    assert F.recovery_options(GEOMETRY) is None and F.recovery_options(None) is None
    with pytest.raises(ValueError, match='NEEDS_FAR_EDGE_LENGTH_POLICY'):
        F.recovery_options(dict(GEOMETRY, lone_top_type_height_policy=LONE))
    with pytest.raises(ValueError, match='NEEDS_SPAN_FACE_MATCH'):
        F.recovery_options(dict(far_edge_length_policy=LENGTH, lone_top_type_height_policy=LONE))
    assert F.recovery_options(dict(GEOMETRY, far_edge_length_policy=LENGTH, lone_top_type_height_policy=LONE))['lone_top'] == LONE


def lone(size, status='EXTENDED', clipped=(), up=1.):
    from unloading_sim.workbench.single_carton.measured_envelope import missing_boundary_policy
    return F.lone_top_height(missing_boundary_policy(GEOMETRY), size, clipped, up, dict(status=status, axis=0))


def test_a_lone_top_takes_the_height_only_when_every_type_agrees():
    assert lone((.210, .139))[0] == pytest.approx(.113)
    assert lone((.228, .131))[1]['status'] == 'MATCHING_TYPES_DIFFER_IN_HEIGHT'
    assert lone((.196, .131))[1]['status'] == 'FACE_MATCHES_NO_TYPE'
    assert lone((.210, .139), clipped=['bottom'])[0] is None and lone((.210, .139), up=.2)[0] is None


def test_the_upper_right_carton_read_short_is_not_given_113_mm():
    # 233 x 133 x 162 mm by tape, read 220 mm long: alone it fits LARGE_213 only, 49 mm too low.
    assert lone((.220, .131), status='NOT_A_FREE_EDGE')[0] is None


def test_the_layer_bottom_uses_the_type_height():
    c = np.array([-.58, -.28, -.05]); size = np.array([.207, .139, .001]); pose = np.eye(4); pose[:3, 3] = c
    corners = [list(c + np.array([a, b, d]) * size / 2) for a in (-1, 1) for b in (-1, 1) for d in (-1, 1)]
    face = dict(center_m=list(c + [0, 0, .0005]), normal=[0., 0., 1.], u=[1., 0., 0.], v=[0., 1., 0.], size_m=[.207, .139])
    b = dict(faces=[face], pose=pose.tolist(), size_m=size.tolist(), quality=dict(depth_measured=False), measured_box=dict(corners_m=corners, pose=pose.tolist(), size_m=size.tolist(), faces=[face]))
    assert layered.measure(b, 0.)['bottom_rest_m'] is None
    b['quality']['lone_top_type_height'] = dict(status='HEIGHT_FROM_CARTON_TYPE', height_m=.113)
    m = layered.measure(b, 0.)
    assert m['bottom_rest_m'] == pytest.approx(m['top_m'] - .113) and m['bottom_source'] == 'TOP_LESS_THE_CARTON_TYPE_HEIGHT'


def test_the_release_gap_uses_the_type_height_of_a_lone_top():
    """Frame a9301409 det 0: the placeholder thickness (1 mm) made the 8 mm envelope margin look like 121 mm."""
    from unloading_sim.workbench.single_carton.layered_job import release_margin
    face = np.eye(4); face[2, 3] = -.044-.0005; envelope = np.eye(4); envelope[2, 3] = (-.0365-.1649)/2
    b = dict(grip_face='top', pose=envelope, size_m=[.228, .159, .1649-.0365], measured_box=dict(pose=face, size_m=[.21, .139, .001]),
             quality=dict(depth_measured=False))
    assert release_margin(b, .005, .0015)['remaining_m'] < 0
    b['quality']['lone_top_type_height'] = dict(status='HEIGHT_FROM_CARTON_TYPE', height_m=.113)
    assert release_margin(b, .005, .0015)['bottom_extension_m'] == pytest.approx(.1649-.044-.113, abs=1e-6)
    b['quality']['lone_top_type_height'] = dict(status='NOT_A_TOP_FACE')
    assert release_margin(b, .005, .0015)['bottom_extension_m'] > .1
