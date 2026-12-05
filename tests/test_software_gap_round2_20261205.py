"""Software gap round 2 (task 2026-12-05, user decisions D1-D7): fakes only.

No device, no motion and no valve command exist in these tests.
"""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton.cycle import Cycle, WAIT_RECEIVER
from test_single_carton_cycle import Clock, Robot, Vacuum
from test_detach_transfer_one_segment_20261202 import CONFIG, merged_plan
from test_software_gap_20261203 import Gate


# -- D1: gate after the grip confirmation, before the detach_transfer commit ------------

def test_d1_gate_after_grip_confirmation():
    records = []
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock)
    c = Cycle(robot, vacuum, CONFIG, lambda **e: records.append(e), lambda *a: None, lambda *a: None, clock)
    c.ready('t', merged_plan()); c.transfer_gate = Gate(clock, opens_at=clock() + 30.)()
    c.start(); robot.finish(); c.tick(); robot.finish(); c.tick()
    # The gate is closed, yet approach and contact ran and the vacuum is being established.
    assert c.state == 'ESTABLISH_VACUUM' and len(robot.calls) == 2
    vacuum.kpa = -65; clock.step(); vacuum.stamp = clock(); c.tick(); clock.step(1.1); c.tick(); vacuum.stamp = clock(); c.tick()
    assert c.state == WAIT_RECEIVER and c.gate_index == 2 and len(robot.calls) == 2
    states = [e['state'] for e in records if e.get('kind') == 'stage']
    assert states.index('ESTABLISH_VACUUM') < states.index(WAIT_RECEIVER)
    # Between establishing the vacuum and the gate there is only the grip confirmation (no motion).
    assert states[states.index('ESTABLISH_VACUUM') + 1:states.index(WAIT_RECEIVER)] == ['ATTACHMENT_CONFIRMED']
    clock.step(30.); vacuum.stamp = clock(); c.tick()
    assert c.state == 'DETACH_TRANSFER_LOADED' and len(robot.calls) == 3


# -- 2.1: the taken space is the nominal box shrunk 10 mm, outside the remaining envelopes ----

from types import SimpleNamespace as NS
from unloading_sim.workbench.single_carton import batch as B

CAM = np.eye(4); CAM[:3, 3] = [.45, 0., 0.]           # camera looking along world +Z
H, W, F = 60, 80, 60.


def _aabb(lo, hi, ident, pad=.015):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    T = np.eye(4); T[:3, 3] = (lo + hi) / 2
    nominal = dict(pose=T.tolist(), size_m=(hi - lo).tolist())
    return dict(id=ident, detection_index=0, pose=T.tolist(), size_m=(hi - lo + 2 * pad).tolist(), measured_box=nominal), (lo, hi)


def _render(solids, cam=CAM):
    v, u = np.mgrid[0:H, 0:W]
    d = np.stack([(u - W / 2) / F, (v - H / 2) / F, np.ones((H, W))], -1).reshape(-1, 3)
    o = cam[:3, 3]; best = np.full(len(d), np.inf)
    for lo, hi in solids:
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (lo - o) / d; t2 = (hi - o) / d
        near = np.nanmax(np.minimum(t1, t2), 1); far = np.nanmin(np.maximum(t1, t2), 1)
        hit = (far >= near) & (near > 0)
        best = np.where(hit & (near < best), near, best)
    z = np.where(np.isfinite(best), best, 0.).reshape(H, W)
    frame = NS(depth=np.round(z / .001).astype(np.uint16), rgb=np.full((H, W, 3), 120, np.uint8), depth_scale_m=.001,
               intrinsics=dict(fx=F, fy=F, ppx=W / 2, ppy=H / 2), observation_id='x')
    return NS(frame=frame, q_start=(0,) * 6, world_camera=cam)


def _scene():
    taken, taken_solid = _aabb([.2, -.1, .9], [.4, .1, 1.1], 'taken')
    nb, nb_solid = _aabb([0., -.1, .9], [.2, .1, 1.1], 'neighbour')
    wall = (np.array([-1., -1., 1.3]), np.array([2., 1., 1.31]))
    return taken, taken_solid, nb, nb_solid, wall


def _free_space(head, later, taken, nb, rule):
    sweep = B.swept_voxels([(0,) * 6], lambda q: [dict(lower=np.array([-.2, -.3, .5]), upper=np.array([.7, .3, 1.25]))], inflate_m=0.)
    world = [dict(id=nb['id'], pose=nb['pose'], size=nb['size_m'])]
    rec, _ = B.free_space_check(head, later, CAM, CAM, sweep, world, [taken], remaining=[nb], taken_rule=rule)
    return rec


def test_exposed_neighbour_side_face_is_not_new_under_the_round_2_rule():
    taken, ts, nb, ns, wall = _scene()
    head = _render([ts, ns, wall]); later = _render([ns, wall])
    legacy = _free_space(head, later, taken, nb, B.TAKEN_RULE_LEGACY)
    new = _free_space(head, later, taken, nb, B.TAKEN_RULE)
    assert legacy['status'] == 'FAIL' and legacy['taken_space_largest_px'] >= 9     # the 12-03 false rejection
    assert new['status'] == 'PASS' and new['taken_space_pixels'] == 0 and new['taken_rule'] == B.TAKEN_RULE
    assert new['taken_volumes'] == [dict(id='taken', source='MEASURED_BOX')]


def test_neighbour_sliding_out_of_its_envelope_into_the_slot_is_new():
    taken, ts, nb, ns, wall = _scene()
    head = _render([ts, ns, wall])
    slid = (ns[0] + [.03, 0, 0], ns[1] + [.03, 0, 0])                    # 30 mm: beyond its 15 mm pad
    rec = _free_space(head, _render([slid, wall]), taken, nb, B.TAKEN_RULE)
    assert rec['status'] == 'FAIL' and rec['taken_space_largest_px'] >= 9
    within = (ns[0] + [.01, 0, 0], ns[1] + [.01, 0, 0])                   # 10 mm: inside its own envelope (planned clearance)
    assert _free_space(head, _render([within, wall]), taken, nb, B.TAKEN_RULE)['taken_space_pixels'] == 0


def test_carton_dropped_into_the_slot_is_new():
    taken, ts, nb, ns, wall = _scene()
    head = _render([ts, ns, wall])
    recessed = (ts[0] + [0, 0, .02], ts[1] + [0, 0, .02])                 # 20 mm deeper than the taken face
    assert _free_space(head, _render([recessed, ns, wall]), taken, nb, B.TAKEN_RULE)['status'] == 'FAIL'
    forward = (ts[0] - [0, 0, .02], ts[1] - [0, 0, .02])                  # 20 mm in front: seen free in the head frame
    rec = _free_space(head, _render([forward, ns, wall]), taken, nb, B.TAKEN_RULE)
    assert rec['status'] == 'FAIL' and rec['seen_free_largest_px'] >= 9


def test_taken_volume_falls_back_to_the_envelope_and_vanishes_when_too_thin():
    T = np.eye(4).tolist()
    assert B.taken_volumes([dict(id='a', pose=T, size_m=[.1, .1, .1])]) == [
        dict(pose=T, size=pytest.approx([.08, .08, .08]), id='a', source='ENVELOPE_NO_MEASURED_BOX')]
    assert B.taken_volumes([dict(id='b', pose=T, size_m=[.1, .1, .1], measured_box=dict(pose=T, size_m=[.1, .1, .015]))]) == []
    with pytest.raises(ValueError, match='BATCH_TAKEN_RULE_UNKNOWN'):
        B.taken_points(np.zeros((1, 3)), [], [], rule='OTHER')
