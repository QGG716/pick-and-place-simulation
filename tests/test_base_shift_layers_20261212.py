"""User 2026-12-12 "在底座沿 -X 移0.15m处，尝试两件事，一是顶层3箱和第二层的2箱，正吸能否成功，二是最底层的3箱，其尺寸和第二层的2箱
一致，只是其长边沿着x轴，试试这3箱的顶吸和正吸能否成功": a carton that box recovery bound to its top (the bottom layer once the
second layer is gone) is bound back to its measured front for the front grip (top_grip.rebind_to_front_face), offline only.
Literal geometry; no feasibility claim."""
from pathlib import Path
import subprocess
import sys

import numpy as np

from test_stack_closer_top_grip_20261211 import (CENTRE, R_FRONT, front_box, native_binding_ok, search, top_samples, tool,
                                                  topology, world_bounds)
from unloading_sim.workbench.single_carton import top_grip as TG
from unloading_sim.workbench.single_carton.geometry import contact_candidates

ROOT = Path(__file__).resolve().parents[1]
FRONT_X = CENTRE[0]+.062          # the measured front plane (front_box: depth 0.124 m)


def top_bound_box():
    """A carton as box recovery binds it when its top is the larger seen face: local Z = up, local X = the front normal
    (+base X), observed plane models [top, front] (made here by the top rebinding of the test's front-bound carton)."""
    box = front_box(); pts, valid = top_samples(box)
    out, _ = TG.rebind_to_top_face(box, pts, valid, np.ones(valid.shape, bool))
    top = out['faces'][0]
    return dict(out, observed_plane_models=[dict(center_m=top['center_m'], normal=top['normal']),
                                            dict(center_m=[FRONT_X, CENTRE[1], CENTRE[2]], normal=[1., 0., 0.])])


def front_samples(box, n=60):
    M = np.asarray(box['measured_box']['pose']); h = np.asarray(box['measured_box']['size_m'])/2
    ys = np.linspace(-h[1]+.001, h[1]-.001, n); zs = np.linspace(-h[2]+.001, h[2]-.001, n)
    pts = np.array([[FRONT_X, M[1, 3]+y, M[2, 3]+z] for y in ys for z in zs])
    pts = np.vstack([pts, [FRONT_X+.05, M[1, 3], M[2, 3]]])                     # one return in front of the carton
    return pts.reshape(1, -1, 3), np.ones((1, len(pts)), bool)


def test_top_bound_carton_is_bound_to_its_front_with_the_gripped_face_rule():
    box = top_bound_box(); pts, valid = front_samples(box)
    out, rec = TG.rebind_to_front_face(box, pts, valid, np.ones(valid.shape, bool))
    assert out is not None and rec['front_samples'] == 60*60 and rec['rule'] == 'MEASURED_CARTON_REBOUND_TO_ITS_MEASURED_FRONT_FACE'
    # The same permutation twice is the identity: back to the front binding (local X up, Y = -base Y, Z = +base X).
    assert np.allclose(np.asarray(out['pose'])[:3, :3], R_FRONT, atol=1e-12) and native_binding_ok(out)
    f = out['faces'][0]
    assert f['face'] == 'measured_front_rebound' and np.allclose(f['normal'], [1, 0, 0]) and np.isclose(f['center_m'][0], FRONT_X)
    assert out['observed_faces'] == ['measured_front_rebound', 'top_face_not_gripped']
    # Front of the measured box = the measured front plane; front of the envelope = plane + 3 mm (was 4 mm); the top
    # bound by the top rebinding (plane + 3 mm) and the other sides are unchanged.
    lo0, hi0 = world_bounds(box['corners_m']); lo1, hi1 = world_bounds(out['corners_m'])
    assert np.isclose(hi0[0], FRONT_X+.004) and np.isclose(hi1[0], FRONT_X+.003)
    assert np.allclose(lo1, lo0) and np.allclose(hi1[1:], hi0[1:])
    assert np.isclose(world_bounds(out['measured_box']['corners_m'])[1][0], FRONT_X)
    edge = next(i for i in out['uncertainty']['intervals'] if (i['axis'], i['side']) == (2, 1))
    assert edge['method'] == 'GRIPPED_FRONT_FACE_PLANE_BOUND'
    assert out['uncertainty']['frame'] == 'MEASURED_BOX_REBOUND_TO_FRONT'
    q = out['quality']['front_grip_rebinding']
    assert np.isclose(q['envelope_front_above_face_m'], .003) and np.isclose(q['previous_envelope_front_above_face_m'], .004)
    # The carton type's per-axis fields are back in the front frame.
    assert out['uncertainty']['thickness_check']['size_index_per_axis'] == [1, 0, 2]
    # A front-bound carton gets front grips again; the top-bound one is refused by the front grip.
    assert contact_candidates(out, tool(), topology(), search(top=False))


def test_front_rebinding_refuses_a_front_bound_carton_and_a_missing_front():
    box = front_box(); pts, valid = front_samples(top_bound_box())
    assert TG.rebind_to_front_face(box, pts, valid, np.ones(valid.shape, bool))[1]['reason'] == 'NO_MEASURED_FRONT_PLANE'
    side = dict(top_bound_box(), observed_plane_models=top_bound_box()['observed_plane_models'][:1])
    assert TG.rebind_to_front_face(side, pts, valid, np.ones(valid.shape, bool))[1]['reason'] == 'NO_MEASURED_FRONT_PLANE'
    few = np.zeros(valid.shape, bool); few[0, :50] = True
    assert TG.rebind_to_front_face(top_bound_box(), pts, valid, few)[1]['reason'] == 'TOO_FEW_FRONT_SAMPLES'


def test_top_rebinding_record_is_unchanged_by_the_refactor():
    box = front_box(); pts, valid = top_samples(box)
    out, rec = TG.rebind_to_top_face(box, pts, valid, np.ones(valid.shape, bool))
    assert list(rec) == ['box_id', 'rule', 'permutation', 'top_samples', 'face_size_m', 'samples_above_face_median_m',
                         'top_moved_to_the_plane_m', 'envelope_top_above_face_m', 'previous_envelope_top_above_face_m']
    assert out['faces'][0]['face'] == 'measured_top_rebound' and out['observed_faces'][1] == 'front_face_not_gripped'
    assert 'rebound_to_top' in out['uncertainty']['thickness_check']


def test_replay_tool_offers_the_front_grip():
    text = subprocess.run([sys.executable, str(ROOT/'tools/replay_single_carton_record.py'), '--help'], capture_output=True,
                          text=True, cwd=ROOT, env=dict(__import__('os').environ, PYTHONPATH=str(ROOT/'src'))).stdout
    assert '--front-grip' in text and '--top-grip' in text


def test_bottom_frame_script_is_offline_and_records_its_premises():
    text = (ROOT/'docs/evidence/20261212_base_shift_layers/make_bottom_frame.py').read_text()
    assert 'OFFLINE_SYNTHETIC_FRAME_BOTTOM_LAYER_AFTER_THE_SECOND_LAYER_IS_TAKEN' in text and 'not_modelled' in text
