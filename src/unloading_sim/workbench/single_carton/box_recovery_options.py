"""Box recovery speed-ups with unchanged results (round 3 tasks 5.2 / 5.3, user decision D11 2026-12-06).

Measured on 54 field frames (docs/evidence/20261206_round3/5_2_early_reject): 4.6 detections per frame,
88 recovered, 132 rejected - every rejection HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD, 67 % of the
recovery time. In a rejected detection 56 % of the time is bound_visible_carton (49 % its inward
extrusion search inward_bound), 26 % measured_instance, 18 % observed_surface.

Switches (top level, absent = unchanged):

- ``box_recovery_early_reject: {mode: CLIPPED_MASK_SKIPS_MEASUREMENT, basis}``: a detection whose
  fit mask (its mask minus nested instances, as measured_instance uses) has a pixel within 2 px of
  the image border cannot be measured - _recover_measured raises BOX_ENVELOPE_CLIPPED_BY_IMAGE at that
  test or a GeometryRejected before it - so measured_instance is skipped and the detection goes
  straight to the unchanged fallback: observed_surface, then bound_visible_carton. Applied only when
  observed_surface succeeds (its fields then replace every field the fallback and the later
  consumers read: observed_face, plane_rms_m, plane_inliers, valid_depth_points); otherwise the full
  path runs. The skipped measurement's own evidence is not recorded: the record says EARLY_REJECT
  with this basis (measurement_failure 'EARLY_REJECT_MEASUREMENT_SKIPPED:...').
- ``box_recovery_implementation: PYTHON | PYTHON_VECTORIZED | NATIVE_LIBRARY`` (task 5.3; absent =
  PYTHON): PYTHON_VECTORIZED evaluates inward_bound's patch tests of one inward step for all seeds at
  once (the same float values, the same first witness in the same order: bitwise identical).
  NATIVE_LIBRARY (round 4 task 2.2, user decision D12): PYTHON_VECTORIZED plus the C++ kernels of
  perception_native (libm710_perception.so of the configured install prefix, interface version, self-test
  at the first use in each process and at the pool children's start; refused on any difference): the
  inner RANSAC loop of geometry._visible_planes, bitwise identical. The library identity goes into
  geometry.json (box_recovery_native); boxes and rejected are unchanged.
- ``ECO65_VERIFY_BOX_RECOVERY=1`` (measurement only): recover_boxes also runs the unchanged PYTHON
  path without early reject and compares (D9 carton tolerances: positions and sizes 1e-9 m,
  orientations 1e-9 rad; accept/reject, detection indices and reason labels identical; for a
  rejection the consumer fields observed_face and visibility_bounds within the same tolerances);
  a difference writes the mismatch into STATS and raises BOX_RECOVERY_MISMATCH.
"""
import os
import threading
from collections import Counter

EARLY_MODE = 'CLIPPED_MASK_SKIPS_MEASUREMENT'
IMPLEMENTATIONS = ('PYTHON', 'PYTHON_VECTORIZED', 'NATIVE_LIBRARY')
EARLY_RULE = ('FIT_MASK_WITHIN_2_PX_OF_THE_IMAGE_BORDER: _recover_measured raises BOX_ENVELOPE_CLIPPED_BY_IMAGE at that test '
              'or a GeometryRejected before it; measured_instance skipped, the unchanged observed_surface + '
              'bound_visible_carton fallback decides')
CONSUMER_FIELDS = ('observed_face', 'visibility_bounds')
LOCK = threading.Lock()
STATS = Counter()
MISMATCHES = []


def options(config):
    """The box recovery options of a configuration, or None (all unchanged)."""
    c = config or {}
    early = c.get('box_recovery_early_reject')
    out = {}
    if early is not None:
        if not isinstance(early, dict) or early.get('mode') not in ('OFF', EARLY_MODE) or set(early) - {'mode', 'basis'}:
            raise ValueError('BOX_RECOVERY_EARLY_REJECT_INVALID: {mode: OFF|' + EARLY_MODE + ', basis}')
        if early['mode'] == EARLY_MODE:
            if not str(early.get('basis', '')).strip():
                raise ValueError('BOX_RECOVERY_EARLY_REJECT_BASIS_REQUIRED')
            out['early_reject'] = dict(mode=EARLY_MODE, basis=early['basis'])
    impl = c.get('box_recovery_implementation', 'PYTHON')
    if impl not in IMPLEMENTATIONS:
        raise ValueError('BOX_RECOVERY_IMPLEMENTATION_INVALID: ' + '|'.join(IMPLEMENTATIONS))
    if impl != 'PYTHON':
        out['implementation'] = impl
    return out or None


def native(config):
    """True when box_recovery_implementation is NATIVE_LIBRARY (the library is loaded and self-tested at first use)."""
    return (options(config) or {}).get('implementation') == 'NATIVE_LIBRARY'


def verifying():
    return os.environ.get('ECO65_VERIFY_BOX_RECOVERY') == '1'


def compare(result, reference):
    """(ok, detail) for (boxes, rejected) against the PYTHON reference under the D9 carton tolerances."""
    from .tolerance import compare as tol_compare, BOX_M
    boxes, rejected = result; rboxes, rrejected = reference
    if [b['detection_index'] for b in boxes] != [b['detection_index'] for b in rboxes]:
        return False, dict(what='BOX_SET', got=[b['detection_index'] for b in boxes], reference=[b['detection_index'] for b in rboxes])
    if [(x['detection_index'], x.get('reason')) for x in rejected] != [(x['detection_index'], x.get('reason')) for x in rrejected]:
        return False, dict(what='REJECTED_SET_OR_REASON')
    rounding = []
    for a, b in zip(boxes, rboxes):
        r = tol_compare(a, b, BOX_M, key_tol=None)
        if not r.within:
            return False, dict(what='BOX', detection_index=a['detection_index'], comparison=r.as_dict())
        if not r.bitwise:
            rounding.append(a['detection_index'])
    for a, b in zip(rejected, rrejected):
        ea, eb = a.get('evidence') or {}, b.get('evidence') or {}
        for key in CONSUMER_FIELDS:
            r = tol_compare(ea.get(key), eb.get(key), BOX_M, key_tol=None)
            if not r.within:
                return False, dict(what='REJECTED_CONSUMER_FIELD', detection_index=a['detection_index'], field=key, comparison=r.as_dict())
            if not r.bitwise:
                rounding.append((a['detection_index'], key))
    return True, dict(rounding=rounding)


def record(ok, detail):
    with LOCK:
        STATS['calls'] += 1
        if not ok:
            STATS['mismatch'] += 1
            if len(MISMATCHES) < 20:
                MISMATCHES.append(detail)
        elif detail.get('rounding'):
            STATS['rounding'] += 1


def verification():
    with LOCK:
        return dict(enabled=verifying(), counts=dict(STATS), mismatches=list(MISMATCHES))
