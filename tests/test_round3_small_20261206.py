"""Round 3 section 7 (2026-12-06): small items.

- the vertical exit profiles and the outward rise use one near-vertical edge rule;
- offline-only switches: see test_software_gap_round2_20261205.test_deterministic_search_setting_and_field_refusal.
"""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton.planner import SinglePlanner, near_vertical_lift_axis


def _box(tilt_deg, about=(1., 0., 0.)):
    a = np.asarray(about, float); a /= np.linalg.norm(a); t = np.deg2rad(tilt_deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    R = np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [-0.7, 0.05, 0.3]
    h = np.array([.075, .1, .05])
    corners = [list(T[:3, 3] + R @ (np.array([sx, sy, sz]) * h)) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    return dict(pose=T.tolist(), size_m=list(2 * h), corners_m=corners)


def _inline_rule(box):
    """The rule as it was written inside detach_goals before round 3 (bit-for-bit reference)."""
    up = np.array([0., 0., 1.])
    R = np.asarray(box['pose'], float)[:3, :3]; axis = int(np.argmax(abs(R[2])))
    edge = R[:, axis] * np.sign(R[2, axis])
    return edge if edge[2] >= np.cos(np.deg2rad(10)) else up


def test_one_near_vertical_edge_rule_for_vertical_exit_profiles():
    actual = np.eye(4); actual[:3, 3] = [-0.62, 0.05, 0.3]
    candidate = dict(face=dict(normal=[1., 0., 0.]))
    rng = np.random.default_rng(7)
    for tilt in [0., 3., 9.99, 10.01, 25.] + list(rng.uniform(0, 30, 20)):
        about = rng.normal(size=3)
        box = _box(tilt, about)
        assert np.array_equal(near_vertical_lift_axis(box), _inline_rule(box))
        goals = dict(SinglePlanner.detach_goals(actual, box, candidate))
        axis = near_vertical_lift_axis(box)
        for name in ('VERTICAL_CLEARANCE', 'VERTICAL_FULL_HEIGHT'):
            if name in goals:
                step = goals[name][:3, 3] - actual[:3, 3]
                assert np.allclose(np.cross(step, axis), 0., atol=1e-12) and step @ axis > 0


# -- D9 (round 3 4.3 step 2): comparisons to rounding ------------------------------------------------

def test_tolerance_compare_bitwise_rounding_and_mismatch():
    from unloading_sim.workbench.single_carton import tolerance as T
    a = dict(status='OK', knots=[dict(t=0.1, q=[0.5, 1.0], v=[0., .1], a=[.2, 0.])], send_duration_s=12.5, label='X')
    r = T.compare(a, json_copy(a))
    assert r.bitwise and r.within and r.status == 'BITWISE_EQUAL'
    b = json_copy(a); b['knots'][0]['q'][1] = np.nextafter(1.0, 2.0)
    r = T.compare(b, a)
    assert not r.bitwise and r.within and r.where == 'knots[0].q' and r.tolerance_at_worst == T.SENT_RAD
    b['knots'][0]['q'][1] = 1.0 + 2e-12
    assert not T.compare(b, a).within                      # beyond 1e-12 rad
    c = json_copy(a); c['send_duration_s'] += 5e-10; c['knots'][0]['t'] += 5e-10
    r = T.compare(c, a)
    assert r.within and not r.bitwise and r.tolerance_at_worst == T.DURATION_S
    c['send_duration_s'] += 1e-9
    assert not T.compare(c, a).within                      # beyond 1e-9 s
    for change in (lambda d: d.update(label='Y'), lambda d: d.update(extra=1), lambda d: d['knots'].append(d['knots'][0]),
                   lambda d: d.update(status=None)):
        d = json_copy(a); change(d)
        r = T.compare(d, a)
        assert not r.within and r.structural
    assert T.compare(np.array([[1., np.nan]]), np.array([[1., np.nan]])).bitwise
    assert not T.compare(np.array([1., np.nan]), np.array([1., 0.])).within


def json_copy(x):
    import json
    return json.loads(json.dumps(x))


def test_loop_verify_compare_writes_rounding_or_mismatch(tmp_path):
    from types import SimpleNamespace
    import json
    from unloading_sim.workbench.single_carton.planner import loop_verify_compare
    written = {}
    planner = SimpleNamespace(write_evidence=lambda path, value, name: written.__setitem__(path.name, value))
    base = dict(points=[dict(q=[0.1, 0.2], t=0.)], send=3.)
    assert loop_verify_compare(planner, tmp_path, 'approach', base, json_copy(base)).bitwise and not written
    near = json_copy(base); near['points'][0]['q'][0] = np.nextafter(0.1, 1.)
    assert loop_verify_compare(planner, tmp_path, 'approach', near, base).within
    assert list(written) == ['approach-loop-verify-rounding.json']
    far = json_copy(base); far['send'] = 3.1
    with pytest.raises(RuntimeError, match='CANDIDATE_LOOP_MISMATCH:approach'):
        loop_verify_compare(planner, tmp_path, 'approach', far, base)
    assert 'approach-loop-verify-mismatch.json' in written


def test_kernel_verify_counts_rounding_and_refuses_beyond_tolerance(monkeypatch):
    from unloading_sim.workbench.single_carton import native_kernels as K, tolerance as T
    monkeypatch.setenv('ECO65_VERIFY_NATIVE_KERNELS', '1')
    monkeypatch.setattr(K, 'STATS', __import__('collections').Counter()); monkeypatch.setattr(K, 'MISMATCHES', []); monkeypatch.setattr(K, 'ROUNDING', [])
    x = np.array([1.0, 2.0])
    K.verify('k', ('RESULT', np.nextafter(x, 3.)), lambda: x, lambda a, b: T.compare(a, b))
    assert K.STATS['k:rounding'] == 1 and K.STATS['k:mismatch'] == 0
    with pytest.raises(RuntimeError, match='NATIVE_KERNEL_MISMATCH:k'):
        K.verify('k', ('RESULT', x + 1e-9), lambda: x, lambda a, b: T.compare(a, b))
    with pytest.raises(RuntimeError):
        K.verify('k', ('RAISED', 'E:a'), lambda: x, lambda a, b: T.compare(a, b))   # a different decision
    assert K.STATS['k:mismatch'] == 2


# -- round 3 4.3 step 3: numeric library versions in every plan record -------------------------------

from test_single_carton_planner import case  # noqa: E402,F401  (fixture reuse)


def test_every_plan_records_the_numeric_libraries(case):
    import scipy
    from pathlib import Path
    p, obs, box, folder, calls, opts = case
    plan = p.plan_cycle(obs, [box], folder)
    numeric = plan['numeric_libraries']
    assert numeric['numpy'] == np.__version__ and numeric['scipy'] == scipy.__version__
    assert numeric['numpy_openblas'] and 'OpenBLAS' in numeric['numpy_openblas'][0].get('config', '')
    lock = (Path(__file__).resolve().parents[1] / 'configs/workbench/numeric_lock.txt').read_text()
    assert f'numpy=={np.__version__}' in lock and f'scipy=={scipy.__version__}' in lock   # the lock is the installed version
