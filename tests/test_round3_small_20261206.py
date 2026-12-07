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


# -- round 3 6.1: the own-support detach profile switch (report only) --------------------------------

def test_detach_profile_switch_setting_and_rule():
    import json
    from unloading_sim.workbench.single_carton.planner import detach_profile_switch, own_support_transfer_reject
    from unloading_sim.workbench.single_carton.config import issues
    assert detach_profile_switch({}) is None
    on = dict(detach_profile_switch=dict(mode='AFTER_K_OWN_SUPPORT_TRANSFER_LINE_REJECTS', k=3, basis='6.1 report'))
    assert detach_profile_switch(on) == 3
    for bad in (dict(mode='AFTER_K_OWN_SUPPORT_TRANSFER_LINE_REJECTS', k=0, basis='b'), dict(mode='X', k=3, basis='b'),
                dict(mode='AFTER_K_OWN_SUPPORT_TRANSFER_LINE_REJECTS', k=3)):
        with pytest.raises(ValueError):
            detach_profile_switch(dict(detach_profile_switch=bad))
    assert 'detach_profile_switch: REPORT_ONLY_NOT_FOR_A_FIELD_VARIANT' in issues(dict(on, field_variant_basis='field'))
    assert not [e for e in issues(dict(on, offline_configuration=dict(basis='6.1'))) if e.startswith('detach_profile_switch')]
    box = 'obs-carton-0'
    row = lambda other: dict(result='REJECTED', reason='TRANSFER_LINE:' + json.dumps(dict(pair=[box, other], reason='CLEARANCE_INSUFFICIENT')))
    assert own_support_transfer_reject(row('rgbd_resting_support_5_for_obs-carton-0'), box)
    assert not own_support_transfer_reject(row('rgbd_resting_support_5_for_obs-carton-1'), box)    # another carton's support
    assert not own_support_transfer_reject(row('site_layout_layout_part_072'), box)
    assert not own_support_transfer_reject(dict(result='REJECTED', reason='LOADED_ENDPOINT:x'), box)
    assert not own_support_transfer_reject(dict(result='CHOSEN'), box)


# -- round 3 4.2: CPU roles (scheduling only) ---------------------------------------------------------

def test_cpu_affinity_policy_and_assignment():
    import os, subprocess, sys
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton import cpu_roles as C
    from unloading_sim.workbench.single_carton.config import issues
    n = os.cpu_count()
    assert C.policy({}) is None
    good = dict(mode='P_LANES_E_AUDITS', lane_cpus=[0], audit_cpus=[n - 1], keep_free_cpus=[], basis='4.2')
    assert C.policy(dict(cpu_affinity=good))['lane_cpus'] == [0]
    for bad in (dict(good, lane_cpus=[]), dict(good, audit_cpus=[n]), dict(good, basis=''), dict(good, keep_free_cpus=[0]),
                dict(good, mode='X'), dict(good, extra=1)):
        with pytest.raises(ValueError):
            C.policy(dict(cpu_affinity=bad))
    assert any(e.startswith('cpu_affinity') for e in issues(dict(cpu_affinity=dict(good, lane_cpus=[n]))))
    child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(5)'])
    try:
        record = C.assign(C.policy(dict(cpu_affinity=good)), [SimpleNamespace(process=child)], [SimpleNamespace(process=None)])
        assert record['workers'] == [dict(role='lane', pid=child.pid, cpus=[0], threads=record['workers'][0]['threads'])]
        assert os.sched_getaffinity(child.pid) == {0}
    finally:
        child.kill(); child.wait()


# -- round 3 5.2 / 5.3: box recovery options --------------------------------------------------------------

def test_box_recovery_options():
    from unloading_sim.workbench.single_carton import box_recovery_options as BR
    from unloading_sim.workbench.single_carton.config import issues
    assert BR.options({}) is None and BR.options(dict(box_recovery_implementation='PYTHON')) is None
    on = BR.options(dict(box_recovery_early_reject=dict(mode='CLIPPED_MASK_SKIPS_MEASUREMENT', basis='5.2'),
                         box_recovery_implementation='PYTHON_VECTORIZED'))
    assert on == dict(early_reject=dict(mode='CLIPPED_MASK_SKIPS_MEASUREMENT', basis='5.2'), implementation='PYTHON_VECTORIZED')
    for bad in (dict(box_recovery_early_reject=dict(mode='CLIPPED_MASK_SKIPS_MEASUREMENT')),
                dict(box_recovery_early_reject=dict(mode='ALWAYS', basis='b')), dict(box_recovery_implementation='CUDA'),
                dict(box_recovery_implementation='NATIVE')):   # NATIVE_LIBRARY exists since round 4 (2b06d65, its own tests)
        with pytest.raises(ValueError):
            BR.options(bad)
        assert any(e.startswith('box_recovery') for e in issues(bad))


def _synthetic_frame(rng, h=120, w=160):
    from types import SimpleNamespace
    depth = np.full((h, w), 1.5, float)
    for _ in range(6):                                     # nearer blocks and holes: some witnesses, some none
        y, x = rng.integers(0, h - 20), rng.integers(0, w - 20)
        depth[y:y + rng.integers(5, 40), x:x + rng.integers(5, 60)] = rng.choice([0., 1.02, 1.1, 2.5, 3.2])
    k = dict(width=w, height=h, fx=150., fy=150., ppx=w / 2, ppy=h / 2, model='SYNTHETIC_PINHOLE', coeffs=[0.] * 5)
    return SimpleNamespace(depth=(depth / .001).round().astype(np.uint16), depth_scale_m=.001, intrinsics=k, rgb=None, observation_id='s')


def test_inward_bound_vectorized_is_bitwise_identical():
    from unloading_sim.workbench.single_carton import visibility_geometry as V
    rng = np.random.default_rng(20261206)
    seen = set()
    for case_ in range(25):
        frame = _synthetic_frame(rng)
        c = np.array([rng.uniform(-.2, .2), rng.uniform(-.15, .15), rng.uniform(.8, 1.2)])
        n = np.array([rng.normal(scale=.2), rng.normal(scale=.2), -1.]); n /= np.linalg.norm(n)
        u = np.cross(n, [0., 1., 0.]); u /= np.linalg.norm(u); v = np.cross(n, u)
        support = rng.uniform(-.05, .05, size=(int(rng.integers(20, 400)), 2))
        evidence = dict(observed_face=dict(center_m=c.tolist(), normal=n.tolist(), u=u.tolist(), v=v.tolist(),
                                           support_points_uv_m=support.tolist(), size_m=[.1, .1]))
        W = np.eye(4).tolist()
        a = V.inward_bound(frame, W, evidence, search_limit_m=1.5)
        b = V.inward_bound_vectorized(frame, W, evidence, search_limit_m=1.5)
        assert json_copy(a) == json_copy(b) and repr(a) == repr(b), case_
        seen.add(a['bounded'])
    assert seen == {True, False}                           # both outcomes exercised


# -- round 3 5.4: shared-memory transport of the box recovery pool ------------------------------------------

def test_box_recovery_transport_setting_and_shared_block(monkeypatch):
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton import box_recovery_pool as BP
    assert BP.transport({}) == 'PICKLE'
    assert BP.transport(dict(box_recovery_transport=dict(mode='SHARED_MEMORY', basis='5.4'))) == 'SHARED_MEMORY'
    for bad in (dict(mode='SHARED_MEMORY'), dict(mode='PIPE', basis='b'), 'SHARED_MEMORY'):
        with pytest.raises(ValueError):
            BP.transport(dict(box_recovery_transport=bad))
    # The child side reads exactly the parent's bytes (in this process: executor replaced by a direct call).
    rng = np.random.default_rng(5)
    frame = SimpleNamespace(observation_id='o', rgb=rng.integers(0, 255, (24, 32, 3), dtype=np.uint8),
                            depth=rng.integers(0, 3000, (24, 32), dtype=np.uint16), depth_scale_m=.001,
                            intrinsics=dict(width=32, height=24, fx=30., fy=30., ppx=16., ppy=12., model='SYNTHETIC_PINHOLE', coeffs=[0.] * 5))
    masks = [rng.random((24, 32)) > .5 for _ in range(3)]
    seen = {}

    def fake_recover(f, points, W, item, ms, i, geometry, policy, options=None):
        seen[i] = (f.rgb.tobytes() == frame.rgb.tobytes(), f.depth.tobytes() == frame.depth.tobytes(),
                   all(np.array_equal(a, b) for a, b in zip(ms, masks)), points.shape)
        return ('BOX', dict(i=i))
    import unloading_sim.workbench.single_carton.perception as P
    monkeypatch.setattr(P, '_recover_one', fake_recover)
    pool = object.__new__(BP.BoxRecoveryPool); pool.transport = 'SHARED_MEMORY'
    from concurrent.futures import Future

    class Direct:
        def submit(self, fn, *args):
            f = Future(); f.set_result(fn(*args)); return f
    pool.executor = Direct()
    BP._CHILD.update(name=None)
    futures, release = pool.submit_frame(frame, np.eye(4), [dict(), dict(), dict()], masks, [0, 2], None, 'P', None)
    release()
    assert sorted(futures) == [0, 2] and all(v[:3] == (True, True, True) for v in seen.values()) and seen[0][3] == (24, 32, 3)
