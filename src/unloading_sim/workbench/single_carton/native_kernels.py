"""Planning kernels in C++ for the PYTHON planning flow (task 2026-12-03 step 5e,
planning-2s step 3; user decision 2026-12-05 "这两条都做").

``libm710_kernels.so`` from the configured native install prefix, through
ctypes (the interpreter lock is released during a call). Each kernel is the
header the in-process candidate loop includes, so both flows share one
implementation (the rule of user decision C, 2026-11-23). Every kernel has its
own switch, absent = the Python implementation; a missing or mismatched
library fails closed. With ``ECO65_VERIFY_NATIVE_KERNELS=1`` every native call
also runs the Python reference and compares (verify()): a different decision
(or, for the bitwise kernels, any different bit) raises
NATIVE_KERNEL_MISMATCH, and the counts go to the replay report
(verification()); a 0a replay of the saved records with it set is the
comparison on saved records.

Kernels:
- ``payload_layout_implementation=NATIVE_LIBRARY``: payload_clearance.check
  (src/payload_clearance.h).
- ``topp_implementation=NATIVE_LIBRARY``: the time-optimal parametrisation
  core of loaded_merge._topp and lin_retiming.retime (src/topp.h), bitwise
  identical to the Python loops.
- ``reach_over_implementation=NATIVE_LIBRARY``: posture.reach_over_violation
  (src/reach_over.h), values to rounding.
- ``tcp_fk_implementation=NATIVE_LIBRARY`` (round 2 section 4 step 1, user decision D8
  2026-12-05): the task TCP forward kinematics of the LIN retime (CoordinateModel.tcp for
  every waypoint and knot, src/tcp_fk.h), bitwise identical; interface version 4; a
  self-test (tcp_self_test, 4096 states) runs at planner start and fails closed.

Round 3 decision D9 (2026-12-06 "按'到舍入相同'"): the verification and the start-up self-tests
compare to rounding (tolerance.py: sent points / joints 1e-12 rad, times 1e-9 s); a last-bit
difference is recorded (STATS '<kernel>:rounding', ROUNDING, SELF_TEST_RESULTS), only a
difference beyond the tolerance or a different decision is a mismatch / refuses the start.
"""
import ctypes
import json
import hashlib
import os
import threading
from collections import Counter

import numpy as np

from .native_prepare import library_path as _prepare_path
from . import tolerance as _tol

ABI_VERSION = 3
LOCK = threading.Lock()
LIBRARY = {}
STATS = Counter()
MISMATCHES = []
SWITCHES = ('payload_layout_implementation', 'topp_implementation', 'reach_over_implementation', 'tcp_fk_implementation')
# Interface version a switch needs beyond ABI_VERSION (additive versions).
SWITCH_ABI = {'tcp_fk_implementation': 4}
SELF_TESTS = {}
# D9: every self-test's comparison (BITWISE_EQUAL / WITHIN_TOLERANCE with the largest difference).
SELF_TEST_RESULTS = {}
ROUNDING = []


def implementation(site, name):
    value = (site or {}).get(name, 'PYTHON')
    if value not in ('PYTHON', 'NATIVE_LIBRARY'):
        raise ValueError(name.upper() + '_INVALID: PYTHON|NATIVE_LIBRARY')
    return value


def validate(site):
    errors = []
    for name in SWITCHES:
        try:
            implementation(site, name)
        except ValueError as e:
            errors.append(str(e))
    return errors


def library_path():
    return _prepare_path().with_name('libm710_kernels.so')


def load():
    """The loaded library and its identity (path, SHA-256); raises if unavailable."""
    path = library_path()
    with LOCK:
        cached = LIBRARY.get(str(path))
        if cached is not None:
            return cached
        if not path.is_file():
            raise RuntimeError(f'NATIVE_KERNELS_LIBRARY_MISSING:{path}')
        lib = ctypes.CDLL(str(path))
        lib.m710_kernels_abi_version.restype = ctypes.c_int
        # Additive interface: a version adds functions, never changes one (a changed
        # signature gets a new name), so a newer library serves an older caller.
        if lib.m710_kernels_abi_version() < ABI_VERSION:
            raise RuntimeError(f'NATIVE_KERNELS_LIBRARY_ABI_MISMATCH: library {lib.m710_kernels_abi_version()} < required {ABI_VERSION}')
        d = ctypes.POINTER(ctypes.c_double)
        lib.m710_payload_layout_check.restype = ctypes.c_int
        lib.m710_payload_layout_check.argtypes = [d, ctypes.c_size_t, d, d, ctypes.c_size_t, ctypes.c_double, ctypes.c_double,
                                                  d, ctypes.POINTER(ctypes.c_long)]
        lib.m710_topp.restype = ctypes.c_int
        lib.m710_topp.argtypes = [d, ctypes.c_size_t, ctypes.c_size_t, d, d, d, d, d, d, d, d]
        lib.m710_reach_over.restype = ctypes.c_int
        lib.m710_reach_over.argtypes = [d, d, d, d, ctypes.c_size_t, ctypes.c_double, ctypes.POINTER(ctypes.c_long), d]
        if lib.m710_kernels_abi_version() >= 4:
            lib.m710_tcp_poses.restype = ctypes.c_int
            lib.m710_tcp_poses.argtypes = [d, ctypes.c_size_t, d, ctypes.POINTER(ctypes.c_long), d, ctypes.POINTER(ctypes.c_int),
                                           ctypes.POINTER(ctypes.c_int), d, d, d, ctypes.c_size_t, d]
        if lib.m710_kernels_abi_version() >= 5:
            lib.m710_lin_retime.restype = ctypes.c_int
            lib.m710_lin_retime.argtypes = [d, ctypes.c_size_t, d, ctypes.POINTER(ctypes.c_long), d, ctypes.POINTER(ctypes.c_int),
                                            ctypes.POINTER(ctypes.c_int), d, d, d, ctypes.c_size_t, d, d, d, ctypes.c_double,
                                            ctypes.c_size_t, ctypes.c_size_t, d, d, d, d, d, ctypes.c_char_p, ctypes.c_size_t]
        if lib.m710_kernels_abi_version() >= 6:
            lib.m710_lane_json.restype = ctypes.c_void_p
            lib.m710_lane_json.argtypes = [ctypes.c_char_p]
            lib.m710_lane_free.restype = None
            lib.m710_lane_free.argtypes = [ctypes.c_void_p]
        identity = dict(name='m710_kernels', abi_version=lib.m710_kernels_abi_version(), caller_abi_version=ABI_VERSION, path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
        LIBRARY[str(path)] = cached = (lib, identity)
        return cached


def install_prefix():
    """The native install prefix the libraries and the worker come from (worker.sh rule)."""
    return _prepare_path().parents[1]


def needed_libraries(site):
    """The C++ libraries the configuration switches on: [(name, switches)]."""
    out = []
    if (site or {}).get('prepare_implementation', 'PYTHON') == 'NATIVE_LIBRARY':
        out.append(('m710_prepare', ['prepare_implementation']))
    kernels = [k for k in SWITCHES if implementation(site, k) == 'NATIVE_LIBRARY']
    if kernels:
        out.append(('m710_kernels', kernels))
    return out


def startup_check(site):
    """Round 2 (task 2026-12-05 section 2.6): every library a switch needs is loaded and its
    interface version checked when the entry starts (the planner is built), not at the first
    plan. Returns the identities [{name, path, sha256, abi_version, switches, prefix}];
    raises NATIVE_LIBRARY_STARTUP_CHECK_FAILED naming the prefix and the path otherwise."""
    from . import native_prepare
    out = []
    for name, switches in needed_libraries(site):
        module = native_prepare if name == 'm710_prepare' else None
        path = native_prepare.library_path() if module is not None else library_path()
        try:
            _, identity = (module.load() if module is not None else load())
            need = max([SWITCH_ABI.get(k, 0) for k in switches] or [0])
            if module is None and identity['abi_version'] < need:
                raise RuntimeError(f'NATIVE_KERNELS_LIBRARY_ABI_MISMATCH: library {identity["abi_version"]} < required {need} '
                                   f'for {",".join(k for k in switches if SWITCH_ABI.get(k, 0) > identity["abi_version"])}')
        except Exception as e:
            raise RuntimeError(f'NATIVE_LIBRARY_STARTUP_CHECK_FAILED: {name} ({",".join(switches)}): {e}; '
                               f'prefix={install_prefix()} (M710_MOVEIT_INSTALL_PREFIX); path={path}') from e
        out.append(dict(identity, switches=list(switches), prefix=str(install_prefix())))
    return out


def _ptr(a):
    return a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))


def payload_layout_check(poses, size, layout, threshold, step):
    """(best distance or inf, box index or -1, state index or -1, checked count, library identity)."""
    lib, identity = load()
    P = np.ascontiguousarray(np.asarray(poses, float).reshape(-1, 16))
    B = np.ascontiguousarray(np.asarray([b['corners'] for b in layout], float).reshape(-1, 24))
    S = np.ascontiguousarray(np.asarray(size, float).reshape(3))
    best = ctypes.c_double(); index = (ctypes.c_long * 3)()
    if lib.m710_payload_layout_check(_ptr(P), len(P), _ptr(S), _ptr(B) if len(B) else None, len(B), float(threshold), float(step),
                                     ctypes.byref(best), index):
        raise RuntimeError('NATIVE_PAYLOAD_LAYOUT_CHECK_FAILED')
    return best.value, index[0], index[1], index[2], identity


TOPP_STATUS = {0: 'OK', 2: 'UNBOUNDED_SPEED', 3: 'STALLED'}


def topp(s, Q1, Q2, vmax, amax, xcap):
    """(status 'OK' | 'UNBOUNDED_SPEED' | 'STALLED', t, x, u): loaded_merge._topp in C++ (u[-1] = 0)."""
    lib, _ = load()
    S = np.ascontiguousarray(np.asarray(s, float)); n1 = len(S)
    A = np.ascontiguousarray(np.asarray(Q1, float).reshape(n1, -1)); m = A.shape[1]
    B = np.ascontiguousarray(np.asarray(Q2, float).reshape(n1, m))
    V = np.ascontiguousarray(np.asarray(vmax, float).reshape(m)); W = np.ascontiguousarray(np.asarray(amax, float).reshape(m))
    X = np.ascontiguousarray(np.broadcast_to(np.asarray(xcap, float), (n1,)))
    t, x, u = np.empty(n1), np.empty(n1), np.empty(n1)
    status = lib.m710_topp(_ptr(S), n1, m, _ptr(A), _ptr(B), _ptr(V), _ptr(W), _ptr(X), _ptr(t), _ptr(x), _ptr(u))
    if status not in TOPP_STATUS:
        raise RuntimeError('NATIVE_TOPP_FAILED')
    return TOPP_STATUS[status], t, x, u


def reach_over(policy, states, min_radius):
    """(first state index above 90 deg or -1, its angle deg, max angle deg, its wrist radius m): posture.reach_over_violation in C++."""
    lib, _ = load()
    chain = policy['chain']
    if len(chain) != 6:
        raise RuntimeError('NATIVE_REACH_OVER_CHAIN_NOT_SIX_JOINTS')
    base = np.ascontiguousarray(np.asarray(policy['base'], float).reshape(16))
    origins = np.ascontiguousarray(np.asarray([j['origin'] for j in chain], float).reshape(96))
    axes = np.ascontiguousarray(np.asarray([j['axis'] for j in chain], float).reshape(18))
    Q = np.ascontiguousarray(np.asarray(states, float).reshape(-1, 6))
    index = (ctypes.c_long * 1)(); values = np.empty(3)
    if lib.m710_reach_over(_ptr(base), _ptr(origins), _ptr(axes), _ptr(Q), len(Q), float(min_radius), index, _ptr(values)):
        raise RuntimeError('NATIVE_REACH_OVER_FAILED')
    return int(index[0]), float(values[0]), float(values[1]), float(values[2])


def _tcp_chain(model):
    """The source URDF chain of ``model`` as C arrays (axis normalised as robot._axis_angle_transform)."""
    robot = model.robot
    index = {name: k for k, name in enumerate(robot.active_joint_names)}
    origins, qi, axes, types, link6 = [], [], [], [], []
    for joint in robot.joints:
        origins.append(np.asarray(joint.origin, float).reshape(16))
        active = joint.name in index
        qi.append(index[joint.name] if active else -1)
        axis = np.asarray(joint.axis if joint.axis is not None else (0., 0., 1.), dtype=float)
        if active:
            norm = float(np.linalg.norm(axis))
            if norm < 1e-12:
                raise ValueError('joint axis must be non-zero')
            axis = axis / norm
        axes.append(axis.reshape(3))
        types.append(0 if not active else (2 if joint.joint_type == 'prismatic' else 1))
        link6.append(1 if joint.child == 'link_6' else 0)
    if not any(link6):
        raise ValueError('LINK_6_NOT_ON_CHAIN')
    c = np.ascontiguousarray
    return dict(base=c(np.asarray(robot.base_transform, float).reshape(16)), origins=c(np.asarray(origins).reshape(-1)),
                q_index=(ctypes.c_long * len(qi))(*qi), axes=c(np.asarray(axes).reshape(-1)), types=(ctypes.c_int * len(types))(*types),
                link6=(ctypes.c_int * len(link6))(*link6), count=len(qi),
                world=c(np.asarray(getattr(model, 'world_from_base', np.eye(4)), float).reshape(16)),
                tool=c(np.asarray(model.tool.matrix, float).reshape(16)), limits=np.asarray(robot.joint_limits, float))


def _tcp_native(chain, Q):
    lib, identity = load()
    if identity['abi_version'] < 4:
        raise RuntimeError(f'NATIVE_KERNELS_LIBRARY_ABI_MISMATCH: library {identity["abi_version"]} < required 4 for tcp_fk_implementation')
    Q = np.ascontiguousarray(np.asarray(Q, float).reshape(-1, 6)); out = np.empty((len(Q), 16))
    if lib.m710_tcp_poses(_ptr(chain['base']), chain['count'], _ptr(chain['origins']), chain['q_index'], _ptr(chain['axes']),
                          chain['types'], chain['link6'], _ptr(chain['world']), _ptr(chain['tool']), _ptr(Q), len(Q), _ptr(out)):
        raise RuntimeError('NATIVE_TCP_POSES_FAILED')
    return out.reshape(-1, 4, 4)


def lin_retime(model, waypoints, velocity, acceleration, cartesian, fraction=.95, grid_points=None):
    """lin_retiming.retime(..., implementation='NATIVE_LIBRARY') in C++ (lin_retime.h, the in-process
    candidate lane's implementation; interface 5). Returns ('OK', points, info) as retime's
    (points, info) fields, or (reason, None, None) with reason a LIN_RETIME_... string,
    'RETIME_DELEGATED_TO_PYTHON' or 'ERROR:...'. Used to check the C++ port bitwise."""
    lib, identity = load()
    if identity['abi_version'] < 5:
        raise RuntimeError(f'NATIVE_KERNELS_LIBRARY_ABI_MISMATCH: library {identity["abi_version"]} < required 5 for lin_retime')
    chain = _tcp_chain(model)
    W = np.ascontiguousarray(np.asarray(waypoints, float).reshape(-1, 6))
    V = np.ascontiguousarray(np.asarray(velocity, float).reshape(6)); A = np.ascontiguousarray(np.asarray(acceleration, float).reshape(6))
    C = np.ascontiguousarray([float(cartesian['velocity_m_s']), float(cartesian['acceleration_m_s2']), float(cartesian['rotation_rad_s'])])
    cap = 4001
    t = np.empty(cap); q = np.empty((cap, 6)); v = np.empty((cap, 6)); a = np.empty((cap, 6)); scalars = np.empty(5)
    error = ctypes.create_string_buffer(512)
    status = lib.m710_lin_retime(_ptr(chain['base']), chain['count'], _ptr(chain['origins']), chain['q_index'], _ptr(chain['axes']),
                                 chain['types'], chain['link6'], _ptr(chain['world']), _ptr(chain['tool']), _ptr(W), len(W), _ptr(V),
                                 _ptr(A), _ptr(C), float(fraction), int(grid_points or 0), cap, _ptr(t), _ptr(q), _ptr(v), _ptr(a),
                                 _ptr(scalars), error, len(error))
    if status:
        raise RuntimeError(f'NATIVE_LIN_RETIME_FAILED:{status}')
    reason = error.value.decode()
    if reason:
        return reason, None, None
    k = int(scalars[1])
    points = [dict(t=float(t[i]), q=q[i].tolist(), v=v[i].tolist(), a=a[i].tolist()) for i in range(k)]
    info = dict(method='PATH_TOPP_CUBIC_SPLINE_IN_TCP_DISTANCE', grid_points=int(scalars[0]), knots=k,
                duration_s=float(scalars[2]), path_length_m=float(scalars[3]), joint_limit_fraction=fraction,
                cartesian_limits=dict(cartesian), knot_max_line_deviation_m=float(scalars[4]))
    return 'OK', points, info


def lane_chain(model):
    """The CoordinateModel.tcp chain as JSON lists (lane_capi.cpp / sc_lane.h)."""
    chain = _tcp_chain(model)
    return dict(base=chain['base'].tolist(), origins=chain['origins'].tolist(), q_index=list(chain['q_index']),
                axes=chain['axes'].tolist(), types=list(chain['types']), link6=list(chain['link6']),
                world=chain['world'].tolist(), tool=chain['tool'].tolist())


def lane_posture(policy):
    """posture._batch_transforms' chain (base, 6 origins, 6 axes as given) as JSON lists, or None."""
    if policy is None:
        return None
    chain = policy['chain']
    if len(chain) != 6:
        raise RuntimeError('LANE_POSTURE_CHAIN_NOT_SIX_JOINTS')
    return dict(base=np.asarray(policy['base'], float).reshape(16).tolist(),
                origins=np.asarray([j['origin'] for j in chain], float).reshape(96).tolist(),
                axes=np.asarray([j['axis'] for j in chain], float).reshape(18).tolist())


def lane_json(payload):
    """lane_capi.cpp m710_lane_json (interface 6): the in-process lane's numeric parts with the Python
    reference's floating-point rules (loaded_merge.h). Returns the reply dict."""
    lib, identity = load()
    if identity['abi_version'] < 6:
        raise RuntimeError(f'NATIVE_KERNELS_LIBRARY_ABI_MISMATCH: library {identity["abi_version"]} < required 6 for lane_json')
    ptr = lib.m710_lane_json(json.dumps(payload, allow_nan=False).encode())
    if not ptr:
        raise RuntimeError('NATIVE_LANE_JSON_FAILED')
    try:
        return json.loads(ctypes.string_at(ptr).decode())
    finally:
        lib.m710_lane_free(ptr)


def _bits_equal(a, b):
    a = np.asarray(a, float); b = np.asarray(b, float)
    return a.shape == b.shape and np.array_equal(a.view(np.uint64), b.view(np.uint64))


def lane_self_test(model, config, parts):
    """Start-up self-test of the in-process lane's numeric C++ (candidate_loop_implementation, round 2
    section 4 step 1): fixed synthetic paths retimed by lin_retime.h (SEGMENT) and the blended detach +
    transfer and at-rest join of loaded_merge.h (DETACH_TRANSFER), each compared bitwise with the
    Python reference. The C++ follows numpy/scipy/OpenBLAS rounding as measured on the field PC; any
    difference (another machine, library or numpy version) refuses the start. Returns the counts."""
    from .lin_retiming import retime, RetimingUnavailable
    lib, identity = load()
    need = 6 if 'DETACH_TRANSFER' in parts else 5
    if identity['abi_version'] < need:
        raise RuntimeError(f'NATIVE_KERNELS_LIBRARY_ABI_MISMATCH: library {identity["abi_version"]} < required {need} for candidate_loop_implementation')
    vmax = np.full(6, .1); amax = np.full(6, .2); cart = dict(velocity_m_s=.1, acceleration_m_s2=.2, rotation_rad_s=.3)
    rng = np.random.default_rng(20261206)
    limits = np.asarray(model.robot.joint_limits, float)
    checked = dict(lin_retime=0, loaded_merge=0)
    for k in range(4):
        n = 40 + 60 * k
        w = rng.uniform(limits[:, 0] * .4, limits[:, 1] * .4) + rng.normal(scale=1.5e-3, size=(n, 6)).cumsum(axis=0)
        try:
            ref = ('OK',) + tuple(retime(w, model.tcp, vmax, amax, cart, fraction=.95, implementation='NATIVE_LIBRARY'))
        except RetimingUnavailable as e:
            ref = (str(e), None, None)
        got = lin_retime(model, w, vmax, amax, cart, .95)
        result = _tol.compare(tuple(got), tuple(ref))   # status string, knots (t/q/v/a), info: D9 tolerances
        _self_test_record(f'lane:lin_retime:{k}', result)
        if not result.within:
            raise RuntimeError(f'NATIVE_LANE_SELF_TEST_FAILED: lin_retime path {k}: {result.as_dict()}')
        checked['lin_retime'] += 1
    if 'DETACH_TRANSFER' in parts:
        from . import loaded_merge as lm
        from . import posture
        policy = posture.bind(config, model)
        tcp = model.tcp
        W = np.asarray(getattr(model, 'world_from_base', np.eye(4)), float); tool = np.asarray(model.tool.matrix, float)

        def tcp_many(Q):
            frames = posture._batch_transforms(policy, np.asarray(Q, float)).get('link_6')
            return np.array([tcp(q) for q in Q]) if frames is None else W[None] @ frames @ tool[None]
        q0 = np.array([.4, .3, -1.6, .1, 1.4, -.2])
        cases = [(q0, np.array([0., .004, -.003, 0., .002, 0.]), np.array([.9, .2, -.1, 0., .1, .3]), .02),
                 (q0 + .05, np.array([.001, .003, -.004, .001, .001, .001]), np.array([-.7, .1, .2, .1, -.1, .2]), .01)]
        for q_start, dq, jump, back in cases:
            wp = [list(map(float, q_start + i * dq)) for i in range(60)]
            qR = list(map(float, np.asarray(wp[-1]) + jump))
            payload = dict(chain=lane_chain(model), posture=lane_posture(policy), waypoints=wp, q_release=qR, back_m=back, straight_min_m=.05,
                           step=float(lm.SAMPLE_STEP_RAD), velocity=vmax.tolist(), acceleration=amax.tolist(), cartesian=cart, fraction=.95)
            try:
                path = lm.blended_path(wp, tcp, qR, back, .05)
                knots, info = lm.retime(path, tcp, vmax, amax, cart, .95, tcp_many=tcp_many, implementation='NATIVE_LIBRARY')
                ref = ('OK', path, knots)
            except lm.MergeUnavailable as e:
                ref = (str(e), None, None)
            got = lane_json(dict(payload, op='retime_blended'))
            status = got['status'] if got['status'] != 'UNAVAILABLE' else got['reason']
            if ref[0] != status:
                raise RuntimeError(f'NATIVE_LANE_SELF_TEST_FAILED: loaded_merge blended back {back}: status {status} != {ref[0]}')
            if ref[0] == 'OK':
                result = _tol.compare(dict(samples=got['path']['samples'], knots=[{x: p[x] for x in ('t', 'q', 'v', 'a')} for p in got['knots']]),
                                      dict(samples=ref[1]['samples'], knots=[{x: p[x] for x in ('t', 'q', 'v', 'a')} for p in ref[2]]))
                _self_test_record(f'lane:loaded_merge_blended:{back}', result)
                if not result.within:
                    raise RuntimeError(f'NATIVE_LANE_SELF_TEST_FAILED: loaded_merge blended back {back}: {result.as_dict()}')
            knots, _ = lm.joined_at_rest(wp, tcp, qR, vmax, amax, cart, .95, tcp_many=tcp_many, implementation='NATIVE_LIBRARY')
            got = lane_json(dict(payload, op='joined_at_rest'))
            if got['status'] != 'OK':
                raise RuntimeError('NATIVE_LANE_SELF_TEST_FAILED: loaded_merge joined_at_rest status ' + str(got['status']))
            result = _tol.compare([{x: p[x] for x in ('t', 'q', 'v', 'a')} for p in got['knots']], [{x: p[x] for x in ('t', 'q', 'v', 'a')} for p in knots])
            _self_test_record(f'lane:loaded_merge_joined_at_rest:{back}', result)
            if not result.within:
                raise RuntimeError(f'NATIVE_LANE_SELF_TEST_FAILED: loaded_merge joined_at_rest: {result.as_dict()}')
            checked['loaded_merge'] += 1
    return checked


SELF_TEST_STATES = 4096
SELF_TEST_PER_CALL = 64


def tcp_self_test(model):
    """The bitwise self-test of the C++ TCP kinematics for ``model`` (once per model; the planner
    runs it at start-up when tcp_fk_implementation is NATIVE_LIBRARY): 4096 fixed states in the
    joint limits against holding_capacity.tcp_batch (bitwise equal to CoordinateModel.tcp, its
    directed test) and the first 64 also against CoordinateModel.tcp itself. Any differing bit
    raises NATIVE_KERNEL_SELF_TEST_FAILED. Returns the cached chain."""
    from .holding_capacity import tcp_batch
    key = id(model)
    with LOCK:
        entry = SELF_TESTS.get(key)
    if entry is not None and entry[0] is model:
        return entry[1]
    chain = _tcp_chain(model)
    lo, hi = chain['limits'][:, 0], chain['limits'][:, 1]
    probe = np.random.default_rng(20261205).uniform(lo, hi, size=(SELF_TEST_STATES, 6))
    native = _tcp_native(chain, probe)
    references = (tcp_batch(model, probe), np.asarray([model.tcp(q) for q in probe[:SELF_TEST_PER_CALL]]))
    for reference, label in zip(references, ('tcp_batch', 'CoordinateModel.tcp')):
        mine = native[:len(reference)]
        result = _tol.compare(mine, reference, _tol.SENT_RAD, key_tol=None)   # D9: poses to 1e-12
        _self_test_record(f'tcp_fk:{label}', result, states=len(reference))
        if not result.within:
            bad = int(np.sum(mine != reference)) if mine.shape == reference.shape else -1
            raise RuntimeError(f'NATIVE_KERNEL_SELF_TEST_FAILED: tcp_fk differs from {label} beyond 1e-12 in {bad} values of {len(reference)} '
                               f'states, {result.as_dict()} (library {load()[1]["path"]})')
    with LOCK:
        SELF_TESTS[key] = (model, chain)
        STATS['tcp_fk:self_test_pass'] += 1
    return chain


def tcp_poses(model, qs):
    """``model.tcp(q)`` for every row of ``qs`` in C++ (tcp_fk_implementation NATIVE_LIBRARY):
    the same finiteness and official-limit checks as holding_capacity.tcp_batch, bitwise
    identical poses. tcp_self_test runs before the first use per model (fails closed). A model without a parsed chain (test
    doubles) is evaluated per state."""
    robot = getattr(model, 'robot', None)
    if robot is None or not hasattr(robot, 'joints') or getattr(robot, 'validation_kernel', None) is not None:
        return np.asarray([model.tcp(q) for q in qs])
    qs = np.asarray(qs, dtype=float)
    if qs.ndim != 2 or qs.shape[1] != 6 or not np.isfinite(qs).all():
        raise ValueError('q_rad must be finite 6-vectors')
    chain = tcp_self_test(model); limits = chain['limits']
    if not (np.all(qs >= limits[:, 0] - 1e-9) and np.all(qs <= limits[:, 1] + 1e-9)):
        raise ValueError("Measured or replay joints exceed official URDF limits")
    out = _tcp_native(chain, qs)
    verify('tcp_fk', ('RESULT', out), lambda: np.asarray([model.tcp(q) for q in qs]),
           lambda a, b: _tol.compare(a, b, _tol.SENT_RAD, key_tol=None))
    return out


def verifying():
    return os.environ.get('ECO65_VERIFY_NATIVE_KERNELS') == '1'


def verify(name, native, reference, same, detail=None):
    """Under ECO65_VERIFY_NATIVE_KERNELS=1: run ``reference()`` and compare with
    ``native`` by ``same(native, reference_result)``; a difference raises.
    Exceptions are results: both must raise the same message, or neither."""
    if not verifying():
        return
    try:
        ref = ('RESULT', reference())
    except Exception as error:   # the reference's own rejection is a result too
        ref = ('RAISED', type(error).__name__ + ':' + str(error))
    compared = same(native[1], ref[1]) if native[0] == ref[0] == 'RESULT' else (native[1] == ref[1] if native[0] == ref[0] else False)
    # D9: ``same`` may return a tolerance.Result (to rounding) or a bool (decisions, exact).
    rounding = isinstance(compared, _tol.Result) and compared.within and not compared.bitwise
    ok = compared.within if isinstance(compared, _tol.Result) else bool(compared)
    with LOCK:
        STATS[name + ':calls'] += 1
        if rounding:
            STATS[name + ':rounding'] += 1
            if len(ROUNDING) < 50:
                ROUNDING.append(dict(kernel=name, **compared.as_dict(), detail=detail))
        if not ok:
            STATS[name + ':mismatch'] += 1
            MISMATCHES.append(dict(kernel=name, native=str(native)[:300], reference=str(ref)[:300], detail=detail,
                                   comparison=compared.as_dict() if isinstance(compared, _tol.Result) else None))
    if not ok:
        raise RuntimeError('NATIVE_KERNEL_MISMATCH:' + name)


def verification():
    """Counts of verified native calls and mismatches (empty when not verifying)."""
    with LOCK:
        return dict(enabled=verifying(), counts=dict(STATS), mismatches=list(MISMATCHES[:20]), rounding=list(ROUNDING[:20]),
                    self_tests=dict(SELF_TEST_RESULTS))


def _self_test_record(name, result, **extra):
    """D9: a self-test comparison's outcome (a last-bit difference is recorded, never refused)."""
    with LOCK:
        SELF_TEST_RESULTS[name] = dict(status=result.status, **result.as_dict(), **extra)
        if result.within and not result.bitwise:
            STATS['self_test:rounding'] += 1


def self_test_summary(prefix):
    """'BITWISE_EQUAL' when every self-test under ``prefix`` was bitwise, else the worst difference."""
    with LOCK:
        rows = {k: v for k, v in SELF_TEST_RESULTS.items() if k.startswith(prefix)}
    if not rows:
        return None
    if all(v['bitwise'] for v in rows.values()):
        return 'BITWISE_EQUAL'
    worst = max(rows.values(), key=lambda v: v['max_abs_difference'])
    return f"WITHIN_TOLERANCE_MAX_{worst['max_abs_difference']:.3g}_AT_{worst['where']}"

