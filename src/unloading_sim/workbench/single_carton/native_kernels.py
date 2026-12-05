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
"""
import ctypes
import hashlib
import os
import threading
from collections import Counter

import numpy as np

from .native_prepare import library_path as _prepare_path

ABI_VERSION = 3
LOCK = threading.Lock()
LIBRARY = {}
STATS = Counter()
MISMATCHES = []
SWITCHES = ('payload_layout_implementation', 'topp_implementation', 'reach_over_implementation')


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
    ok = native[0] == ref[0] and (same(native[1], ref[1]) if ref[0] == 'RESULT' else native[1] == ref[1])
    with LOCK:
        STATS[name + ':calls'] += 1
        if not ok:
            STATS[name + ':mismatch'] += 1
            MISMATCHES.append(dict(kernel=name, native=str(native)[:300], reference=str(ref)[:300], detail=detail))
    if not ok:
        raise RuntimeError('NATIVE_KERNEL_MISMATCH:' + name)


def verification():
    """Counts of verified native calls and mismatches (empty when not verifying)."""
    with LOCK:
        return dict(enabled=verifying(), counts=dict(STATS), mismatches=list(MISMATCHES[:20]))
