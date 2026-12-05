"""Planning kernels in C++ for the PYTHON planning flow (task 2026-12-03 step 5e,
planning-2s step 3; user decision 2026-12-05 "这两条都做").

``libm710_kernels.so`` from the configured native install prefix, through
ctypes (the interpreter lock is released during a call). Each kernel is the
header the in-process candidate loop includes, so both flows share one
implementation (the rule of user decision C, 2026-11-23). Every kernel has its
own switch, absent = the Python implementation; a missing or mismatched
library fails closed. tools/check_native_kernels.py compares each kernel with
its Python reference on saved records.

Kernels:
- ``payload_layout_implementation=NATIVE_LIBRARY``: payload_clearance.check
  (src/payload_clearance.h).
"""
import ctypes
import hashlib
import threading

import numpy as np

from .native_prepare import library_path as _prepare_path

ABI_VERSION = 1
LOCK = threading.Lock()
LIBRARY = {}
SWITCHES = ('payload_layout_implementation',)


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
        if lib.m710_kernels_abi_version() != ABI_VERSION:
            raise RuntimeError('NATIVE_KERNELS_LIBRARY_ABI_MISMATCH')
        d = ctypes.POINTER(ctypes.c_double)
        lib.m710_payload_layout_check.restype = ctypes.c_int
        lib.m710_payload_layout_check.argtypes = [d, ctypes.c_size_t, d, d, ctypes.c_size_t, ctypes.c_double, ctypes.c_double,
                                                  d, ctypes.POINTER(ctypes.c_long)]
        identity = dict(name='m710_kernels', abi_version=ABI_VERSION, path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
        LIBRARY[str(path)] = cached = (lib, identity)
        return cached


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
