"""Numeric library versions of this process, for every plan record (round 3 task 4.3 step 3, 2026-12-06).

The native slices and the box recovery in C++ follow numpy / scipy / OpenBLAS rounding as measured on
the field PC (D9: equal to rounding). The field environment pins the versions
(``configs/workbench/numeric_lock.txt``, docs/eco65_real_site.md); every plan records what it ran
with: Python, numpy, scipy, each bundled OpenBLAS (file, version string, the core type its
DYNAMIC_ARCH dispatch selected on this CPU), the OPENBLAS_CORETYPE override if any, the CPU model.
Record only: nothing here changes a computation or a decision.
"""
import ctypes
import glob
import os
import platform
import threading

_LOCK = threading.Lock()
_CACHE = None


def _openblas(package_dir):
    out = []
    for path in sorted(glob.glob(os.path.join(package_dir, '*openblas*.so*'))):
        row = dict(file=os.path.basename(path))
        try:
            lib = ctypes.CDLL(path)
            for suffix in ('64_', ''):
                for kind in ('corename', 'config'):
                    f = getattr(lib, f'scipy_openblas_get_{kind}{suffix}', None)
                    if f is not None and kind not in row:
                        f.restype = ctypes.c_char_p; row[kind] = f().decode(errors='replace')
        except OSError as e:
            row['error'] = str(e)[:200]
        out.append(row)
    return out


def identity():
    """{python, numpy, scipy, numpy_openblas, scipy_openblas, openblas_coretype_env, cpu} (cached per process)."""
    global _CACHE
    with _LOCK:
        if _CACHE is not None:
            return dict(_CACHE)
        import numpy
        out = dict(python=platform.python_version(), numpy=numpy.__version__)
        root = os.path.dirname(os.path.dirname(numpy.__file__))
        out['numpy_openblas'] = _openblas(os.path.join(root, 'numpy.libs'))
        try:
            import scipy
            out['scipy'] = scipy.__version__
            out['scipy_openblas'] = _openblas(os.path.join(root, 'scipy.libs'))
        except ImportError:
            out['scipy'] = None
        out['openblas_coretype_env'] = os.environ.get('OPENBLAS_CORETYPE')
        cpu = None
        try:
            with open('/proc/cpuinfo') as f:
                cpu = next((line.split(':', 1)[1].strip() for line in f if line.startswith('model name')), None)
        except OSError:
            pass
        out['cpu'] = cpu
        out['lock_file'] = 'configs/workbench/numeric_lock.txt'
        _CACHE = out
        return dict(out)
