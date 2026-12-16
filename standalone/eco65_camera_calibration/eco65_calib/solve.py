"""Solve (again) a stored calibration session without devices.

    python -m eco65_calib.solve <session folder> [--reference extrinsics.json]

Writes extrinsics.json / extrinsics.rejected.json, report.json and overlays/
into the session folder (same as the window's "求解").
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from . import tcp_calibration as tc
from .calibration_panel import summary
from .kinematics import Kinematics, Reference


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('session', type=Path)
    p.add_argument('--reference', type=Path)
    a = p.parse_args(argv)
    session = tc.Session.load(a.session)
    ref = None
    if a.reference:
        r = Reference.load(a.reference)
        ref = dict(matrix=np.asarray(r.matrix).tolist(), sha256=r.sha256, path=r.path)
    path, report = tc.solve_session(session, Kinematics().frames, ref)
    print(summary(report, path))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
