"""box_recovery_processes (round 2, task 2026-12-05 section 3.2, user decision D5 5.9; absent = serial).

The detections of one frame are recovered at once in resident spawn children: each child runs
perception._recover_one on the same frame inputs (depth, rgb, intrinsics, observation id), the same
masks and the same geometry policy as the serial loop, and returns the box or the rejection; the
caller takes the results in detection order and runs every later step itself. The function and its
inputs are identical, so the boxes are the serial ones (checked bit for bit on field frames:
docs/evidence/20261205_round2/scripts/check_box_recovery.py). Spawned, never forked, and never given
a device handle: nothing here can move the robot or write a valve.
"""
import multiprocessing
import os
from concurrent.futures import ProcessPoolExecutor

from .scene_precompute import frame_inputs


def _ready():
    from . import perception  # noqa: F401  (import cost paid at start)
    return os.getpid()


def _one(frame, world_camera, item, masks, index, geometry, policy, options=None):
    from .perception import _recover_one_child
    return _recover_one_child(frame, world_camera, item, masks, index, geometry, policy, options)


def settings(config):
    value = (config or {}).get('box_recovery_processes')
    if value is None:
        return 0
    if type(value) is not int or not 0 <= value <= 8:
        raise ValueError('BOX_RECOVERY_PROCESSES_INVALID: 0-8')
    return value


class BoxRecoveryPool:
    """``processes`` resident spawn children; submit() returns a Future of ('BOX', box) | ('REJECTED', reason, evidence)."""

    def __init__(self, processes, *, timeout_s=120):
        self.executor = ProcessPoolExecutor(max_workers=processes, mp_context=multiprocessing.get_context('spawn'))
        self.pids = sorted({f.result(timeout=timeout_s) for f in [self.executor.submit(_ready) for _ in range(processes)]})

    def submit(self, frame, world_camera, item, masks, index, geometry, policy, options=None):
        return self.executor.submit(_one, frame_inputs(frame), [list(map(float, r)) for r in world_camera], item,
                                    [m for m in masks], index, geometry, policy, options)

    def close(self):
        self.executor.shutdown(wait=False, cancel_futures=True)
