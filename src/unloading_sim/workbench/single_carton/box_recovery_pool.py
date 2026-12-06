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
import uuid
from concurrent.futures import ProcessPoolExecutor
from types import SimpleNamespace

import numpy as np

from .scene_precompute import frame_inputs

# box_recovery_transport SHARED_MEMORY (round 3 task 5.4): the frame (depth, rgb) and every mask go once
# into one shared-memory block per frame instead of being pickled with every detection; each child
# copies them out once per frame and computes the metric points once per frame (as the serial loop
# does), then runs the unchanged _recover_one per detection. The inputs are the same bytes, so the
# results are those of the pickled transport and of the serial loop.
TRANSPORTS = ('PICKLE', 'SHARED_MEMORY')
_CHILD = dict(name=None, frame=None, masks=None, points=None)


def _ready(native=False):
    from . import perception  # noqa: F401  (import cost paid at start)
    if native:   # box_recovery_implementation NATIVE_LIBRARY (round 4): library loaded and self-tested at start
        from .perception_native import load
        load()
    return os.getpid()


def _one(frame, world_camera, item, masks, index, geometry, policy, options=None):
    from .perception import _recover_one_child
    return _recover_one_child(frame, world_camera, item, masks, index, geometry, policy, options)


def _attach(name, layout):
    """In a child: the frame and masks of shared block ``name`` (private copies, cached per frame)."""
    if _CHILD['name'] != name:
        from multiprocessing import shared_memory
        # The parent owns and unlinks the block; spawn children share its resource tracker, so the
        # registration of this attach is the parent's one entry (removed by the parent's unlink).
        block = shared_memory.SharedMemory(name=name)
        try:
            view = lambda key: np.ndarray(layout[key]['shape'], dtype=np.dtype(layout[key]['dtype']), buffer=block.buf,
                                          offset=layout[key]['offset']).copy()
            frame = SimpleNamespace(observation_id=layout['observation_id'], rgb=view('rgb'), depth=view('depth'),
                                    depth_scale_m=layout['depth_scale_m'], intrinsics=dict(layout['intrinsics']))
            masks = view('masks')
        finally:
            block.close()
        from ..detection import metric_points
        _CHILD.update(name=name, frame=frame, masks=tuple(masks[k] for k in range(len(masks))), points=metric_points(frame))
    return _CHILD['frame'], _CHILD['masks'], _CHILD['points']


def _one_shared(name, layout, world_camera, item, index, geometry, policy, options=None):
    from .perception import _recover_one
    frame, masks, points = _attach(name, layout)
    return _recover_one(frame, points, world_camera, item, masks, index, geometry, policy, options)


def transport(config):
    """box_recovery_transport (round 3 5.4; absent = PICKLE, unchanged)."""
    value = (config or {}).get('box_recovery_transport')
    if value is None:
        return 'PICKLE'
    if not isinstance(value, dict) or value.get('mode') not in TRANSPORTS or set(value) - {'mode', 'basis'}:
        raise ValueError('BOX_RECOVERY_TRANSPORT_INVALID: {mode: PICKLE|SHARED_MEMORY, basis}')
    if value['mode'] == 'SHARED_MEMORY' and not str(value.get('basis', '')).strip():
        raise ValueError('BOX_RECOVERY_TRANSPORT_BASIS_REQUIRED')
    return value['mode']


def settings(config):
    value = (config or {}).get('box_recovery_processes')
    if value is None:
        return 0
    if type(value) is not int or not 0 <= value <= 8:
        raise ValueError('BOX_RECOVERY_PROCESSES_INVALID: 0-8')
    return value


class BoxRecoveryPool:
    """``processes`` resident spawn children; submit() returns a Future of ('BOX', box) | ('REJECTED', reason, evidence)."""

    def __init__(self, processes, *, timeout_s=120, transport='PICKLE', native=False):
        self.executor = ProcessPoolExecutor(max_workers=processes, mp_context=multiprocessing.get_context('spawn'))
        self.pids = sorted({f.result(timeout=timeout_s) for f in [self.executor.submit(_ready, native) for _ in range(processes)]})
        self.transport = transport

    def submit_frame(self, frame, world_camera, detections, masks, indices, geometry, policy, options=None):
        """Futures {index: Future} for the detections ``indices`` of one frame, and a release() callable."""
        if self.transport != 'SHARED_MEMORY':
            return {i: self.submit(frame, world_camera, detections[i], masks, i, geometry, policy, options) for i in indices}, (lambda: None)
        from multiprocessing import shared_memory
        rgb, depth = np.ascontiguousarray(frame.rgb), np.ascontiguousarray(frame.depth)
        stack = np.ascontiguousarray(np.stack([np.asarray(m, bool) for m in masks])) if len(masks) else np.zeros((0,) + depth.shape, bool)
        layout = dict(observation_id=frame.observation_id, depth_scale_m=frame.depth_scale_m, intrinsics=dict(frame.intrinsics))
        offset = 0
        for key, array in (('rgb', rgb), ('depth', depth), ('masks', stack)):
            layout[key] = dict(shape=list(array.shape), dtype=array.dtype.str, offset=offset)
            offset += -(-array.nbytes // 64) * 64
        block = shared_memory.SharedMemory(create=True, size=max(1, offset), name='eco65box_' + uuid.uuid4().hex[:16])
        for key, array in (('rgb', rgb), ('depth', depth), ('masks', stack)):
            np.ndarray(array.shape, dtype=array.dtype, buffer=block.buf, offset=layout[key]['offset'])[...] = array
        W = [list(map(float, r)) for r in world_camera]
        futures = {i: self.executor.submit(_one_shared, block.name, layout, W, detections[i], i, geometry, policy, options) for i in indices}

        def release():
            block.close(); block.unlink()
        return futures, release

    def submit(self, frame, world_camera, item, masks, index, geometry, policy, options=None):
        return self.executor.submit(_one, frame_inputs(frame), [list(map(float, r)) for r in world_camera], item,
                                    [m for m in masks], index, geometry, policy, options)

    def close(self):
        self.executor.shutdown(wait=False, cancel_futures=True)
