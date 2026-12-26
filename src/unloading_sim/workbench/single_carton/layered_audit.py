"""Exact, task-local validation coalescing for simulated layered plans only."""
from concurrent.futures import Future, TimeoutError
from copy import deepcopy
import hashlib
from threading import Lock
import time
import numpy as np

from .job_cache import canonical, storable


def fingerprint(request, interval, version, scene=None):
    """Before worker scene handles. Include all policy inputs and the exact float64 probe slice.

    ``scene``: (world, scene_fingerprint) of the task's registered scene. A request that carries that very object and its
    fingerprint is identified by the fingerprint (the SHA-256 of the world, and all the checking worker gets of it): the
    same few hundred objects are not serialised again for every chunk. Any other world is included in full."""
    states = np.ascontiguousarray(request['probe_path'],dtype='<f8')
    if request['op']!='validate' or 'scene_handle' in request or not np.isfinite(states).all():
        raise ValueError('INVALID_AUDIT_INPUT')
    fields = {k:v for k,v in request.items() if k!='probe_path'}
    if scene is not None and scene[0] is not None and fields.get('world') is scene[0] and scene[1] and fields.get('scene_fingerprint')==scene[1]:
        fields['world'] = {'registered_scene':scene[1]}
    h = hashlib.sha256(canonical([version,interval,states.shape,fields]).encode())
    h.update(states.tobytes())
    return h.hexdigest()


class IdenticalChecks:
    """No cross-task validity. Only complete, successful checks can serve a second caller."""
    def __init__(self, scene=None):
        self.scene = scene or (lambda: None)   # the registered scene at the time of a request (see fingerprint)
        self.lock = Lock()
        self.entries = {}
        self.transfer_cuts = {}

    @staticmethod
    def eligible(record, context, parts):
        # Only the transfer part of the merged trajectory can be identical
        # when the diagnostic strips a detach-only permission. Do not serialize
        # other worlds or hash their probes on the planning critical path.
        from .payload_neighbour import RECORD_KEY
        if not parts:
            return False
        if record.endswith('-record'):
            return record.endswith('-payload-neighbour-record')
        return RECORD_KEY in context or any(RECORD_KEY in p['context'] for p in parts)

    def transfer_count(self, record, context, path, a, b, method, n):
        # The neighbours' permission applies to extraction only. The record
        # worker normally partitions the same transfer differently from the
        # pipeline. Keep the pipeline's original partition for that exact
        # part, so the validating requests can be compared byte for byte.
        # This does not reuse a verdict. Each chunk still needs its own key.
        if record.endswith('-record') and not record.endswith('-payload-neighbour-record'):
            return n
        key = fingerprint(dict(context, op='validate', probe_path=path[a:b+1]),
                          (a,b,len(path),method), 'transfer-cuts', self.scene())
        with self.lock:
            if record.endswith('-payload-neighbour-record'):
                return self.transfer_cuts.get(key,n)
            self.transfer_cuts[key]=n
            return n

    def run(self, key, source, guard, execute):
        guard()
        with self.lock:
            prior = self.entries.get(key)
            if prior is None:
                future = Future()
                self.entries[key] = future
        if prior is not None:
            while True:
                guard()
                try:
                    result = prior.result(timeout=.02)
                    break
                except TimeoutError:
                    pass
            guard()
            if result is not None:
                origin,reply = result
                return dict(deepcopy(reply),_identical_audit_reused=origin)
            # A cancelled, expired or rejected request proves nothing for another caller.
            return execute()
        saved = None
        try:
            guard()
            reply = execute()
            guard()
            if (reply.get('native_valid') and reply.get('legacy_intersection_valid') and
                    not reply.get('path_failure') and not reply.get('failure') and storable(reply)):
                saved = source,deepcopy(reply)
            return reply
        finally:
            if saved is None:
                with self.lock:
                    self.entries.pop(key,None)
            future.set_result(saved)


def validate(planner, request, interval, folder, name, timeout, cancelled, client, record_view):
    def guard():
        if cancelled and cancelled():
            raise ValueError('CANCELLED')
        if planner.deadline is not None and time.monotonic()>=planner.deadline:
            from .planner import PlanningBudgetExhausted
            raise PlanningBudgetExhausted('AUDIT_DEADLINE')

    def execute():
        return planner.native_call(request,folder,name,timeout,cancelled,client,record_view)

    guard()
    version = (planner.config_digest(), planner.model_hash, planner.native_library_identities)
    key = fingerprint(request, interval, version, planner.layered_checks.scene())
    reply = planner.layered_checks.run(key,str(folder/(name+'-native.json')),guard,execute)
    guard()
    if reply.get('_identical_audit_reused'):
        planner.write_evidence(folder/(name+'-native.json'),dict(status='IDENTICAL_TASK_AUDIT',key=key,
            interval=interval,source=reply['_identical_audit_reused'],result=reply,
            request=record_view(request) if record_view else request),'native-record:final')
    return reply
