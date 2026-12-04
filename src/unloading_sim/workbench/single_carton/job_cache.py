"""Pure-function native replies reused inside one continuous job (task 2026-12-03 step 5d, user decision P).

Within one job the static layer, tool, model identity and clearance policy do
not change. The native replies listed in ``CACHED`` are pure functions of
their request (deterministic IK with the request's seeds, the static end-state
validate, the direct Pilz plan of the empty return); a reply is reused only
for a byte-identical request:

* key = SHA-256 of the canonical request with only the volatile transport
  fields removed (request budget, deadline fields, the worker's scene handle
  name, which only replaces a world whose content digest ``scene_fingerprint``
  stays in the request; an explicit world is hashed in full) plus the planner
  configuration digest;
* only replies that did not end on a budget or deadline and did not come from
  OMPL are stored; sent-path audits are never cached (dynamic objects are
  audited in full every round);
* the cache exists only while a job runs (``begin``/``end``); a new job, a
  session change or a configuration change empties it (the configuration
  digest is in every key as well);
* with ``ECO65_VERIFY_JOB_CACHE=1`` every hit is recomputed and the replies
  are compared field by field (volatile timing/profile fields removed); a
  difference raises ``JOB_CACHE_MISMATCH`` (never silently used).

Switch: ``job_cache: {mode: PURE_FUNCTION_BYTE_IDENTICAL, basis}`` (absent = off).
"""
from __future__ import annotations

import copy
import hashlib
import json
import os
import re
import threading

MODE = 'PURE_FUNCTION_BYTE_IDENTICAL'
# Record names of the cached request kinds (5d list): release-region IK and
# end-state static checks, derive_tool_down_release, the empty return to the
# observation pose (direct Pilz request).
CACHED = re.compile(r'^(release-region-(ik|loaded|return-line)-|release-grasp-reference-ik$|release-endpoint-ik-|return_empty(-pilz)?$)')
NEVER = re.compile(r'(sent|ompl|mast|cup|retry)')
REQUEST_VOLATILE = ('request_budget_s', 'absolute_deadline_monotonic_s', 'deadline_clock_reference_monotonic_s', 'scene_handle',
                    'allowed_planning_time_s')
# Timing/profiling fields and the worker's own bookkeeping (request id, its cumulative pipeline call and MTC
# attempt counters, whether it had to import the scene for this request) - not part of a decision.
REPLY_VOLATILE = re.compile(r'(_s$|^budget$|^evaluation_profile$|^counts$|^profile$|^phases$|seed$|^absolute_solver_deadline$|'
                            r'^request_wall_s$|^transport_and_worker_s$|^exact_repeated_path_states_reused$|'
                            r'^request_id$|^pipeline_calls$|^mtc_attempt_index$|^scene_updated$)')


def policy(site):
    value = (site or {}).get('job_cache')
    if value is None:
        return None
    if not isinstance(value, dict) or set(value) - {'mode', 'basis'} or value.get('mode') not in ('OFF', MODE):
        raise ValueError('JOB_CACHE_INVALID: OFF|' + MODE)
    if value['mode'] == 'OFF':
        return None
    if not str(value.get('basis', '')).strip():
        raise ValueError('JOB_CACHE_BASIS_REQUIRED')
    return dict(value)


def cacheable(name):
    return bool(CACHED.match(name)) and not NEVER.search(name)


def canonical(x):
    return json.dumps(x, sort_keys=True, separators=(',', ':'), allow_nan=False, default=lambda o: o.tolist())


def key(request, config_digest):
    if 'scene_handle' in request and 'scene_fingerprint' not in request:
        raise ValueError('JOB_CACHE_SCENE_HANDLE_WITHOUT_FINGERPRINT')
    body = {k: v for k, v in request.items() if k not in REQUEST_VOLATILE}
    return hashlib.sha256((config_digest + '\n' + canonical(body)).encode()).hexdigest()


def decision(reply):
    """The reply without volatile timing/profiling fields (what verification compares)."""
    if isinstance(reply, dict):
        return {k: decision(v) for k, v in reply.items() if not REPLY_VOLATILE.search(k)}
    if isinstance(reply, list):
        return [decision(v) for v in reply]
    return reply


def storable(reply):
    if not isinstance(reply, dict):
        return False
    text = canonical({k: reply.get(k) for k in ('status', 'authoritative_status', 'failure', 'path_failure', 'detail')})
    if 'BUDGET' in text or 'DEADLINE' in text or 'CANCEL' in text or 'TIMEOUT' in text:
        return False
    if str(reply.get('pipeline_id', '')).lower() == 'ompl' or (reply.get('absolute_solver_deadline') or {}).get('expired_on_return'):
        return False
    return True


class JobCache:
    def __init__(self):
        self.lock = threading.Lock()
        self.scope = None
        self.entries = {}
        self.stats = dict(hits=0, misses=0, stored=0, verified=0)
        self.failed = None

    @staticmethod
    def verify():
        return os.environ.get('ECO65_VERIFY_JOB_CACHE') == '1'

    def begin(self, scope, config_digest):
        with self.lock:
            self.scope = dict(id=str(scope), config_digest=config_digest)
            self.entries = {}
            self.stats = dict(hits=0, misses=0, stored=0, verified=0)
            self.failed = None

    def end(self, reason='JOB_ENDED'):
        with self.lock:
            out = dict(scope=self.scope, reason=reason, entries=len(self.entries), failed=self.failed, **self.stats)
            self.scope = None
            self.entries = {}
            return out

    def active(self, config_digest):
        with self.lock:
            if self.scope is None:
                return False
            if self.scope['config_digest'] != config_digest:      # configuration changed inside the job
                self.entries = {}
                self.scope = None
                return False
            return True

    def lookup(self, k):
        with self.lock:
            hit = self.entries.get(k)
            self.stats['hits' if hit else 'misses'] += 1
            return None if hit is None else (copy.deepcopy(hit[0]), hit[1])

    def store(self, k, reply, source):
        if not storable(reply):
            return False
        with self.lock:
            if self.scope is None:
                return False
            self.entries.setdefault(k, (copy.deepcopy(reply), source))
            self.stats['stored'] = len(self.entries)
            return True

    def check(self, cached, fresh, name):
        """Raise JOB_CACHE_MISMATCH on a difference; the failure stays on the cache until the job ends, so the
        planner refuses the whole task even where a caller would treat the exception as a candidate failure."""
        if decision(cached) != decision(fresh):
            with self.lock:
                self.failed = self.failed or ('JOB_CACHE_MISMATCH:' + name)
            raise ValueError('JOB_CACHE_MISMATCH:' + name)
        with self.lock:
            self.stats['verified'] += 1
