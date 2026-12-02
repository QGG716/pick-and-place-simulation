"""rejected_contact_check_processes (2026-11-30 latency fix, user "其余按你的意见来改").

For every detection whose hidden extent the frozen RGB-D cannot bound, the
observation records which contact candidates its observed face would give
(``contact_candidate_check``, scope OBSERVED_CONTACT_GEOMETRY_ONLY_NOT_A_PLAN).
It never enters a scene, a plan or a decision. With the 2026-11-28 single
contact (LATERAL_TOWARD_ROBOT_MAX, every 1 mm) a large lower-carton face costs
0.9-2.5 s; field frames have 3-4 of them, which ran one after the other in the
observation (6.3-8.3 s of 10.8-14 s on 2026-11-30, a0339bbf/fa6a4af8/c409f612).

``check`` is the one function, used inline and in resident spawn children,
started beside the scene build and joined before site-scene.json: the same
inputs and function give the same record. No device handle enters a child.
"""
import multiprocessing
import os
from concurrent.futures import ProcessPoolExecutor

SCOPE = 'OBSERVED_CONTACT_GEOMETRY_ONLY_NOT_A_PLAN'
_ARGS = None


def check(face, tool, topology, contact_search):
    """The contact_candidate_check record of one observed face."""
    from .geometry import contact_candidates
    try:
        candidates = contact_candidates(dict(faces=[face]), tool, topology, contact_search)
        return dict(count=len(candidates),
                    anticipated_seal_counts=sorted({len(c['active_ids']) for c in candidates}),
                    all_observed_coverage=all(c['seal_check']['observed_surface_covered'] for c in candidates),
                    scope=SCOPE)
    except ValueError as e:
        return dict(count=0, reason=str(e))


def _init(tool, topology, contact_search):
    global _ARGS
    _ARGS = (tool, topology, contact_search)


def _ready():
    return os.getpid()


def _check(face):
    return check(face, *_ARGS)


class RejectedContactPool:
    """Resident spawn children holding the tool; submit(face) -> Future of check()."""
    def __init__(self, tool, topology, contact_search, processes, *, timeout_s=120):
        self.executor = ProcessPoolExecutor(max_workers=processes, mp_context=multiprocessing.get_context('spawn'),
                                            initializer=_init, initargs=(tool, topology, contact_search))
        self.processes = processes
        self.pids = sorted({f.result(timeout=timeout_s) for f in [self.executor.submit(_ready) for _ in range(processes)]})

    def submit(self, face):
        return self.executor.submit(_check, face)

    def close(self):
        self.executor.shutdown(wait=False, cancel_futures=True)
