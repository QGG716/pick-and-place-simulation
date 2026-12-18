"""codex_task_20261218_eco65_planning.md 3.1: the detach end precheck checks the last edge of the path only; its native
``edge`` is local to that two-state request. Its record, the full audit's record and the profile report keep the two
apart: checked range, failing global edge, pair; a cancelled full audit has no ordered first failure."""
from pathlib import Path

import numpy as np

from unloading_sim.workbench.single_carton import path_findings
from unloading_sim.workbench.single_carton.planner import SegmentRejected, SinglePlanner


def test_tail_edge_maps_to_the_global_edge():
    failure = dict(edge=0, fraction=0.0, pair=['link_2', 'part_000'], surface_distance_m=-1e-3)
    out = path_findings.finding('TAIL_EDGE', 21922, 21920, 21921, failure)
    assert out['local_edge'] == 0 and out['edge_in_path'] == 21920
    assert out['checked_range'] == [21920, 21921] and out['status'] == 'REJECTED' and out['pair'] == ['link_2', 'part_000']
    # A reply that already names its global edge keeps it.
    assert path_findings.finding('TAIL_EDGE', 10, 8, 9, dict(edge=0, edge_in_path=8))['edge_in_path'] == 8
    assert path_findings.finding('TAIL_EDGE', 10, 8, 9, None)['status'] == 'PASS'


def test_full_audit_reports_the_first_failing_chunk_in_path_order():
    ok = dict(native_valid=True, legacy_intersection_valid=True)
    bad = lambda edge, pair: dict(native_valid=False, legacy_intersection_valid=True,
                                  path_failure=dict(edge=edge, fraction=1.0, pair=pair))
    parts = [(7000, 21921, bad(10, ['link_2', 'part_000'])), (0, 3500, ok), (3500, 7000, bad(76, ['link_2', 'part_006_lip']))]
    out = path_findings.complete_check(21922, parts, False)
    assert out['edge_in_path'] == 3576 and out['pair'] == ['link_2', 'part_006_lip']
    assert out['checked_range'] == [0, 21921] and out['failing_chunk'] == [3500, 7000]
    assert path_findings.complete_check(5, [(0, 4, ok)], True)['status'] == 'PASS'


def test_profile_report_marks_an_unfinished_full_audit():
    segment = dict(record='detach-top_grip_front_pull', prepared=dict(collision_path=np.zeros((17437, 6))),
                   tail_check=path_findings.finding('TAIL_EDGE', 17437, 17435, 17436, dict(edge=0, pair=['link_2', 'part_000'])),
                   stopped_by=dict(scope='TAIL_EDGE'), skipped_chunks=3)
    report = path_findings.profile_report(segment)
    assert report['full']['status'] == 'INCOMPLETE' and report['tail']['edge_in_path'] == 17435
    assert report['queued_chunks_skipped'] == 3


class Shell:
    site = dict(detach_end_precheck=dict(mode='BEFORE_RELEASE_REGION', basis='5f'))

    def __init__(self):
        self.written = {}

    def write_evidence(self, path, value, name, **k):
        self.written[Path(path).name] = value


def test_end_precheck_record_keeps_local_and_global_edges():
    shell = Shell()
    extraction = dict(record='detach-top_grip_front_pull', prepared=dict(collision_path=np.zeros((21922, 6))))
    reply = dict(native_valid=False, legacy_intersection_valid=True,
                 path_failure=dict(edge=0, fraction=0.0, pair=['link_2', 'part_000']))
    error = SinglePlanner.detach_end_result(shell, reply, extraction, 'ADAPTIVE', Path('/x'))
    assert isinstance(error, SegmentRejected) and error.stage == 'detach'
    record = shell.written['detach-top_grip_front_pull-end-precheck.json']
    assert record['probe_states'] == [21920, 21921]
    assert record['location']['edge_in_path'] == 21920 and record['location']['scope'] == 'TAIL_EDGE'
    assert record['path_failure'] == reply['path_failure']              # the original fields are kept
    assert extraction['tail_check'] == record['location']
    assert "'edge_in_path': 21920" in str(error)
