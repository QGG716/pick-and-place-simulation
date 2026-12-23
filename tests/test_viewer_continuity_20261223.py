"""Why the arm did not go straight to the next carton (user 2026-12-23 "第 1、2 轮之间为什么没有连续抓取，这条做到三维查看器里")."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
import viewer_continuity as VC  # noqa: E402


def corners(x, y, z, size=(.17, .108, .129)):
    return [[x + sx*size[0]/2, y + sy*size[1]/2, z + sz*size[2]/2] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]


def frame(root, task, boxes, rejected=()):
    (root/task).mkdir()
    (root/task/'geometry.json').write_text(json.dumps(dict(
        boxes=[dict(id=f'{task}-carton-{i}', detection_index=i, measured_box=dict(corners_m=corners(*c))) for i, c in boxes],
        rejected=[dict(detection_index=i, reason=why, evidence=dict(observed_face=dict(center_m=c), resting_under=under))
                  for i, why, c, under in rejected])))


def job(tmp_path, second, events):
    first = dict(round=1, batch=1, batch_position=1, task_id='a', target='a-carton-0', target_detection_index=0, cycle_state='COMPLETE',
                 batch_queue=[0], target_order=dict(order=[0]))
    cycle = dict(kind='round_cycle_terminal', round=1, host_monotonic_s=12., cycle=dict(release_confirmed_monotonic_s=10., next_carton=dict(
        action='RETURN', reason='NO_BOUNDED_READY_COST')))
    return dict(job=dict(rounds=[first] + second), events=[cycle] + events)


def test_a_carton_covered_by_the_one_taken_was_never_queued(tmp_path):
    frame(tmp_path, 'a', [(0, (-.55, -.1, .41))], [(1, 'RESTING_UNDER_RESOLVED_UPPER', [-.49, -.05, .294], 'a-carton-0'),
                                                  (4, 'RESTING_UNDER_RESOLVED_UPPER', [-.48, -.185, .290], 'a-carton-0')])
    frame(tmp_path, 'b', [(2, (-.566, -.191, .289))])
    second = [dict(round=2, batch=2, batch_position=1, task_id='b', target_detection_index=2, plan_source='BATCH_HEAD')]
    g = VC.gaps(tmp_path, job(tmp_path, second, [dict(kind='round_observed', round=2, host_monotonic_s=21.),
                                                 dict(kind='round_plan_ready', round=2, host_monotonic_s=42.)]))[1]
    assert g['next'] == 4 and g['under'] == 'a-carton-0' and '压着' in g['short']
    assert '共 32.0 秒' in g['lines'][-1]


def test_a_plan_ready_after_the_release_and_the_failed_link(tmp_path):
    frame(tmp_path, 'a', [(0, (-.55, -.1, .41)), (3, (-.55, .1, .41))])
    events = [dict(kind='batch_preplan_started', batch=1, queue=[3], taken=['a-carton-0'], host_monotonic_s=1.),
              dict(kind='batch_preplan_finished', batch=1, planned=True, preplan_s=9.8, host_monotonic_s=12.1),
              dict(kind='start_offset_replan_failed', batch=1, reason='NO_APPROACH_REPLAN_BUDGET', host_monotonic_s=12.5)]
    g = VC.gaps(tmp_path, job(tmp_path, [], events))[1]
    assert g['next'] == 3 and '晚 0.8 秒' in g['lines'][0] and '作业就停在这里' in g['lines'][1]


def test_a_direct_next_carton_has_no_entry(tmp_path):
    frame(tmp_path, 'a', [(0, (-.55, -.1, .41))])
    assert VC.gaps(tmp_path, job(tmp_path, [dict(round=2, batch=1, batch_position=2, task_id='b', plan_source=VC.DIRECT)], [])) == {}
