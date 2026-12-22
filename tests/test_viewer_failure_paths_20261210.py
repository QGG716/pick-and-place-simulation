"""tools/viewer_failure_paths.py (user 2026-12-10 "把现在成功和失败的，都做到三维查看器里"): a searched carton's failed lines,
read from its own search records, replayed up to the failing state; a planned carton's neighbour permission. Display only."""
import json

import pytest
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
import viewer_failure_paths as FP  # noqa: E402

T = 'frame-carton-0'
WORLD = [dict(id='site_layout_layout_part_125', category='site_layout_cad', name='上盖板', pose=np.eye(4).tolist()),
         dict(id='site_layout_layout_part_072', category='site_layout_cad', name='侧边1^外部挡板框架',
              pose=[[1, 0, 0, 0], [0, 1, 0, -.5], [0, 0, 1, 0], [0, 0, 0, 1]]),
         dict(id='frame-carton-1', category='carton'), dict(id='rgbd_observed_8_19_13_s1_adj4', category='adjacent_contact')]


def _write(folder, name, request, result):
    (folder/name).write_text(json.dumps(dict(request=request, result=result)))


def _records(tmp_path):
    carton = tmp_path/'carton-1'; search = carton/f'{T}-0'; search.mkdir(parents=True)
    q0, q1 = [0.]*6, [1., 0, 0, 0, 0, 0]
    attach = dict(id=T, size=[.2, .15, .12], pose=np.eye(4).tolist())
    for i in range(3):
        hit = 'site_layout_layout_part_125' if i < 2 else 'frame-carton-1'
        _write(search, f'release-region-transfer-line-outward-{i}-native.json',
               dict(op='validate', stage='transfer', q_start=q0, probe_path=[q0, q1], attachment=attach),
               dict(status='SUCCESS', path_failure=dict(pair=[T, hit], edge=0, fraction=.25 + .01*i, q_rad=[.25 + .01*i, 0, 0, 0, 0, 0],
                                                        surface_distance_m=.00148, required_pair_clearance_m=.0015)))
    _write(search, 'release-region-transfer-line-outward-3-native.json',
           dict(op='validate', stage='transfer', q_start=q0, probe_path=[q0, q1], attachment=attach), dict(status='SUCCESS', path_failure=None))
    _write(search, 'approach-line-native.json', dict(op='validate', stage='approach', q_start=q0, probe_path=[q0, q1], attachment=None),
           dict(status='SUCCESS', path_failure=dict(pair=['part_002_lip', 'site_layout_layout_part_072'], edge=0, fraction=.48,
                                                    q_rad=[.48, 0, 0, 0, 0, 0], surface_distance_m=.0014971, required_pair_clearance_m=.0015)))
    _write(search, 'contact-pilz-ladder-native.json', dict(op='plan', stage='contact', q_start=[0, 0, 0, .1, .2, .3]),
           dict(status='NATIVE_PLANNING_FAILED', failure_comments=[], lin_retry=dict(final_velocity_scale=.05)))
    _write(search, 'contact-native.json', dict(op='plan', stage='contact', q_start=[0, 0, 0, .1, .2, .3]), dict(status='NATIVE_PLANNING_FAILED'))
    _write(search, 'contact-endpoint-native.json', dict(op='validate', stage='contact', q_start=[.1, 0, 0, .1, .2, .3]), dict(status='SUCCESS'))
    return carton


def test_failed_lines_grouped_by_stage_and_object_up_to_the_failing_state(tmp_path):
    views = FP.failure_views(_records(tmp_path), T, WORLD)
    assert [v['stage'] for v in views] == ['approach', 'contact', 'transfer', 'transfer']
    approach, contact, cover, carton = views
    assert '吸盘唇边 part_002_lip与左侧挡板（part_072）只有 1.4971 mm（要求 ≥ 1.5 mm），在线路 48% 处' in approach['text']
    assert approach['hit_ids'] == ['part_002_lip', 'site_layout_layout_part_072'] and approach['attachment'] is None
    np.testing.assert_allclose(approach['path'][-1], [.48, 0, 0, 0, 0, 0])
    # 4 release points checked, 2 rejected by the top cover, 1 by the neighbour carton; one view each
    assert cover['label'].endswith('上盖板（part_125） · 2/4 个点') and '4 个释放点里 2 个，被抓箱与上盖板（part_125）只有 1.4800 mm' in cover['text']
    assert carton['hit_ids'] == ['frame-carton-1'] and '1 号箱' in carton['label']
    assert cover['attachment']['id'] == T
    # the contact line never got a path: its start and the contact end of the same wrist branch, said so
    assert contact['kind'] == 'NO_PATH' and '速度降到 5% 仍不行' in contact['text'] and '关节直线插值示意' in contact['text']
    np.testing.assert_allclose(contact['path'][1], [.1, 0, 0, .1, .2, .3])
    assert len([v for v in views if v['stage'] == 'contact']) == 1     # contact-native.json is the same request again


def test_failure_plan_is_marked_display_only_and_carries_the_carton(tmp_path):
    views = FP.failure_views(_records(tmp_path), T, WORLD)
    model = SimpleNamespace(world_from_base=np.eye(4), frames=lambda q: dict(link_6=np.eye(4)))
    plan = FP.failure_plan(views[2], model)
    assert plan['display_only_failure'] and plan['target']['id'] == T and plan['binding']['physical_cycle']['attachment'] == np.eye(4).tolist()
    points = plan['segments'][0]['package']['prepared']['points']
    np.testing.assert_allclose(points[-1]['q'], [.25, 0, 0, 0, 0, 0]) and np.testing.assert_allclose(points[0]['q'], [0.]*6)
    assert all(b['t'] > a['t'] for a, b in zip(points, points[1:]))
    assert 'target' not in FP.failure_plan(views[0], model)          # an empty approach carries nothing


def test_neighbour_info_and_words(tmp_path):
    carton = tmp_path/'carton-1'; search = carton/f'{T}-0'; search.mkdir(parents=True)
    (carton/f'{T}-candidates.json').write_text('[]')
    _write(search, 'detach-native.json', dict(payload_neighbour_record_only=dict(object_ids=['frame-carton-1', 'rgbd_neighbor_shadow_6_17_7_clip0'])), {})
    (carton/f'{T}-payload-rest-check.json').write_text(json.dumps(dict(payload_neighbour_contact=dict(overlaps=[dict(id='frame-carton-1', overlap_depth_m=.0253)]))))
    (carton/'detach_transfer-payload-neighbour-contact.json').write_text(json.dumps(dict(any_contact=True, chunks=[
        dict(states=[0, 10], first=dict(pair=[T, 'frame-carton-1'], surface_distance_m=-1., state=0)),
        dict(states=[10, 20], first=None, start_state=dict(pair=[T, 'frame-carton-1'])), dict(states=[20, 40], first=None)])))
    info = FP.neighbour_info(carton, T)
    assert info['ids'] == ['frame-carton-1', 'rgbd_neighbor_shadow_6_17_7_clip0'] and info['rest'] == [('frame-carton-1', .0253)]
    words = FP.neighbour_words(info, {o['id']: o for o in WORLD})
    assert words[0] == '脱垛段允许被抓箱接触的临箱（橙色）：1 号箱、邻箱阴影体'
    assert words[1] == '静止时与临箱的重叠（只记录，不否决）：1 号箱 25.3 mm'
    assert words[2] == '去掉许可的脱垛复查（只记录）：1 号箱 相交（只在脱垛起点，不过的分块止于路线 25%），之后的分块全部通过'
    assert FP.neighbour_words(dict(ids=[], rest=[], recheck=None))[0].startswith('脱垛段没有点名临箱')


def _layered(tmp_path):
    """One target of the layered search: a top grip rejected in its pull, a front grip in other-face-front."""
    d = tmp_path/'task'; top = d/f'{T}-1'; front = d/'other-face-front'/f'{T}-2'; top.mkdir(parents=True); front.mkdir(parents=True)
    q0, q1 = [0.]*6, [1., 0, 0, 0, 0, 0]; attach = dict(id=T, size=[.2, .15, .12], pose=np.eye(4).tolist())
    (d/f'{T}-layered-search.json').write_text(json.dumps(dict(planning_order=[1], candidates=[dict(index=1, face='top', axis='Y', seals=12)])))
    hit = dict(pair=['link_2', 'part_000'], edge=0, fraction=0., q_rad=q1, surface_distance_m=-1., required_pair_clearance_m=.005)
    for name, failure in (('detach-top_grip_front_pull-end-precheck-sent', hit), ('detach-top_grip_front_pull-sent-p4', dict(hit, pair=['link_2', 'part_014_lip'])),
                          ('detach-top_grip_front_pull-sent-p5', dict(hit, pair=['link_2', 'part_014_lip'], q_rad=[.9, 0, 0, 0, 0, 0])),
                          ('detach-zx-sent-p2', dict(reason='SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION', support='x_support_adj4', edge=0, fraction=0., q_rad=q1))):
        _write(top, name + '-native.json', dict(op='validate', stage='detach', q_start=q0, probe_path=[q0, q1], attachment=attach),
               dict(status='SUCCESS', path_failure=failure))
    np.save(top/'detach-top_grip_front_pull-probe-path.npy', np.linspace(q0, q1, 50))
    goal = np.eye(4); goal[0, 3] = 3.
    _write(top, 'detach-lift_first-pilz-ladder-native.json', dict(op='plan', stage='detach', planner_id='LIN', q_start=q0, goal_pose=goal.tolist(), attachment=attach),
           dict(status='NATIVE_PLANNING_FAILED', lin_retry=dict(final_velocity_scale=.05)))
    _write(front, 'release-region-return-line-outward-0-native.json', dict(op='validate', stage='return', q_start=q0, probe_path=[q0, q1]),
           dict(status='SUCCESS', path_failure=dict(hit, pair=['part_027', 'site_layout_layout_part_125'])))
    reason = ('detach:ALL_PROFILES_REJECTED:[{"profile": "TOP_GRIP_FRONT_PULL", "reason": "detach:SENT_PATH_REJECTED:{\'pair\': [\'link_2\', \'part_000\'], '
              '\'reason\': \'INTERSECTION_OR_CONTACT\'"}, {"profile": "LIFT_FIRST", "reason": "detach:NATIVE_REJECTED:NATIVE_PLANNING_FAILED"}]')
    (d/'planning-failures.json').write_text(json.dumps(dict(failures=[dict(target=T, candidate=1, reason=reason), dict(
        target=T, candidate=2, reason='detach:ALL_PROFILES_REJECTED:[{"profile": "OUTWARD", "reason": "RETURN_EMPTY_LINE:{\\"pair\\": '
                                      '[\\"part_027\\", \\"site_layout_layout_part_125\\"]}"}]')])))
    return d


def _slide_model():
    """A one-axis tool: joint 1 moves the tool along X (display kinematics are checked against this)."""
    def tcp(q):
        P = np.eye(4); P[:3, 3] = q[:3]
        c, s = np.cos(q[3:]), np.sin(q[3:])
        P[:3, :3] = (np.array([[1, 0, 0], [0, c[0], -s[0]], [0, s[0], c[0]]]) @ np.array([[c[1], 0, s[1]], [0, 1, 0], [-s[1], 0, c[1]]])
                     @ np.array([[c[2], -s[2], 0], [s[2], c[2], 0], [0, 0, 1]]))
        return P
    return SimpleNamespace(tcp=tcp)


def test_layered_search_names_each_candidate_and_puts_the_planners_reason_first(tmp_path):
    d = _layered(tmp_path); limits = ([-2.]*6, [2.]*6)
    views = FP.failure_views(d, T, WORLD, model=_slide_model(), limits=limits)
    first = views[0]
    assert first['deciding'] and first['label'].startswith('★ 候选 1 顶吸 12 杯 长边沿 Y · 脱垛 · 顶吸外拉（余量 120 mm） · 终点')
    assert first['hit_ids'] == ['link_2', 'part_000'] and '大臂 link_2碰到吸具件 part_000' in first['text']
    assert len(first['path']) > 40                                   # the end check plays the whole pull, not one state
    lift = next(v for v in views if v['profile'] == 'lift_first')
    assert lift['deciding'] and 'J1 到上限位（115°）' in lift['short'] and '按运动学推算，只供显示' in lift['short']
    lips = [v for v in views if 'part_014_lip' in v['label']]
    assert len(lips) == 1 and lips[0]['count'] == 2 and not lips[0]['deciding']       # the chunks of one path are one line
    plane = next(v for v in views if v['profile'] == 'zx')
    assert plane['kind'] == 'COLLISION' and '越过了与' in plane['short']
    assert views[-1]['candidate'] == 2 and views[-1]['deciding'] and views[-1]['hit_ids'] == ['part_027', 'site_layout_layout_part_125']
    text = '\n'.join(FP.candidate_summary(d, T, views))
    assert '候选 1 顶吸 12 杯 长边沿 Y：接近和压入能走' in text and '候选 2 正吸' in text


def test_line_reach_says_when_no_reason_was_found():
    goal = np.eye(4); goal[0, 3] = .1
    path, reach = FP.line_reach(_slide_model(), ([-2.]*6, [2.]*6), [0.]*6, goal)
    assert reach['why'] == 'OK' and '不能确定' in FP.reach_words(reach)
    np.testing.assert_allclose(path[-1], [.1, 0, 0, 0, 0, 0], atol=1e-5)


def test_a_check_cut_by_the_deadline_is_not_shown_as_a_collision(tmp_path):
    d = _layered(tmp_path); folder = d/'other-face-front'/f'{T}-3'; folder.mkdir()
    _write(folder, 'approach-line-native.json', dict(op='validate', stage='approach', q_start=[0.]*6, probe_path=[[0.]*6, [1., 0, 0, 0, 0, 0]]),
           dict(status='SUCCESS', path_failure=dict(pair=['', ''], reason='NATIVE_ABSOLUTE_DEADLINE_EXPIRED', edge=0, fraction=.2,
                                                    q_rad=[.2, 0, 0, 0, 0, 0], required_pair_clearance_m=0.)))
    views = FP.failure_views(d, T, WORLD); view = next(v for v in views if v['candidate'] == 3)
    assert view['kind'] == 'TIMEOUT' and not view['hit_ids'] and '总时间用完' in view['text'] and '太近' not in view['text']
    assert '候选 3 正吸：时间用完，没搜完' in '\n'.join(FP.candidate_summary(d, T, views))


def test_lift_then_pull_records_are_matched_to_the_planner_reason(tmp_path):
    for name, words in (('detach-zx-lift-sent-p0', '抬升段'), ('detach-zx-outward-sent-p9', '外拉段'), ('detach-zx-sent-p3', '先抬升再外拉')):
        stage, text, key, profile = FP._layered_kind(name + '-native.json')
        assert stage == 'detach' and profile == 'zx' and words in text
    assert len({FP._layered_kind(n + '-native.json')[2] for n in ('detach-zx-lift-sent-p0', 'detach-zx-outward-sent-p0', 'detach-zx-sent-p0')}) == 3
    reason = 'detach:ALL_PROFILES_REJECTED:[{"profile": "BASE_Z_THEN_BASE_X", "reason": "SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION"}]'
    (tmp_path/'planning-failures.json').write_text(json.dumps(dict(failures=[dict(target=T, candidate=0, reason=reason)])))
    row = FP.deciding_reasons(tmp_path, T)[0][0]
    assert row['profile'] == 'zx' and row['codes'] == ['SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION']


def test_offline_attempts_are_listed_only_for_their_own_job_and_frame(tmp_path):
    import view_field_failures_in_sim as V
    folder = tmp_path/'set'/'t1'; folder.mkdir(parents=True)
    (folder/'observation.json').write_text(json.dumps(dict(observation_id='obs')))
    (folder/'geometry.json').write_text(json.dumps(dict(boxes=[dict(id=T, detection_index=1)])))
    (folder/'replay-report.json').write_text(json.dumps(dict(plan_cycle_entry=dict(outcome='NO_PLAN'))))
    (tmp_path/'set'/'attempts.json').write_text(json.dumps(dict(job='J', round=2, attempts=[dict(dir='t1', detection_index=1, label='正吸')])))
    entry = lambda job, obs: dict(id=job, job=dict(rounds=[dict(round=2, observation_id=obs)]))
    item, = V.attempt_items([tmp_path], entry('J', 'obs'))
    assert item['attempt'] and '离线补测' in item['time'] and '正吸' in item['time'] and [r[2] for r in item['rows']] == ['FAILED']
    assert V.attempt_items([tmp_path], entry('K', 'obs')) == []
    with pytest.raises(SystemExit): V.attempt_items([tmp_path], entry('J', 'other'))


def test_a_support_of_a_carton_is_not_named_as_that_carton():
    a, b = 'abc-carton-0', 'abc-carton-1'; support = f'rgbd_resting_support_3_for_{a}_adj_for_{b}'
    assert '号箱' not in FP.object_name(support) and FP.object_name(a) == '0 号箱'
    plane = dict(normal_world=[0, 1, 0], offset_m=-.08)
    request = dict(single_carton_contact=dict(supports=[dict(id=support, plane=plane), dict(id=f'{a}_adj_for_{b}_0', plane=plane)]))
    assert FP._plane_owner(request, support, {}) == '0 号箱'
    request['single_carton_contact']['supports'][1]['plane'] = dict(plane, offset_m=.2)
    assert FP._plane_owner(request, support, {}) is None


def test_a_search_that_only_tried_the_other_face_is_read(tmp_path):
    face = tmp_path/'other-face-front'; folder = face/f'{T}-0'; folder.mkdir(parents=True)
    (face/f'{T}-layered-search.json').write_text(json.dumps(dict(candidates=[dict(index=0, face='front', seals=9, axis='Y')])))
    _write(folder, 'detach-native.json', dict(op='plan', stage='detach', q_start=[0.]*6, planner_id='LIN'), dict(status='NATIVE_PLANNING_FAILED'))
    views = FP.failure_views(tmp_path, T, WORLD)
    assert [v['candidate_label'] for v in views] == ['候选 0 正吸 9 杯 长边沿 Y']


def test_refused_release_points_are_views_of_their_own(tmp_path):
    face = tmp_path/'other-face-front'; folder = face/f'{T}-0'; folder.mkdir(parents=True)
    (face/f'{T}-layered-search.json').write_text(json.dumps(dict(candidates=[dict(index=0, face='front', seals=9, axis='Y')])))
    (tmp_path/'planning-failures.json').write_text(json.dumps(dict(failures=[dict(
        target=T, candidate=0, reason='detach:ALL_PROFILES_REJECTED:[{"profile": "OUTWARD", "reason": "transfer:NO_RELEASE_REGION_POINT_PASSED:[]"}]')])))
    _write(folder, 'release-region-transfer-line-outward-0-native.json',
           dict(op='validate', stage='transfer', q_start=[0.]*6, probe_path=[[0.]*6, [1., 0, 0, 0, 0, 0]]), dict(status='SUCCESS', path_failure=None))
    (folder/'release-region-outward.json').write_text(json.dumps(dict(profile='OUTWARD', screened=[
        dict(order=0, receiver='layout_part_1', result='REJECTED', reason='TRANSFER_LINE_LAYOUT_CLEARANCE_BELOW_MINIMUM',
             screen=dict(layout_clearance=dict(min_lower_bound_m=0., nearest=dict(id='site_layout_layout_part_1')))),
        dict(order=1, receiver='layout_part_2', result='REJECTED', reason='NO_RELEASE_IK_INCONCLUSIVE', screen={})])))
    views = FP.failure_views(tmp_path, T, WORLD)
    assert [v['kind'] for v in views] == ['RELEASE_POINT'] * 2 and all(v['deciding'] for v in views)
    assert len(views[0]['path']) == 2 and len(views[1]['path']) == 1 and views[1]['hit_ids'] == ['site_layout_layout_part_2']
    assert '没有一个放箱点' not in '\n'.join(FP.candidate_summary(tmp_path, T, views))
