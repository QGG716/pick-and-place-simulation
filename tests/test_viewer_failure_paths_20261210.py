"""tools/viewer_failure_paths.py (user 2026-12-10 "把现在成功和失败的，都做到三维查看器里"): a searched carton's failed lines,
read from its own search records, replayed up to the failing state; a planned carton's neighbour permission. Display only."""
import json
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
