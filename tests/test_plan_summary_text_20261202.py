"""Task P1-4 (2026-12-02): the plan summary text follows plan['cycle_structure']."""
import numpy as np

from unloading_sim.workbench.single_carton.ui import plan_release_text

Q = np.deg2rad([90., 60., -110., 30., 90., -87.]).tolist()
R = np.deg2rad([20., 40., -100., 150., 60., 10.]).tolist()
RET = np.deg2rad([91., 60., -110., 30., 90., -87.3]).tolist()


def segments(via=None):
    approach = dict(stage='approach', package=dict(evidence=dict(planner={} if via is None else dict(approach_via=dict(via=[via])))))
    return [approach] + [dict(stage=s, package=dict(evidence=dict(planner={}))) for s in ('contact', 'detach', 'transfer', 'return_empty')]


def test_legacy_four_segment_unchanged():
    assert plan_release_text(dict(q_start=Q, q_release=None)) == '\n返回同一组 q_start；释放包络已检查。'


def test_tool_down_release_unchanged():
    text = plan_release_text(dict(q_start=Q, q_release=R, release_pose=dict(mode='TOOL_DOWN_SAME_POSITION')))
    assert text.startswith('\n带载返回到释放位姿（吸具朝下、吸具位置不变）q_release（°）') and '下一轮从这里观测和规划' in text


def test_separate_without_return_to():
    policy = dict(mode='OBSERVATION_RELEASE_SEPARATE', withdraw='NONE', stages=['approach', 'contact', 'detach', 'transfer', 'return_empty'])
    text = plan_release_text(dict(q_start=Q, q_release=R, release_pose=dict(), cycle_structure=policy, segments=segments()))
    assert '带载转运到释放点 q_release（°）[20.0, 40.0, -100.0, 150.0, 60.0, 10.0]，在此释放' in text
    assert '不退离' in text and '空载返回本轮 q_start（°）[90.0, 60.0, -110.0, 30.0, 90.0, -87.0]' in text
    assert '吸具朝下、吸具位置不变' not in text and '下一轮从这里观测' not in text and '经过观测姿态' not in text


def test_separate_with_withdraw_return_to_and_observation_via():
    policy = dict(mode='OBSERVATION_RELEASE_SEPARATE', return_to='OBSERVATION_START_KEEP_J1',
                  stages=['approach', 'contact', 'detach', 'transfer', 'withdraw', 'return_empty'])
    plan = dict(q_start=Q, q_release=R, release_pose=dict(), cycle_structure=policy, q_return=RET, segments=segments(via=RET))
    text = plan_release_text(plan)
    assert '释放后退离' in text
    assert '空载返回 q_return（°）[91.0, 60.0, -110.0, 30.0, 90.0, -87.3]（观测姿态，J1 保持本轮）' in text
    assert '接近先经过观测姿态' in text
    # a via that is not the observation pose is not called one
    plan['segments'] = segments(via=R)
    assert '接近先经过观测姿态' not in plan_release_text(plan)


def test_start_release_separate_unchanged():
    policy = dict(mode='START_RELEASE_SEPARATE', stages=['approach', 'contact', 'detach', 'transfer', 'withdraw', 'return_empty'])
    text = plan_release_text(dict(q_start=Q, q_release=R, cycle_structure=policy))
    assert text.startswith('\n带载转运到释放点 q_release（°）') and '释放后退离并空载返回 q_start' in text
