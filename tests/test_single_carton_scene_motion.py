"""Plan playback and live following in the 3D simulation view (user request 2026-11-29:
"规划出的路径可以在仿真环境中查看 ... 真机运行时，仿真也同步运行"). Display only."""
import os
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import scene_motion as M


class Model:
    """Flange = translation by the first three joints; TCP 0.1 m further along +Z."""
    world_from_base = np.eye(4)

    def frames(self, q):
        T = np.eye(4); T[:3, 3] = np.asarray(q, float)[:3]; return {'link_6': T}

    def tcp(self, q):
        T = self.frames(q)['link_6'].copy(); T[2, 3] += .1; return T


def segment(stage, a, b, duration, n=21):
    q0, q1 = np.asarray(a, float), np.asarray(b, float)
    points = [dict(t=duration * k / (n - 1), q=(q0 + (q1 - q0) * k / (n - 1)).tolist()) for k in range(n)]
    return dict(stage=stage, package=dict(prepared=dict(points=points, send_duration_s=duration)))


Q0 = [0., 0, 0, 0, 0, 0]; QP = [.4, 0, 0, 0, 0, 0]; QC = [.5, 0, 0, 0, 0, 0]; QD = [.5, 0, .2, 0, 0, 0]; QR = [0., .5, .2, 0, 0, 0]


def plan(separate=False):
    rest = np.eye(4); rest[:3, 3] = [.5, 0, -.2]
    attachment = np.eye(4); attachment[:3, 3] = [0, 0, -.2]            # carton centre 0.2 m under the flange
    if separate:
        segments = [segment('approach', Q0, QP, 4.), segment('contact', QP, QC, 1.), segment('detach', QC, QD, 2.),
                    segment('transfer', QD, QR, 5.), segment('withdraw', QR, [0, .5, .3, 0, 0, 0], 1.),
                    segment('return_empty', [0, .5, .3, 0, 0, 0], Q0, 5.)]
    else:
        segments = [segment('approach', Q0, QP, 4.), segment('contact', QP, QC, 1.), segment('detach', QC, QD, 2.),
                    segment('return', QD, Q0, 5.)]
    return dict(segments=segments, q_start=Q0, target=dict(id='box-7', detection_index=7, pose=rest.tolist(), size_m=[.2, .15, .1]),
                binding=dict(physical_cycle=dict(attachment=attachment.tolist())))


def manager(p, cycle=None, holding=False, **kw):
    return SimpleNamespace(plan=p, reset=None, cycle=cycle, vacuum=SimpleNamespace(holding=holding), phase='PLAN_READY', **kw)


def cycle(p, state, q=None, sent=0, total=0, dry_run=None, active=None, error=None):
    feedback = None if q is None else dict(actual_q=list(q), command_q=list(q), sent_points=sent, total_points=total, tracking_error_rad=error)
    return SimpleNamespace(plan=p, state=state, dry_run=dry_run, last_feedback=feedback,
                           active=state not in ('COMPLETE', 'FAILED', 'CANCELLED', 'STOP_UNCONFIRMED', 'IDLE', 'PLAN_READY') if active is None else active)


def test_timeline_replays_the_sent_points_with_display_pauses():
    p = plan(); t = M.PlanTimeline(p, Model())
    assert np.isclose(t.total, 12. + 2 * M.DISPLAY_PAUSE_S) and np.isclose(t.motion_s, 12.)
    assert [e['kind'] for e in t.entries] == ['move', 'move', 'vacuum', 'move', 'move', 'release']
    np.testing.assert_allclose(t.q(2.), [.2, 0, 0, 0, 0, 0], atol=1e-12)          # half of the approach
    np.testing.assert_allclose(t.q(5.5), QC, atol=1e-12)                            # held during the vacuum pause
    np.testing.assert_allclose(t.q(6. + 1.), [.5, 0, .1, 0, 0, 0], atol=1e-12)     # half of the detach
    np.testing.assert_allclose(t.q(1e9), Q0, atol=1e-12)
    assert '接近' in t.label(1.) and '建立真空' in t.label(5.5) and '释放' in t.label(t.total)
    # TCP traces follow model.tcp of the sent points.
    assert [x['stage'] for x in t.traces] == ['approach', 'contact', 'detach', 'return']
    np.testing.assert_allclose(t.traces[0]['xyz'][0], [0, 0, .1]); np.testing.assert_allclose(t.traces[0]['xyz'][-1], [.4, 0, .1])


def test_timeline_carton_rests_rides_the_tool_and_stays_where_released():
    p = plan(); t = M.PlanTimeline(p, Model())
    state, pose = t.carton_pose(3.); assert state == 'rest'; np.testing.assert_allclose(pose[:3, 3], [.5, 0, -.2])
    state, pose = t.carton_pose(5.5); assert state == 'rest'                        # vacuum being established
    state, pose = t.carton_pose(7.); assert state == 'carried'; np.testing.assert_allclose(pose[:3, 3], [.5, 0, -.1])
    state, pose = t.carton_pose(13.5); assert state == 'carried'; np.testing.assert_allclose(pose[:3, 3], [0, 0, -.2])   # release pause
    state, pose = t.carton_pose(t.total); assert state == 'released'; np.testing.assert_allclose(pose[:3, 3], [0, 0, -.2])
    # START_RELEASE_SEPARATE: released at the transfer end, the withdraw and return run empty.
    s = M.PlanTimeline(plan(separate=True), Model())
    assert [e['kind'] for e in s.entries] == ['move', 'move', 'vacuum', 'move', 'move', 'release', 'move', 'move']
    state, pose = s.carton_pose(s.total - 1.); assert state == 'released'; np.testing.assert_allclose(pose[:3, 3], [0, .5, 0.])
    # A plan without a target (reset / move) has no carton and no pause.
    r = M.PlanTimeline(dict(segments=[segment('reset', QD, Q0, 3.)], kind='RESET'), Model(), 'reset')
    assert r.carton is None and np.isclose(r.total, 3.) and r.carton_pose(1.) == (None, None)


def test_playback_plays_pauses_seeks_and_ends():
    now = [100.]; d = M.MotionDisplay(Model(), clock=lambda: now[0]); m = manager(plan())
    live = (np.asarray(Q0, float), '实测关节')
    f = d.frame(m, live)
    assert not f['playback'] and f['carton'] is None and f['hide_box'] is None and len(f['traces']) == 4 and '计划路径' in f['lines'][0]
    np.testing.assert_allclose(f['robot_q'], Q0)
    d.play(); now[0] += 2.; f = d.frame(m, live)
    assert f['playback'] and f['source'] == '规划回放' and np.isclose(d.t, 2.)
    np.testing.assert_allclose(f['robot_q'], [.2, 0, 0, 0, 0, 0], atol=1e-12)
    assert f['ghost_q'] is not None and f['live_source'] == '实测关节'            # the measured pose stays visible
    assert f['carton'][0] == 'rest' and f['hide_box'] == 'box-7' and f['current'] == 0 and '不是机器人反馈' in f['lines'][0]
    np.testing.assert_allclose(f['marker'], [.2, 0, .1], atol=1e-9)
    d.speed = 4.; now[0] += 1.25; f = d.frame(m, live)                               # 2 + 5 = 7 s: carried
    assert np.isclose(d.t, 7.) and f['carton'][0] == 'carried'; np.testing.assert_allclose(f['carton'][1][:3, 3], [.5, 0, -.1], atol=1e-9)
    d.pause(); now[0] += 50.; f = d.frame(m, live); assert np.isclose(d.t, 7.) and '已暂停' in f['lines'][0]
    d.seek(0.); f = d.frame(m, live); assert f['ghost_q'] is None                    # same pose as the measured one: no ghost
    d.play(); now[0] += 1e4; f = d.frame(m, live)
    assert not d.playing and np.isclose(d.t, d.timeline.total) and f['carton'][0] == 'released'
    d.play(); assert d.t == 0.                                                       # play at the end restarts
    d.stop(); f = d.frame(m, live); assert not f['playback'] and f['ghost_q'] is None


def test_playback_ends_when_the_plan_changes_or_the_robot_executes():
    d = M.MotionDisplay(Model(), clock=lambda: 0.); p = plan(); m = manager(p); live = (np.asarray(Q0, float), '实测关节')
    with pytest.raises(ValueError): d.play()                                         # nothing planned yet
    d.frame(m, live); d.play(); assert d.mode == 'PLAYBACK'
    m.cycle = cycle(p, 'APPROACH', q=[.1, 0, 0, 0, 0, 0], sent=5, total=20)
    f = d.frame(m, live)
    assert d.mode == 'LIVE' and not f['playback'] and f['source'] == '实测关节（执行反馈）'
    np.testing.assert_allclose(f['robot_q'], [.1, 0, 0, 0, 0, 0])
    m.cycle = None; d.play(); m.plan = plan(); d.frame(m, live); assert d.mode == 'LIVE' and d.timeline.plan is m.plan
    d.play(); m.plan = None; f = d.frame(m, live); assert d.mode == 'LIVE' and d.timeline is None and f['traces'] == []


def test_live_carton_follows_the_cycle_and_never_moves_on_a_dry_run():
    d = M.MotionDisplay(Model()); p = plan(); live = (None, '无关节数据')
    m = manager(p, cycle(p, 'APPROACH', q=[.2, 0, 0, 0, 0, 0], sent=10, total=20, error=[.001] * 6))
    f = d.frame(m, live)
    assert f['carton'] is None and f['hide_box'] is None and f['current'] == 0 and '真机同步' in f['lines'][0] and '50%' in f['lines'][0]
    np.testing.assert_allclose(f['marker'], [.2, 0, .1], atol=1e-9)                 # command progress on the planned trace
    m.cycle = cycle(p, 'ESTABLISH_VACUUM', q=QC); m.vacuum.holding = True
    assert d.frame(m, live)['carton'] is None                                        # not confirmed: the carton stays at rest
    m.cycle = cycle(p, 'DETACH', q=[.5, 0, .1, 0, 0, 0], sent=1, total=2)
    f = d.frame(m, live); assert f['carton'][0] == 'carried' and f['hide_box'] == 'box-7'
    np.testing.assert_allclose(f['carton'][1][:3, 3], [.5, 0, -.1], atol=1e-12)
    m.cycle = cycle(p, 'RETURN_LOADED', q=[.2, 0, .2, 0, 0, 0], sent=1, total=2)
    f = d.frame(m, live); np.testing.assert_allclose(f['carton'][1][:3, 3], [.2, 0, 0.], atol=1e-12); assert len(f['trail']) >= 3
    # A stop never releases: the carton stays on the tool while the holding flag is set.
    m.cycle = cycle(p, 'FAILED', q=[.2, 0, .2, 0, 0, 0])
    f = d.frame(m, (np.array([.2, 0, .2, 0, 0, 0]), '实测关节')); assert f['carton'][0] == 'carried'
    # Pressure-confirmed release: the carton stays where it was let go.
    m.cycle = cycle(p, 'RELEASE', q=Q0); d.frame(m, live)
    m.cycle = cycle(p, 'COMPLETE', q=Q0); m.vacuum.holding = False
    f = d.frame(m, (np.array([.3, .3, .3, 0, 0, 0]), '实测关节'))
    assert f['carton'][0] == 'released'; np.testing.assert_allclose(f['carton'][1][:3, 3], [0, 0, -.2], atol=1e-12)
    # Dry run (no vacuum): the carton is never drawn on the tool.
    d = M.MotionDisplay(Model()); m = manager(p, cycle(p, 'DETACH', q=QD, dry_run=dict(mode='FULL_TRAJECTORY_NO_VACUUM')))
    f = d.frame(m, live); assert f['carton'] is None and '空载演练' in f['lines'][0]
    # Another task's cycle object is not this plan's execution.
    d = M.MotionDisplay(Model()); m = manager(p, cycle(plan(), 'DETACH', q=QD), holding=True)
    f = d.frame(m, live); assert f['carton'] is None and f['current'] is None


def test_reset_plan_is_shown_and_kept_while_it_executes():
    d = M.MotionDisplay(Model()); p = plan(); m = manager(p); live = (np.asarray(QD, float), '实测关节')
    m.reset = dict(kind='RESET', segments=[segment('reset', QD, Q0, 3.)])
    f = d.frame(m, live); assert d.timeline.kind == 'reset' and len(f['traces']) == 1 and f['carton'] is None and '复位' in f['lines'][0]
    m.reset = None; m.plan = None; m.phase = 'RESETTING'
    f = d.frame(m, live); assert d.timeline is not None and d.timeline.kind == 'reset' and '执行中' in f['lines'][0]
    m.phase = 'RESET_AT_START'; d.frame(m, live); assert d.timeline is None


def test_decor_geoms_and_hidden_target_box():
    from unloading_sim.workbench.single_carton import scene_gpu as G
    d = M.MotionDisplay(Model(), clock=lambda: 0.); m = manager(plan()); live = (np.asarray(Q0, float), '实测关节')
    d.frame(m, live); d.seek(7.); f = d.frame(m, live)
    decor = G.motion_decor(f)
    kinds = [x[0] for x in decor]
    assert kinds[0] == 'box' and kinds.count('line') >= 4 and kinds[-1] == 'sphere'
    np.testing.assert_allclose(decor[0][1][:3, 3], [.5, 0, -.1], atol=1e-9); np.testing.assert_allclose(decor[0][2], [.1, .075, .05])
    assert [x[0] for x in G.motion_decor(f, show_path=False)] == ['box']
    P = np.eye(4).tolist()
    boxes = SimpleNamespace(scene=None, boxes=[dict(id='box-7', pose=P, size_m=[.1] * 3), dict(id='box-8', pose=P, size_m=[.1] * 3)])
    assert [o[0] for o in G.task_objects(boxes)] == ['box-7', 'box-8'] and [o[0] for o in G.task_objects(boxes, 'box-7')] == ['box-8']
    # The display model carries a hidden second robot for the measured pose during a playback.
    model = G.DisplayModel(None, None); T = np.eye(4); T[:3, 3] = [.1, .2, .3]
    model.set_robot({'link_3': T}, ghost=True)
    np.testing.assert_allclose(model.data.mocap_pos[model.ghost_mocap['link_3']], [.1, .2, .3])
    np.testing.assert_allclose(model.data.mocap_pos[model.ghost_mocap['link_1']], [0, 0, -50])
    assert model.data.mocap_pos[model.mocap['link_3']][2] != .3
    if not G.gpu_available(): return
    import mujoco
    r = G.GpuRenderer(model.model); camera = mujoco.MjvCamera(); camera.lookat[:] = [.3, 0, 0]; camera.distance = 2.
    try:
        plain = r.render(model.model, model.data, camera, 320, 240); n = r.scene.ngeom
        drawn = r.render(model.model, model.data, camera, 320, 240, decor)
        assert r.scene.ngeom == n + len(decor) and np.any(plain != drawn)
    finally:
        r.close()


@pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='Tk needs a display')
def test_playback_bar_drives_the_motion():
    import tkinter as tk
    from unloading_sim.workbench.single_carton.scene_view import PlaybackBar
    root = tk.Tk()
    try:
        now = [0.]; d = M.MotionDisplay(Model(), clock=lambda: now[0]); m = manager(plan()); changes = []
        bar = PlaybackBar(root, d, lambda: changes.append(1)); bar.pack(); root.update()
        assert str(bar.play_button.cget('state')) == 'disabled' and '无计划' in bar.text.get()
        d.frame(m, (np.asarray(Q0, float), '实测关节')); bar.sync()
        assert str(bar.play_button.cget('state')) == 'normal' and str(bar.live_button.cget('state')) == 'disabled'
        bar.toggle(); assert d.mode == 'PLAYBACK' and d.playing and changes
        now[0] += 3.; d.advance(); bar.sync(); assert '暂停' in bar.play_button.cget('text') and np.isclose(bar.position.get(), 3.)
        bar.toggle(); assert not d.playing; bar.sync(); assert '继续' in bar.play_button.cget('text')
        bar.seek('7.0'); assert np.isclose(d.t, 7.) and not d.playing
        bar.speed.set('×4'); bar.set_speed(); assert d.speed == 4.
        bar.live(); bar.sync(); assert d.mode == 'LIVE' and str(bar.live_button.cget('state')) == 'disabled'
    finally:
        root.destroy()
