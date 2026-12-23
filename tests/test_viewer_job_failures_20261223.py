"""Failure viewer (user 2026-12-23 "把失败做到三维查看器里"): cartons left out before the search, goals out of reach, joint limits."""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
import view_field_failures_in_sim as V  # noqa: E402
import viewer_failure_paths as FP  # noqa: E402


def test_carton_refused_by_the_layer_preparation_says_why(tmp_path):
    (tmp_path/'geometry.json').write_text(json.dumps(dict(boxes=[dict(id='f-carton-0', detection_index=0), dict(id='f-carton-1', detection_index=1)])))
    margins = [dict(face='top', bottom_extension_m=.0484, remaining_m=-.0049)]
    rows = [dict(index=0, rejected='REOBSERVE_BOTTOM_ENVELOPE_CONSUMES_RELEASE_GAP', margins=margins), dict(index=1)]
    (tmp_path/'events.jsonl').write_text(json.dumps(dict(kind='field_layer_preparation', targets=rows)) + '\n')
    reasons, _ = V.target_failures(tmp_path, ['f-carton-0', 'f-carton-1'])
    assert '48.4 mm' in reasons['f-carton-0'][0] and '4.9 mm' in reasons['f-carton-0'][0] and '没有搜索' in reasons['f-carton-0'][0]
    assert not reasons.get('f-carton-1')


def test_goal_out_of_reach_is_a_line_with_its_excess(tmp_path):
    np.save(tmp_path/'contact-probe-path.npy', np.array([[0.]*6, [.1]*6]))
    for record in ('detach', 'detach-vertical_full_height'):
        (tmp_path/f'{record}-beyond-reach.json').write_text(json.dumps(dict(status='GOAL_BEYOND_ARM_EXTENSION', record=record, excess_m=.115)))
    views = FP._beyond_reach_views(tmp_path, {})
    assert {v['profile'] for v in views} == {'outward', 'vertical_full_height'}
    assert all('115 mm' in v['short'] and np.allclose(v['path'], [[.1]*6]) for v in views)


def test_a_trial_step_past_a_limit_is_reported_as_the_limit():
    """The official model raises outside its limits; the display line must name the joint, not fail."""
    def frames(q):
        T = np.eye(4); T[:3, 3] = q[:3]; c, s = np.cos(q[3:]), np.sin(q[3:])
        T[:3, :3] = (np.array([[1, 0, 0], [0, c[0], -s[0]], [0, s[0], c[0]]]) @ np.array([[c[1], 0, s[1]], [0, 1, 0], [-s[1], 0, c[1]]])
                     @ np.array([[c[2], -s[2], 0], [s[2], c[2], 0], [0, 0, 1]]))
        return dict(link_6=T)

    def tcp(q):
        if np.max(np.abs(q)) > .05: raise ValueError('Measured or replay joints exceed official URDF limits')
        return frames(np.asarray(q, float))['link_6']
    model = SimpleNamespace(robot=SimpleNamespace(named_link_frames=frames), world_from_base=np.eye(4), tool=SimpleNamespace(matrix=np.eye(4)), tcp=tcp)
    goal = np.eye(4); goal[0, 3] = .1
    _, r = FP.line_reach(model, ([-.05]*6, [.05]*6), [0.]*6, goal)
    assert r['why'] == 'LIMIT' and r['joint'] == 1 and abs(r['done_m'] - .05) < .003
