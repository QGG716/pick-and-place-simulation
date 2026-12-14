"""User decision 2026-12-14 "目前都在没有开真空泵的条件下来测试运动规划，所以把'三轮吸附未确认而停止'的条件去掉"
(field job f496bca5, pump off: three rounds GRIP_PRESSURE_TIMEOUT ended the job GRIP_FAILED_REPEATEDLY before the bottom
layer): continuous_job.grip_failed_streak - consecutive grip-failed rounds no longer end the job, every completed round
counts toward the box count. Absent = unchanged. Fakes only; physical acceptance NOT_RUN."""
from __future__ import annotations

import pytest

from unloading_sim.workbench.continuous import job as J
from test_grip_failed_skip_right_tie_20261207 import GripFailManager, _job, _settings, _two
from test_grip_retry_recheck_20261211 import RETRY

STREAK = dict(mode=J.GRIP_FAILED_STREAK_MODE, basis='user decision 2026-12-14 "把三轮吸附未确认而停止的条件去掉"')


def test_the_switch_is_explicit_and_validated(tmp_path):
    assert 'grip_failed_streak' not in _settings(tmp_path)
    assert _settings(tmp_path, grip_failed_streak=STREAK)['grip_failed_streak'] == STREAK
    for bad in (dict(STREAK, mode='OFF'), dict(STREAK, basis=' '), dict(STREAK, extra=1), 'NO_STOP'):
        with pytest.raises(ValueError, match='CONTINUOUS_GRIP_FAILED_STREAK_INVALID'):
            _settings(tmp_path, grip_failed_streak=bad)


def test_without_the_switch_three_failures_still_end_the_job(tmp_path, monkeypatch):
    m = GripFailManager([(_two(), [], 2)] * 5, fail={1, 2, 3, 4, 5})
    j, _, _ = _job(tmp_path, m, monkeypatch, grip_failed_target=RETRY, max_cartons=5)
    j.start(); j.thread.join(5)
    status = j.status()
    assert status['end']['reason'] == 'GRIP_FAILED_REPEATEDLY' and status['grip_failed_rounds'] == 3


def test_with_the_switch_failures_go_on_until_the_box_count(tmp_path, monkeypatch):
    m = GripFailManager([(_two(), [], 2)] * 6, fail={1, 2, 3, 4, 5, 6})
    j, _, _ = _job(tmp_path, m, monkeypatch, grip_failed_target=RETRY, max_cartons=5, grip_failed_streak=STREAK)
    j.start(); j.thread.join(5)
    status = j.status()
    assert status['end']['reason'] == 'CARTON_COUNT_REACHED', status['end']
    assert status['grip_failed_rounds'] == 5 and len(status['rounds']) == 5
    assert status['completed'] == 0                     # the record still counts only confirmed cartons


def test_with_the_switch_confirmed_and_failed_rounds_both_count(tmp_path, monkeypatch):
    m = GripFailManager([(_two(), [], 2)] * 4, fail={1, 3})
    j, _, _ = _job(tmp_path, m, monkeypatch, grip_failed_target=RETRY, max_cartons=3, grip_failed_streak=STREAK)
    j.start(); j.thread.join(5)
    status = j.status()
    assert status['end']['reason'] == 'CARTON_COUNT_REACHED' and len(status['rounds']) == 3 and status['completed'] == 1


def test_the_field_variant_writes_the_code_mode():
    import importlib.util, json
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location('mv', root / 'docs/evidence/20261213_eight_carton/make_variants.py')
    mv = importlib.util.module_from_spec(spec); spec.loader.exec_module(mv)
    c = mv.nostop(dict(continuous_job=dict(receiver_clearing=dict(mode='OPERATOR_CONFIRM_EACH', basis='b'))))
    s = J.settings(dict(c, record_root='/tmp'))
    assert s['grip_failed_streak']['mode'] == J.GRIP_FAILED_STREAK_MODE
