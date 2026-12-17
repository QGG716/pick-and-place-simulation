"""User decision 2026-12-17 "去掉“起点检查”" (field job 8fc154b3 of tree 20261217-86fb39c: the second-layer carton was
planned, the job's start check saw 0.015 deg, the arm still settling after the return drifted past 0.02 deg before the
execution process's own check, which refused START_CHANGED_REPLAN_REQUIRED and the job ended).

start_joint_check DISABLED_BY_USER with a recorded basis is now accepted by the continuous job; the job, the cycle and
the execution process skip the 0.02 deg tolerance and keep the 0.5 deg hard cap. Fakes only; physical acceptance NOT_RUN."""
from __future__ import annotations

import numpy as np

from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.controlled.start_policy import start_limits
from unloading_sim.workbench.single_carton.config import start_joint_check
from test_continuous_job import config
from test_recheck_off_pool_nodepth_stationary_20261214 import _start_job

BASIS = 'user decision 2026-12-17 "去掉“起点检查”" (test)'


def _disable(c):
    c['start_joint_check'] = 'DISABLED_BY_USER'
    c['start_joint_check_basis'] = BASIS
    return c


def test_disabled_needs_its_basis_in_a_continuous_job(tmp_path):
    c = config(tmp_path); c['start_joint_check'] = 'DISABLED_BY_USER'
    assert any('START_JOINT_CHECK_MUST_BE_ENABLED' in e for e in J.config_issues(c))
    assert J.config_issues(_disable(config(tmp_path))) == []


def test_pass_limit_is_the_hard_cap_only_when_disabled(tmp_path):
    enabled = start_joint_check(dict(start_joint_tolerance_deg=0.02, start_joint_tolerance_basis='b'))
    disabled = start_joint_check(_disable(dict(start_joint_tolerance_deg=0.02, start_joint_tolerance_basis='b')))
    for policy, expected in ((enabled, 0.02), (disabled, 0.5)):
        tolerance, cap = start_limits(policy)
        assert np.isclose(np.rad2deg(J.start_pass_limit(policy, tolerance, cap)), expected)


def _disabled_job(tmp_path, offset):
    j, plan = _start_job(tmp_path, offset)
    _disable(j.config)
    return j, plan


def test_a_settling_arm_starts_as_planned_without_waiting_or_replanning(tmp_path):
    # Job 8fc154b3: 0.015 deg rising past 0.02 deg while the arm still converged after the return.
    j, plan = _disabled_job(tmp_path, lambda t: 0.015 + 0.01 * t)
    start = j._live_start(plan, j.clock() + 5.)
    assert start['action'] == 'NONE' and start['status'] == 'PASS' and start['waited_s'] < 0.2
    j, plan = _disabled_job(tmp_path, lambda t: 0.3)
    assert j._live_start(plan, j.clock() + 5.)['action'] == 'NONE'


def test_the_hard_cap_still_ends_the_batch(tmp_path):
    j, plan = _disabled_job(tmp_path, lambda t: 0.6)
    assert j._live_start(plan, j.clock() + 5.)['reason'] == 'START_OFFSET_HARD_CAP'
