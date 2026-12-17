# 2026-12-17 start check taken out (user "去掉“起点检查”")

Field job 8fc154b3 (tree 20261217-86fb39c, Gemini 335L, pump off): the three top-layer cartons ran; round 4 (second
layer, carton 1) was PLAN_READY, then refused before any motion:

| check | host time | live vs plan start | result |
|---|---|---|---|
| job `start_before_execute` | 6558.33 s | 0.015 deg | PASS, no replan |
| cycle `start_joint_check` | 6558.83 s | 0.018 deg | PASS |
| execution process submit | 6559.00 s | > 0.02 deg | START_CHANGED_REPLAN_REQUIRED, job ended |

The arm was still settling after the empty return (J2 0.05 deg above its goal at the frame, then hunting back; the
arrival rule LAST_COMMAND_SENT_TRACKING of 12-14 ends a segment at its last command). Rounds 2-3 had settled (0-0.003 deg).

Change (explicit, `start_joint_check: DISABLED_BY_USER` + `start_joint_check_basis`; absent = unchanged):
- `continuous/job.py`: `config_issues` accepts DISABLED_BY_USER with a basis (was always refused, AGENTS 11-16 s.6);
  `start_pass_limit`: the job's live start (`_live_start`), the RELEASE_POSE_DIRECT decision and the 6d start item
  start a plan as planned within the 0.5 deg hard cap instead of the 0.02 deg tolerance (no wait, no replan).
- The cycle (`cycle.start`) and the execution process (`engine.submit`) already skip the tolerance under
  DISABLED_BY_USER and keep the hard cap; the execution process still needs fresh, enabled, alarm-free feedback at
  rest by velocity (0.5 deg/s).
- Variants `single_carton.field_obsR_20261217_no_start_check{,_gemini335l,_gemini335l.calib-*}.json` = the
  20261216 fast_cycle files + the two keys (`make_variant.py DIR`).

Tests: `tests/test_no_start_check_20261217.py` + continuous job / recheck-off / direct-next sets, 74 passed.
`test_single_carton_pre_execute.py` (3) and `test_single_carton_safety_start.py` (1) fail identically on 86fb39c
without this change (pre-existing). Physical acceptance NOT_RUN.
