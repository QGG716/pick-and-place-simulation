# December 26: every carton of a whole job planned below 4 s, not only the first of a view (resident_upkeep default off)

User: all 11 cartons of field job f5c2731f within 4 s. Single-carton replays hid what a running job costs: replayed in the field's order, 5 of the 11 took 4.0-9.7 s.
- Measure with `tools/replay_job_planning.py JOB --config CONFIG --output OUT`: both planning processes kept for the whole job, record-only audits running, batch heads and in-batch successors. Do not judge planning speed from single first cartons.
- `resident_upkeep: {mode: OUTSIDE_PLANNING, basis}`: no automatic garbage collection while planning (30 s limit), record-only audits wait while their process plans, the planning process loads the layout of a new height when the observation is taken. Same checks and records.
- Without a switch, same results: lift mechanism files parsed again only after a change, batched kinematics in the side-step detach, float arrays recognised in C, the registered scene named by its SHA-256 in the audit fingerprint.
- Whole-job replays and test runs fill the disk (400 MB and several GB of pytest folders each); at 0 bytes free they fail with rc 120. Delete them after use.
- `tools/planning_speed_config.py CONFIG OUTPUT` switches it on. `python_switch_interval_s` made no difference.
Offline, 5 whole-job replays, 55 plans: 2.4-3.6 s (before: up to 9.7 s), all 44 sent paths bit-identical, record-only audits complete and unchanged. Evidence: `docs/evidence/20261226_job_planning/README.md`. Physical acceptance NOT_RUN.

# December 26: native checks read the uploaded scene's own tables; planning below 4 s (options default off)

User: every carton planned within 4 s. Each native request rebuilt the scene (33 000 permitted pairs, a list of 780 000 body pairs, 0.15-0.2 s) before its first state.
- `compact_check_context: {basis}`: static solids built once per uploaded scene, permissions and limits looked up by class of pair, the empty return sent as `scene_delta`. Same pairs, limits, exemptions and samples; a start state that does not pass is judged again by the full path. Validate and Pilz requests only. Needs native `compact_check_context_v1` / `compact_scene_delta_v1` (prefix `install/moveit-dev32`).
- `tools/planning_speed_config.py CONFIG OUTPUT` switches it on with `adaptive_near_pairs` and `binding_track_reuse`.
- After native changes run `tools/check_compact_context.py` (FULL against COMPACT on saved requests) and `m710_clearance_test compact`.
- Python work is the bottleneck now (one interpreter lock): more overlap made plans slower (detach planned beside the contact's send grid: +0.3 s, removed).
Offline, 13 first cartons x 3: 4.5-8.7 s -> 2.2-4.0 s, sent paths bit-identical; warm in-batch successors 3.4-3.6 s, the first one after a lift height change 4.8-5.3 s. Evidence: `docs/evidence/20261226_compact_context/README.md`. Physical acceptance NOT_RUN.

# December 26: only the close pairs are measured again in the adaptive audit (options default off)

Field job f5c2731f unloaded 11 cartons; its planning wait was all at the first carton of each view (6.9-24.2 s). Where the carton travels along a neighbour, one or two pairs failed the skip proof at almost every sample and the complete check of all 780 000 pairs was repeated (2007 times, 10.5 s, in one chunk).
- `adaptive_near_pairs: {within_m, basis}`: pairs within `within_m` of their limit keep their own exact anchor and are measured again one by one; any finding runs the complete check, which decides. Same samples, limits, exemptions. Needs native `adaptive_near_pairs_v1` (prefix `install/moveit-dev31`) and `adaptive_constraints: PER_BODY`.
- `tools/planning_speed_config.py CONFIG OUTPUT` switches it on (50 mm) and removes `transfer_line_coarse_check`, now slower than the line check it precedes (same verdicts).
- Cutting long audits into more chunks does not help: the hard samples sit in one short stretch.
Offline, three first cartons: 31.2 -> 12.2 s, 15.3 -> 10.9 s, 13.3 -> 9.5 s, sent paths bit-identical. Evidence: `docs/evidence/20261226_near_pairs/README.md`. Physical acceptance NOT_RUN.

# December 23: own-surface growth stops at the matched carton type; wait for a slightly late next plan (options default off)

Field job 8cca53b0 stopped on the fourth-layer left carton: its envelope bottom was 61 mm below the measured bottom, so the release gap was gone before any search. The own-surface growth follows depth-connected returns and ran over the seam onto the coplanar front of the carton below (154 of 158 field frames; later support planes usually hid it).
- `carton_types.own_surface_growth: WITHIN_THE_MATCHED_TYPES`: with both face spans matched, a surface running past the longest matching edge is not evidence for that edge; the type bound is used. Growth within the type, or without a certain type, is unchanged.
- `layered_pick.wait_for_late_plan`: after a confirmed release the arm rests at the release pose until the in-batch plan's own 20 s deadline instead of returning and dropping the plan.
- Launchers must export `OPENBLAS_NUM_THREADS=1` before Python starts: unset, the idle workbench window used 3.2 cores. Offline replays always set it. Do not run more than 4 replays or test files at once while the workbench is open: the kernel OOM killer took its planning process.
Evidence: `docs/evidence/20261223_surface_growth_and_late_plan/README.md`. Physical acceptance NOT_RUN.

# December 23: merged masks split at top-face height steps; empty return through a via; why the next carton was not direct (options default off)

Three field jobs (9a2843e6, 9e6135f5, cb22a3de) stopped on one mask over a fourth-layer carton and the fifth-layer cartons beside it, 0.12 m lower. One advance plan ran out of its 20 s because the empty return passed a side panel at 1.497 mm (1.5 required) and the same return was checked again for every pull profile.
- `geometry.stacked_mask_split.top_steps: SPLIT_AT_TOP_FACE_HEIGHT_STEPS`: separate upward faces at least 5 cm apart in height become separate detections; the highest keeps the index. Cartons of one height in one mask are not split.
- `layered_pick.empty_return_via`: a refused straight return tries three one-via returns with the unchanged checks and clearance. A release refused once is not checked again for another pull of the same grip.
- `tools/viewer_continuity.py` (display only): the failure viewer lists the next carton as 没接上 with the reason the arm went back first.
Evidence: `docs/evidence/20261223_merged_mask_and_empty_return/README.md`. Physical acceptance NOT_RUN.

# December 23: partly seen cartons take the type height; carried carton vs scissor lift and cross belts exempt (options default off)

Field job aa31c423 round 3 dropped all three fourth-layer cartons (210 x 138 x 113 mm) before any search: the fronts ran out of the image (35 / 67 / 95 mm seen), the top length was wrongly flagged as cut so two cartons matched the 168 mm type, and the release height used the seen front. After that fix two envelopes still overlapped the CAD cross belts 12-18 mm at rest.
- `geometry.image_border_policy.partly_seen_carton: WHOLE_TOP_FACE_GIVES_THE_TYPE_HEIGHT`: a top face whose two whole spans match types of one single height gives the carton height when the side is seen shorter by more than the tolerance. Never guess when the matching types differ in height (168 x 131 fits 113 and 233).
- `payload_neighbour_contact.lift_layout_basis` (user decision): at rest and in the detach only, the carried carton may overlap layout roles LIFT_TOP / LIFT_INTERIOR, record only. Robot, tool, cups, transfer and release keep every rule; inclined belt and fixed frame are not exempt. Needs native `payload_neighbour_lift_layout_v1` (prefix `install/moveit-dev30`).
Offline at the original position all three cartons plan. Evidence: `docs/evidence/20261223_partly_seen_carton/README.md`. Physical acceptance NOT_RUN.

# December 23: carton height ran over the seam onto the lower carton; upper-arm gate for top grips (options default off)

Field job 5d3df01b round 4 found no plan for either carton. Their fronts are coplanar with the carton below and the masks reach the image bottom, so 168 mm cartons measured 205 / 230 mm high: carton 0 matched no type and was dropped before search; carton 1's correct arm branch pulled free but its transfer hit neighbour blocks, and only then was a branch 92 deg from vertical tried (gate off for top grips since 2026-12-17). The earlier "stack too close" reading was not the root cause.
- `geometry.side_beyond_type_thickness_policy.clipped_by_image: CUT_AT_THE_TYPE_THICKNESS_TOO` cuts such masks too, only when both face spans match one type.
- `top_grip_upper_arm_gate.mode: APPLIED_TO_TOP_GRIP_CANDIDATES` keeps the 80 deg gate for top grips; the layered flow accepts it.
- Carton type 233 x 168 x 133 goes into the field config with the next tree. The 160 mm type stays; ties take the larger.
Offline at the original position both cartons plan; all 8 targets of the four rounds pass. Evidence: `docs/evidence/20261223_front_over_lower_carton/README.md`. Physical acceptance NOT_RUN.

# December 23: neighbour rules while a carton is pulled out (options default OFF)

User decisions 2026-12-23 "改并离线验证", "外拉时允许与邻箱接触，不再设置条件与阈值", "箱子压进下方支撑箱的相关判据也一并去掉".
adjacent_contact_policy.shared_lower_side puts a top-bound carton's plane toward the carton beside it on the side that separates them
(it was on the front or back by the sign of a 0.1-1.9 mm offset). payload_neighbour_contact NO_LIMIT: in the detach stage only, the
carried carton only, no reach and no 0.4 mm plane. payload_support_contact RECORD_ONLY was already on. Robot, tool and cups keep every
rule. Evidence: docs/evidence/20261223_neighbour_contact/README.md. Physical acceptance NOT_RUN.

# December 22: carton type against the support bound; early stop of hopeless searches (options default OFF)

User decisions 2026-12-22 "先只改箱型识别" and "另一个对话的修改，也一并加入现场树". carton_types.support_bound_match picks the type again
when the confirmed support plane shows the picked type is too tall; never from a thin measurement alone, and not when the support may
stand in front of the carton (reach toward the camera of at least the smallest type edge less the tolerance, or unknown). Only the
type record changes. planning_early_stop leaves out goals beyond the arm's extension and searches without an IK solution.
Evidence: docs/evidence/20261222_carton_type_support/README.md. Physical acceptance NOT_RUN.

# December 22: offline attempts of a field job in the 3D viewer (display only)

`tools/view_failures.sh` lists offline replays of a job's cartons after its field rounds, from `attempts.json` (job, round, dir, detection_index, label) under `outputs/field-candidate/*/` or `--attempts`. The job id must match and the replay must be of that round's observation. Display only: no planning or check changed. Refused release points, lift-then-pull legs and searches of the other face only are shown too. Physical acceptance NOT_RUN.

# December 22: why a layered search failed, in the 3D viewer (display only)

User request 2026-12-22 "把失败原因做到三维查看器里". tools/view_failures.sh opens the newest field job; per candidate it shows the
planner's own reason first (★) and the two bodies that touch. Kinematic reasons for native LIN refusals are computed for
display and are never planning results. Third-layer cause and experiments: docs/evidence/20261222_third_layer_viewer/README.md.
No planner, configuration or device change. Physical acceptance NOT_RUN.

# December 22: cartons whose front and top are not square (option default OFF)

User decision 2026-12-22 "改并离线验证". geometry.nonperpendicular_faces_policy retries only a carton refused as
MASK_MIXED_NEIGHBOR_OR_NONCUBOID, with the same samples, 6 mm and 90 % against a cuboid fitted to both faces (max 3 deg).
Evidence: docs/evidence/20261222_nonperpendicular/README.md. Third-layer planning is still NO_PLAN. Physical acceptance NOT_RUN.

# December 22: reserved top pose and faster successor planning (options default OFF)

User decisions 2026-12-22: one more top candidate, fix the failed in-batch preplans, and "落点由人清空，算法不用考虑".
top_reach_backup adds a third top pose inside the nominal reach. landing_cleared_by_operator leaves only the previous
landed carton out of the scene and requires clearing_time_s 0; no other check changes. Other options save preplan time.
See docs/evidence/20261222_successor/README.md. Offline replays only. Physical acceptance NOT_RUN.

# December 21: field layered pick at the measured stationary height

User decision 2026-12-21 “把12 月 19–21 日的所有改进都加入现场树” and “先用实测停稳高度规划，补齐两点标定和安全范围后开放自动升降”.
The lift-enabled field variants derived from cfd36ce4 use FIELD_LAYERED_PICK and LIVE_SETTLED_HEIGHT.
Only the current calibrated stationary reading is used. No automatic lift commands or simulated sweep exemptions.
Keep the manual controls, dev24, the Dec 21 alarm recovery and send timing policy. The separate 300 mm --no-lift
variant stays unchanged. See docs/evidence/20261221_layered_field/README.md for rolling handover guards, replay
limits and configuration. No physical acceptance or device operation in this change.

# December 20–21: sixth-round rolling layered simulation (offline only, options default OFF)

User task codex_task_20261220_eco65_layered_sixth_round.md on 87211bee, development branch
codex/eco65-layered-pick-20261219. Keep the fifth-round variants and evidence unchanged.
docs/evidence/20261220_layered_r6/make_variant.py generates the independent simulation flags.

- rolling_layer uses LayerSession and one isolated successor. No historical return cost is
  supplied. Compare the audited successor with an approach bound to the same endpoint.
  No extra wait for an unknown completion time. Keep the current audited return. Revalidate
  at rest after the required withdrawal, retain the previous landing and gate the loaded
  transfer. Charge corrections and return fallback to the same frozen target. A fault stops
  the session. Reobservation uses matching history only after the old batch has finished.
- strict_pose_budget intersects regions before making the concrete elbow test. Register the
  full pose, including orientation, before testing it. The 2 / 2 / 4 caps and deferred top
  retry remain shared. streamline_planning uses existing workers on the first release point
  only. Its timings are mixed. Keep it independently switchable. No veto audit was removed.
- docs/evidence/20261220_layered_r6/ records the unchanged historical success set (20/22).
  Four historical groups have 11 actions with 3 direct handovers (2 distinct pairs). 6264
  still returns for the height change. Two consecutive direct handovers are demonstrated
  only on a separate synthetic three-carton fixture. Retain inherited debug assumptions and
  record-only limits. Longitudinal drop and actual clearing remain unverified. No field,
  native, speed or device changes. Physical acceptance NOT_RUN.

# December 20: fifth-round layered offline planning and one-carton look-ahead (default OFF)

User task codex_task_20261220_eco65_layered_fifth_round.md, on 8c488107.
Six independent layered_pick flags, generated only for the simulation by
docs/evidence/20261220_layered_r5/make_variant.py. defer_first_top parks only the first
top approach_IK_NOT_FOUND precheck. Resume it at most once with the original index and
screen. compact_candidates uses projected cup intervals and a shared 2-pose, 2-receiver,
4-combination ledger. batch_lift_envelope preserves the scalar spacing and conservative
bounds. omit_lift_diagnostics suppresses only extra record-only samples. reuse_identical_audits
checks exact probe slices and policy on the same task. All veto audits remain in place.

direct_layer_pair is for the simulated LayerSession only. A staged successor starts from
the audited release or the mandatory withdrawal end. The previous landing remains during
approach and contact. An explicit detach conflict may use an empty receiver only behind
the simulated clearance gate. No global PRE_GATE_STAGES change. The cost reference uses
the same frozen frame and starting conditions. Keep the audited return or stop if stale.

Evidence docs/evidence/20261220_layered_r5/ includes controls, repeated timings and the
read-only viewer. Same 20/22, 02c15-0 awaits measurement and 17d0-3 fails detach. The
four chains retain 11 successful actions, with three direct transitions. 6264 keeps the
return before raising the lift, then YZ placement and withdrawal. Retain R4 debug and
record-only limitations. The 50 mm transverse check does not qualify the longitudinal
receiver. No field tree, hardware, firmware, native or speed changes. Physical acceptance NOT_RUN.

# December 20: fourth-round layered replay and reobservation (offline, default OFF)

User review of scissor/stack, 53f19, 6264, b310, 02c15 and 470c5. Additional layered_pick flags in
docs/evidence/20261220_layered_r4/make_variant.py. lift_stack_record_only applies only to modelled stack
components in the simulated idle sweep. Raw unknowns, the robot, and grasp / loaded / empty motion retain
their checks. refine_top_reach uses elbow and wrist offsets for the second top pose, with native checks.
refresh_hidden_top and low_belt_transfer defer stale observations instead of guessing geometry. The offline
chain may consume the next historical batch of the same job after matching removals and measured top geometry.
upper_followup_transverse is an interpretation for in-batch upper cartons, leaving upper heads longitudinal.
It uses YZ release, J1/J5 synchronization and linear withdrawal. Flags absent leaves the previous policy.

Paired 20/22 complete vs R3 13/22. 02c15-0 awaits a better bottom measurement (subsequent 43be-0 passes);
17d0-3 retains the detach rejection. Continuous 6264-1 passes on 387, 53f19-5 matches b310-1 with 12 cups.
See docs/evidence/20261220_layered_r4/README.md for the four group stops and offline assumptions. No field
tree, firmware, device I/O, speed or native changes. Physical acceptance NOT_RUN.

# December 20: third-round direct lazy poses (offline, default OFF)

User task `codex_task_20261220_layered_third_round.md`, on local second-round `e40ea7bf`.
`layered_pick.direct_lazy_poses` defaults false, takes precedence over the second-round numerical estimate.
New implementation in `layered_direct.py`: cup-group dimension intervals, a single registered TCP before exact
sealing, lazy upper front / lower top-top-front search, at most three distinct poses per frozen observation/target.
Rejected seals spend a slot. Same planner/task copies and grip faces share the ledger; a fresh benchmark session
is an independent experiment. No face grid or numerical reach estimator in this mode. Old mode remains for comparison.
Analytical wrist cross-sections are INCONCLUSIVE, never an execution permit. All native checks and motion budgets remain.

Evidence `docs/evidence/20261220_layered_r3/`: 22 main targets, 13 complete vs second-round 14; upper remains 8/8.
Regression `06e49d08-1`: new second top is 9 cups but no approach IK, old second 6 cups succeeds. Keep the new mode OFF
for field use. `06e49d08-0` retains second top 6 cups. Separate e324 preset at simulated 639 mm retains 8 cups / belt356;
main e324 still lift-blocked. Four continuous groups: 9 attempts / 5 complete. Repeated timing and full quality tables
are in the evidence folder; fewer poses does not guarantee faster complete planning (horizontal vs vertical front grip).
Viewer `tools/view_layered_review.py` includes both rounds, attempted/rejected/passed/ungenerated states and timings;
it never generates backups for display. Physical acceptance NOT_RUN. No device connection, field-tree/entry/firmware
change, speed increase, native change (dev24), or deployment.

# December 20: second-round offline layered pick and lift-only record contacts

User task `codex_task_20261220_layered_second_round.md`, with the subsequent decision “横带的碰撞，只记录，不否决”
confirmed as **lift motion only**. Branch `codex/eco65-layered-pick-20261219`, based on `ee2a7018`; native dev24 unchanged.

- `layered_pick.lift_187_record_only` and `lift_transverse_record_only` (default false) apply only to offline lift sweep:
  exact parts 187 / 356 / 387, including their `site_layout_` identities. Keep geometry and interval/sample findings;
  continue checking other moving parts and the lift interior. No new permission in any arm stage.
- `prepare_per_layer` fixes one confirmed height per measured 50 mm top band (minimum reliable bottom minus 50 mm,
  existing maximum cap). Persistent simulated board and actual new simulated end joints; fresh per-carton feedback,
  current scene and permit. Single-top-face placeholder thickness cannot supply a bottom. Effective travel bounds
  apply independently of arrival tolerance.
- `separate_preparation_budget` starts the unchanged motion budget after preparation. Cache immutable robot geometry
  and identical mechanism subintervals within one sweep, never a verdict across changed joints/world/policies.
- `second_top_reachable_max_seals` uses a bounded local URDF Jacobian estimate at approach and contact to choose the
  second top representative by seals then distance. Numerical failure is INCONCLUSIVE; complete native checks remain.
- Evidence and commands: `docs/evidence/20261220_layered/README.md`; viewer `tools/view_layered_review.py`.
  OFFLINE_ONLY, physical acceptance NOT_RUN. No field tree/entry/config changes or firmware flashing. Firmware source
  has 100 rpm and 10 rps/s but its debug_uart protocol is the old 0x83 absolute-move / 0x87 0.1-mm-height protocol,
  unlike the host's December-15 0x83-query protocol. Installed source and allowable speed remain unverified; no physical speed change.

# December 18: unresolved top face in the target order, batch preplan early end, release points in an in-order window (offline)

User 2026-12-17 (run at 00:30 2026-12-18): "明天凌晨0点30分，开始改'回顾中发现、还没有任何会话做的事'，去改这里面的2、3、5这3条"
(items 2, 3, 5 of the 12-17 review of the field sessions). Branch `feat/eco65-top-lazy-screen-20261217` (on ff2b4dc6); explicit
switches, absent = unchanged; no native change (dev23); the field trees and the active field configuration unchanged. Items 1
(job ccd5557e stopped "机器人数据过期") and 4 (the wide-band retry reason is not recorded) not done.

- Item 2 `continuous_job.target_order.unresolved_top_face {mode: TOP_FACE_FOOTPRINT_NOT_EXTRUDED_HORIZONTALLY, basis}`
  (continuous/job.py `_item_from_rejected`): an unmeasured carton whose visible face normal lies within 45 deg of vertical
  (implementer's value) takes that face's own corners as its footprint in the resting-on-top test, the layer line's lateral
  span and the batch queue's stop at unmeasured cartons, instead of the hidden part extruded 0.40 m (DEFAULT_HIDDEN_EXTENT_M)
  along the normalised horizontal part of its normal (for a top face only fit noise: 0.38 m along -X on frame 02644182);
  height and centre unchanged, other faces unchanged; recorded `unresolved_footprint`. 209 field frames with unmeasured
  cartons: 8 change (2 lose a resting-on-top entry, 6 move the layer middle 1.8-7.2 cm), no carton's eligibility changes; the
  stop frame 02644182 of job 75f00297 round 2 still ends NO_ELIGIBLE_TARGET (carton 2's lone-face envelope footprint overlaps
  detection 0 by 2.4 cm without the extrusion). Evidence `docs/evidence/20261218_unresolved_top_face/README.md`.
- Item 3 `continuous_job.batch.preplan_early_end {mode: NO_NEW_WORK_ONCE_THE_OMPL_FALLBACK_CANNOT_START, basis}`
  (planner.preplan_early_end; in-batch preplans of plan_cycle_isolated only; needs deadline_ompl_fallback NOT_STARTED_WHEN_SHORT
  and PYTHON, config.issues): once the native time left (deadline - 0.1 s reply reserve - now) is below native_ompl_budget_s,
  no new target / other grip face, no new target screening (parallel screens not yet started stay unstarted) and no new
  candidate chain (sequential, parallel lanes, pipelined lanes) starts; started chains finish; every check, deadline and budget
  unchanged; an unstarted candidate counts as OMPL fallback not started (unsearched, not infeasible); the preplan ends
  PLANNING_BUDGET_EXHAUSTED:PREPLAN_NOT_STARTED_OMPL_FALLBACK_CANNOT_START (`preplan-early-end.json`). A time-allocation change:
  only a candidate started in the last native_ompl_budget_s whose direct Pilz plan succeeds could be lost - none of the 34
  successful field preplans (chosen candidate started <= 5.8 s after the preplan start, the gate closes at 14.9 s of 20 s).
  Job ccd5557e preplan 7fd5f2c3: ends ~2.5 s sooner (arm wait at the release pose ~9.5 -> ~7 s; the rest is the other-face
  top-grip search itself). No offline replay (batch state not reproducible). Evidence
  `docs/evidence/20261218_preplan_early_end/README.md`.
- Item 5 `release_region_point_dispatch {mode: IN_ORDER_WINDOW, basis, batches_first}` (SinglePlanner.region_point_window; PYTHON only,
  config.issues; plain region screens only - not with the 5f group, chained, detach_profile_switch, job_cache or one client):
  job ec31040a's layer-5 left carton screened 188 release points in 26.7 s, 45.3 s of it 47 transfer lines of ~1 s on 3
  clients in batches that wait for their slowest point (~56 % parallel efficiency). Under the switch the points are screened
  as clients free up (at most 4 x clients ahead; the first batches_first batches - default 4, implementer's value - still one
  batch at a time) and used in point order, reproducing the batches: same batch boundaries
  (detach_failed at each), the return-line reuse flag as at its batch start (a point that read another value is screened
  again), release_side_cache stores held in a per-point SpeculativeView until the point is used (the chosen or detach-rejected
  point's batch-mates committed as the batches did, unused points leave none), nothing screened while a point is planned
  (screens beyond its batch are cancelled through the resident worker's per-request cancel and screened again if needed;
  a point take() rejects without planning - minimum layout clearance only, fallback kept - cancels nothing). Same rows,
  chosen point, plans, failure reasons and cache; points screened ahead and not used add native requests and evidence
  files only. Offline replays of 7 field records (2-176 points, frozen scenes, each tree's own configuration): every off/on
  comparison identical (region records and plans); region time -0.1..-0.5 s on the 19-176-point screens with the default,
  -0.2..-1.0 s screening ahead from point 1 (which made 2-13-point screens 0.3-0.8 s slower: the screens ahead share the
  CPU with the point waited for and a cancelled native request returns after ~0.3 s, hence batches_first), unchanged up to
  12 points. Far below the ~15 s of 26.7 s estimated for the 188-point screen: in these records the batches wait little (805b8a97: 176
  points, lines all ~0.25 s) and concurrent screens slow each other (8e91b319: lines 0.4-1.4 s, the window's extra
  parallelism eaten by slower screens); that screen (record 5f4f17a7) did not reproduce offline (the carton passes
  at its 2nd release point with this branch and with the 4ad1679 tree's code). Evidence
  `docs/evidence/20261218_region_point_window/README.md`.
- Variant `single_carton.field_obsR_20261218_order_preplan_window*` = `_top_lazy_nogate*` + the three
  (`docs/evidence/20261218_region_point_window/make_variant.py`; no new config issue). No field tree. Physical acceptance NOT_RUN.

# December 17 (night, later): top grip screened placement by placement, configured release check not run, no upper-arm gate for top grips

User 2026-12-17: "顶吸做了大量用不到的计算，这个你准备怎么改", "候选数量能否精简", "开始改" (on "候选按需生成、便宜的先做，
再加上跳过配置释放点的带载检查"), then "顶吸时，关闭大臂门". Branch `feat/eco65-top-lazy-screen-20261217` (on 6710c78); explicit
switches, absent = unchanged; no native change (dev23); the field trees and the active field configuration unchanged. Evidence
`docs/evidence/20261217_top_lazy_screen/README.md`.

- `top_grip_screening {mode: PLACEMENT_BY_PLACEMENT_UNTIL_THE_CAP_IS_DECIDED, basis}` (SinglePlanner.lazy_parallel_screen; needs
  contact_search.top_contact.placement.max_placements, parallel_screening and the PYTHON flow, config.issues): the same lanes,
  worker assignment and per-candidate IK seeds as parallel_screen; top-grip candidates are screened in generation order and, once
  the first max_placements TCP positions with a CLEAR candidate are known (every earlier top-grip candidate screened), the other
  top-grip candidates are not started and running ones are cancelled (not failures). Front-grip candidates are all screened; a
  TargetBlocked of any screened candidate still ends the target. top_placement_cap keeps the same rows as after a full screen.
  Record `<box>-top-grip-screening.json`. Holding capacity untouched (6710c78 decides where it is computed).
- `configured_release_point_screen {mode: NOT_RUN_RELEASE_POINT_SEARCHED_PER_CANDIDATE, basis}` (OBSERVATION_RELEASE_SEPARATE +
  PYTHON only): the screen's native loaded check at the configured release point, which only wrote a record under this cycle
  structure, is not sent (`*-not-run.json`); each candidate's release point is still checked in the region.
- `top_grip_upper_arm_gate {mode: NOT_APPLIED_TO_TOP_GRIP_CANDIDATES, basis}` (criterion change, user decision; PYTHON flow): for a
  top-grip candidate (contact_search.top_contact grip TOP_FACE) posture_preference.upper_arm_max_from_vertical_deg removes no
  approach IK branch in the endpoint screen and does not reject a pose-goal approach's own branch; what it would have removed /
  rejected is recorded (`NOT_APPLIED_TOP_GRIP_CANDIDATE`, `approach-upper-arm-gate-not-applied.json`). Posture order (upper-arm
  weight included), the arm-facing gate (FRONT_ONLY: the 11-28 "仰泳" stays refused), the wrist-cluster gate, every collision /
  joint-limit check and every front-grip candidate unchanged; release_branch NEAREST_GRASP_BRANCH's reference choice (not a
  rejection, absent in the field) still uses the gate. Supersedes, for top grips under this switch, the 11-25 "偏竖直 >45° 不尝试"
  and the 12-17 60 / 80 deg values.
- Variant `single_carton.field_obsR_20261217_top_lazy_nogate*` = `_clipped_right*` + the three (`make_variant.py`). No field tree.
- Offline replays (same code, off / on, frozen scenes, own ROS domain): lazy screening + no configured release check give the
  same plan (candidate, sent points of every segment, release point) on 6 of 6 planned field tasks (5 top grips, 1 front), head
  planning 31.8 / 21.1 / 18.6 / 22.8 / 16.7 -> 18.2 / 15.0 / 11.4 / 17.6 / 14.6 s, native requests about halved; no top grip gate:
  same plans on 5 tasks at 80 deg (incl. the layer-5 right carton dbfe6e96 with the scene rebuilt); 420b3d54 fails under 60 deg
  and plans under 80 deg or without the gate.
  Physical acceptance NOT_RUN.

# December 17 (night): holding capacity and passive-cup neighbour check only for candidates reaching path planning

User 2026-12-17, on "承载能力评估和被动吸盘邻箱判断对 28–36 个候选全都算一遍": "我觉得不合理", then "按方案改". With
`holding_capacity.check_mode` not ENFORCED and the PYTHON flow, `search_box` screens first, applies `top_placement_cap`, then
evaluates holding capacity and `passive_cup_neighbour` only for the kept candidates and sorts them by the unchanged key (both
values only order CLEAR candidates; the cap ignores them, so kept set and order are unchanged). ENFORCED or NATIVE: every
candidate first, as before. Records: deferred entries `DEFERRED_UNTIL_AFTER_SCREEN` in `<target>-candidates.json`,
`<target>-ranking-inputs.json`; the final holding check on the sent path unchanged. No threshold, criterion or native change.
Offline replays of 5 field top grips (old vs new search_box): identical candidate, order, release and sent paths; screening
starts 0.8-6.3 s earlier. Evidence `docs/evidence/20261217_ranking_after_screen/`. No field tree; physical acceptance NOT_RUN.

# December 17 (night): collision permission pairs derived once, by the native worker (offline variant)

User decisions 2026-12-17 on item three of `docs/evidence/20261217_field_planning_latency/README.md` (allowed_pairs sent
with every native request, about 0.58 MB of JSON each): asked "“Python、C++ 两边各自推导、必须一致”这条有必要吗，能否只推导一次",
then "按此方案做" on deriving them only natively. Branch `feat/eco65-native-pairs-20261217` (from c3dac05a); explicit
switch, default off; native `install/moveit-dev24` (never `install/moveit`).

- `allowed_pairs_derivation {mode: NATIVE_FROM_SPEC, basis}` (PYTHON flow only; absent = unchanged): requests carry no
  `allowed_pairs` but `allowed_pairs_source: NATIVE_FROM_SPEC`; the worker (capability `allowed_pairs_native_v1`,
  refused at worker start without it) derives them at its entry (dispatch and each sc_validate_group sub-request, after
  the scene handle and geometry ref) by the unchanged SingleCartonContact rules and puts them into the request, so the
  ACM, pair cache and every check read the same list as before; replies carry `allowed_pairs_native {source, count}`.
  A request with both a list and the source, a wrong source, or neither is refused. The record re-checks strip only
  their spec keys. Supersedes, under this switch, the Python / C++ list comparison (SINGLE_CARTON_EXTRA_COLLISION_PERMISSION
  on a carried list stays for requests that carry one); every permission, clearance and check is unchanged.
- Offline replays of the 8 field tasks with a plan (deterministic mode, two passes in both orders): plan arrays bitwise
  identical, plan JSON / candidate / failure records identical; JSON records per carton 42-279 -> 24-61 MB; planning
  168.4 -> 133.1 s summed over the 8 (mean of two passes; another session's replays ran on the same machine).
- Variant `single_carton.field_obsR_20261217_native_pairs*.json` = `_clipped_right` + this switch
  (`docs/evidence/20261217_native_pairs/make_variant.py`); no field tree. Evidence `docs/evidence/20261217_native_pairs/`.
  Physical acceptance NOT_RUN.

# December 17: fixed-camera recovery for yellow frame 2 (offline plan; physical test pending)

User clarified the fifth-layer right carton is yellow frame 2, with no carton above it. The camera cannot be moved. In clean Gemini observation `dbfe6e96` from the gate80 field tree it maps to detection 1. Its top mask is cut by the image bottom; a connected front plane is measured (3264 pixels, RMS 0.86 mm), but the old surface-consistency check rejects 1797 pixels outside the top-face rectangle before the conservative envelope can include that side. Optional `geometry.clipped_side_consistency` mode `ACCEPT_CONNECTED_SIDE_SUPPORT_BEFORE_UNION` counts only pixels already accepted on that connected side, within the measured thickness, when the mask is bottom-clipped and the main plane is upward. On the clean frame consistency rose 0.848 to 0.987 (1638 own-side pixels) and the right box recovered with measured 0.2025 x 0.1350 x 0.1175 m, conservative envelope 0.2441 x 0.1705 x 0.1665 m. The left detection remains `HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD`. No support was inferred above the right box. Offline native replay for this detection found a complete audited plan (candidate 1, no failures), non-executable. The option is absent by default; field variant and tree are in `docs/evidence/20261217_clipped_right/`. Physical acceptance NOT_RUN.

# December 17 (after job 89134528): gate 80 deg option, requested right carton not yet tested

User request 2026-12-17: "现场跑了一次，第5层的右箱被大臂门挡住了，可适当放开大臂门，改完后再跑真机测试". Job 89134528 of tree 20261217-3dd040c completed two motion flows, then detected carton 0 had two top-grip candidates with upper arm 77.0861 / 77.0863 deg from vertical, rejected by the 60 deg approach gate. Only `posture_preference.upper_arm_max_from_vertical_deg` changes to 80 deg in `single_carton.field_obsR_20261217_gate80_right*.json` (plus basis text); code and native dev23 unchanged. Offline replay of carton 0 produced one complete audited plan in 31.21 s, non-executable. New tree `/home/jd/eco65-field/20261217-3dd040c-gate80`, both camera configs check clean. User later clarified that "right carton" means the rightmost yellow-box detection 2, not carton 0 (red box at lower left, field order LEFT). Detection 2 was `HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD` and never reached the arm gate. The gate80 tree's first job 75f00297 did not reach it; a person holding a carton contaminated the stop frame. A clear 16:28 observation dbfe6e96 still measured only its top plane (front plane edge unsupported, front bottom cut by the image); 8 -> 10 mm edge band offline did not recover it. The next job ccd5557e completed four motion flows then ended DEVICE_DATA_INVALID at round 5, still before this target. Physical acceptance for the requested yellow-box target NOT_RUN. Evidence `docs/evidence/20261217_gate80_right/`.

# December 17 (after job ec31040a): approach J1 first through a blended via, never a stop at the via (current active override)

User decision 2026-12-17 "用a" after field job ec31040a (tree 20261217-6944926): the direct approach from the observation start
(J1 98 deg) to the fifth-layer top grips (J1 6 / 22 deg) passed a rigid cup part 1.490-1.498 mm from left side panel
layout_part_072; OMPL found no path in 5 s (also without the 1 mm search reserve). Evidence
`docs/evidence/20261217_approach_j1_first/`.

- Variant `single_carton.field_obsR_20261217_j1_first*.json` = `gate60*` + `approach_via_point` J1_AND_WRIST_FIRST (supersedes
  for this variant the 2026-12-02 code default DISABLED) + `via_blend` BLEND_THROUGH_VIAS (fractions 0.4 / 0.2 / 0.1,
  implementer's) with `without_blend: NOT_USED`, and `approach_via_point.via_wrist: AT_START_FIRST` (AT_TARGET absent =
  unchanged): the vias with only J1 turned (upper arm, forearm and wrist as at the start, then tilted back) are tried
  before the J1-and-wrist ones (turning the wrist at the start posture put the tool within 5 mm of link_2 at every tilt).
  Offline replay of ec31040a: middle carton planned in 19.1 s, left in 36.7 s, approach via blended (2.3-2.5 s, no stop).
- `via_blend.without_blend` (JOIN_AT_REST absent = unchanged | NOT_USED): with NOT_USED a via path whose rounded corners all
  fail their screen is not used (the direct request and its fallbacks follow), so the arm never stops at a via
  (2026-12-10 "到后倒点停一下，这不可接受"). Physical acceptance NOT_RUN.

# December 17 (after job 0869155c): upper-arm gate 60 deg, top placement chosen after the screen, other-face world fix (current active override)

User decision 2026-12-17 "按这两条改，大臂门可适当放宽，改完直接切换上真机" after field job 0869155c (tree 20261217-18a9abd).
Evidence `docs/evidence/20261217_gate60_other_face/`. Branch `feat/eco65-fast-cycle-20261216`.

- `posture_preference.upper_arm_max_from_vertical_deg` 60 in the variant (was the code default 45, 2026-11-25 "偏竖直 >45°
  不尝试"; implementer's value): the 10-12-cup top placements of the fifth-layer middle carton need 50.3-52.7 deg.
- `contact_search.top_contact.placement.max_placements` now acts after the endpoint screen (`planner.top_placement_cap`):
  among the screened top-grip candidates that passed every endpoint (CLEAR; else all screened), the first N TCP positions
  in generation order (most sealing cups first), every direction there. Supersedes the late-night "only the first N of
  the ordered list" (it kept a placement the gate removed).
- Bug fixes, always on: a target whose envelope differs from the shared world's object of the same id (grip_face_policy
  other_face) is searched in a world carrying its own envelope (was SINGLE_CARTON_TARGET_WORLD_MISMATCH, task ended); a
  native `SINGLE_CARTON_*` refusal of one target's request is that target's failure (TARGET_REQUEST_REFUSED_BY_NATIVE),
  the next target is searched; worker failure, cancellation and budget still end the task.
- Variants `single_carton.field_obsR_20261217_gate60*.json` = `top_one*` + the gate. Native dev23 unchanged. No offline
  replay (user). Physical acceptance NOT_RUN.

# December 17 (late night): one top-grip placement, approach search 1 mm farther from the layout (current active override)

User decisions 2026-12-17 "第 1 项照改，选 a" after field job 9803857e (tree 20261217-af5a089, fifth layer: the middle carton
had 30 top-grip candidates, 4 searched before the 90 s deadline; every approach passed a rigid cup part 1.492-1.498 mm from
side panel layout_part_072 and was refused by the 1.5 mm sent-path audit). Branch `feat/eco65-fast-cycle-20261216`;
explicit switches, default off. Evidence `docs/evidence/20261217_top_one_reserve/`.

- `contact_search.top_contact.placement.max_placements` (+ `max_placements_basis`; absent = all, unchanged): only the first
  N TCP positions of the ordered placements (most sealing cups first, then nearest the J1 axis), each with every long-side
  direction found there (+X / -X = the two J6 orientations). Variant value 1 (2026-11-25 "吸盘就只要一种选项").
- `approach_search_layout_reserve {mode: APPROACH_SEARCH_KEEPS_MORE_FROM_SITE_LAYOUT, reserve_m (0, 0.002], basis}`
  (PYTHON flow only; native capability `search_object_reserve_v1`, `install/moveit-dev23`): in the approach stage the
  request carries `search_object_reserve` with every site STEP layout object; the native search phase (Pilz / OMPL states)
  needs the pair limit + reserve_m with those objects, the output phase (sent-path audit) keeps the limit unchanged
  (1.5 mm). Variant value 1 mm (2.5 mm while searching). No acceptance criterion changes.
- Variants `single_carton.field_obsR_20261217_top_one*.json` = `layout_lip*` + both. Physical acceptance NOT_RUN.
# December 17 (night, later): scissor lift merged into the latest field line (field tree)

User 2026-12-17 "当前工程有一个接入剪叉升降，放横带的分支，我准备真机实测" -> "合到最新建新树". Branch
`feat/eco65-lift-latest-20261217` = af5a089 + `feat/eco65-lift-field-20261216` (scissor lift ce0cc43, stop-flag fix f03c7c1,
third layer 96a2025). Every section below stays in force; nothing new was decided.

- Vacuum owner: pressure record-only (12-16) and the lift on the shared serial link together; lift motor alarms still stop.
- Variants `single_carton.field_obsR_20261217_lift_latest*.json` = layout_lip + the 12-16 lift settings + the 12-16 evening
  third-layer settings (`docs/evidence/20261217_lift_latest/make_variant.py`, checked). Field tree
  `/home/jd/eco65-field/20261217-d9ae20c` (dev22, ROS domain 42; lift calibration of 20261216-f03c7c1, one point 1:1 while the
  board reports 1.5 x the real height: work near board reading 35 mm only; `--no-lift` = layout_lip at 300 mm). start.sh unchanged.
  No offline replay (field UI open). Physical acceptance NOT_RUN.

# December 17 (night): order fix, cup lips vs layout parts record only (current active override)

User decisions 2026-12-17 "第 1 项（修排序）直接做，第 2 项选 a" after field job 7d6819a1 (fifth layer: the middle carton
skipped as "resting on top" of an unmeasured neighbour seen by its top face only; the left carton's top grip failed its
approach by cup lip part_006_lip 1.496 mm of 1.5 mm from side panel layout_part_072).
- Always on (order): an unmeasured carton counts as resting on a measured box only when its visible top is more than the
  layer tolerance above the box's top.
- `layout_lip_contact {mode: CUP_LIPS_MAY_TOUCH_SITE_LAYOUT_RECORD_ONLY, basis}` (absent = unchanged; PYTHON flow): the
  terminal lip of every connected cup may touch every site STEP layout part in every stage (native capability
  layout_lip_contact_record_only_v1, install/moveit-dev22); cup bodies, connectors, plates, the tool, the robot and the
  payload keep every rule; each sent path re-checked without it, record only. Supersedes, for these pairs only, the 1.5 mm
  pair clearance. Variants `single_carton.field_obsR_20261217_layout_lip*.json`; evidence
  `docs/evidence/20261217_layout_lip_order/`. Physical acceptance NOT_RUN.

# December 17 (evening): workspace floor at the site layout's floor (current active override)

User decision 2026-12-17 "地面按layout来改，铝型材就是放在地面上的" after field job 44b6060f (the fifth layer lay below the
configured workspace lower bound z -0.15 m; every carton refused at rest by the workspace boundary). The site scene's lower
bound is the lowest point of the site layout STEP parts in base_link (aluminium-profile frame feet, -0.7901 m); supersedes the
-0.15 m of `real_site.field_xmin1p0_20261126.json` for these variants; other bounds unchanged. The frame, lift and belt parts
below -0.15 m now enter the scene. Variants `single_carton.field_obsR_20261217_layout_floor*.json` (= stack_split + site_scene
`real_site.field_layout_floor_20261217.json`); evidence `docs/evidence/20261217_layout_floor/`. Physical acceptance NOT_RUN.

# December 17 (later): a mask over two stacked cartons is cut at their seam (current active override)

User decision 2026-12-17 "方案 1：按接缝切开" after field job 6c9672cc (tree 20261217-cc22e66: the fourth layer's middle
carton shared one mask with the carton below, front 0.291 m high, refused; the layer stopped with an empty queue).
`geometry.stacked_mask_split {mode: SPLIT_AT_HORIZONTAL_SEAM_WHEN_FRONT_TALLER_THAN_A_CARTON, basis}` (absent = unchanged):
before the box recovery a front toward the robot higher than max_carton_extent_m + 12 mm with a horizontal RGB seam is
cut there; the upper part keeps the detection, the lower part is a new detection; every later geometry rule unchanged.
Thresholds (20 deg, 3 x median, 0.10 / 0.03 m, 300 px) are the implementer's. An empty batch queue stopped at an
unmeasured carton ends LAYER_STOPPED_AT_UNMEASURED_CARTON (label only). Variant
`single_carton.field_obsR_20261217_stack_split*.json` (= no_start_check + the switch); evidence
`docs/evidence/20261217_stacked_mask_split/`. Physical acceptance NOT_RUN.

# December 17: start check taken out (current active override)

User decision 2026-12-17 "去掉“起点检查”" after field job 8fc154b3 (tree 20261217-86fb39c: the second-layer carton was
planned; the arm still settling after the return drifted from 0.015 deg at the job's start check to beyond 0.02 deg at
the execution process's, which refused START_CHANGED_REPLAN_REQUIRED). `start_joint_check: DISABLED_BY_USER` with
`start_joint_check_basis` is accepted by the continuous job (supersedes November 16 section 6 "the start-joint check is
ENABLED" under this setting); job, cycle and execution process skip the 0.02 deg tolerance; the 0.5 deg hard cap and
fresh / enabled / alarm-free / stationary-by-velocity feedback stay (implementer's reading of "起点检查" as the 0.02 deg
check). Variant `single_carton.field_obsR_20261217_no_start_check*.json`; evidence
`docs/evidence/20261217_no_start_check/`. Physical acceptance NOT_RUN.

# December 16: suction pressure recorded only, earlier plans reused, rounded top edge (current active override)

User decision 2026-12-16 on field job 252594fe (tree 20261215-90b7300, 5 cartons, vacuum pump off): "一是"跨轮继承"要生效，二是释放侧和当前
画面无关的计算（释放区逆解、回程线）每次作业只算一次，三是现场树要把“每箱等压力的 6–7 s”给省掉，确认成功、判压力和判释放都要做得很快，不用担心
箱子没吸住、没释放的问题。四是第三层右箱用顶吸，你去解决"相邻面公共棱"的问题，五是本轮吸附的任何问题，都不能影响下一轮的计划". Branch
`feat/eco65-fast-cycle-20261216` (from 22f6579); explicit switches, default off; no native change (dev21). Evidence
`docs/evidence/20261216_fast_cycle/README.md`.

- `vacuum.pressure_record_only {mode: RECORD_ONLY_SHORT_DWELL, grip_dwell_s 0.7, release_dwell_s 0.6, basis}`: the valve dwell replaces the
  pressure gate; pressure is recorded, never judged. Supersedes, under this switch, the grip / holding-loss / release pressure rules and
  timeouts of every earlier section; no grip-failed round exists, so no in-batch plan is dropped for one. Serial loss, no heartbeat for 3 s,
  a failed valve write and a motor alarm still stop. Result label CYCLE_COMPLETE_PRESSURE_RECORDED_NOT_GATED, never a confirmed cycle.
- `cross_cycle_inheritance.match: GRIP_POSE` (10 cm, 20 deg, 60 entries) and `release_point: INHERITED_FIRST`: earlier plans are found by the grip
  pose instead of the start joints; their release point is screened first. Seeds and order only. Supersedes, for seeds and order, November 16
  section 6 "no ... IK seed ... carried from one cycle to the next".
- `release_side_cache {mode: ONCE_PER_JOB}`: release IK per region point (J6 turned per carton, FK-checked) and passed empty-return lines, stored in
  `<record_root>/release-side-cache.json`; the planned empty return and its full audit run for every carton.
- `geometry.adjacent_face_edge_policy {mode: ROUNDED_EDGE_WIDER_BAND, band_m 0.008, min_plane_pixels 900}`: the common edge of front and top is looked
  for within 8 mm when 4 mm finds too short a run (convex edge only; same 20 mm run; a carton refused with it is recovered as before). The
  third-layer right carton of frame d6f64edc has its top and takes the top grip. Band and pixels are the implementer's values.
- The variants drop `batch_recheck_sweep`: nothing reads it since the between-carton recheck is off (2026-12-14); ~4 s per in-batch plan.
- Variants `single_carton.field_obsR_20261216_fast_cycle.json` / `_gemini335l.json`. Physical acceptance NOT_RUN.
- Later the same day, user "Gemini 标定已经完成，详询“标定模块提取”，除剪叉升降外，其余改动都合并进现场树": the standalone calibration branch
  (through b4c1b1e) is merged and its three fixes ported to the workbench panel (corners refined from the whole-board prediction, corner map as
  mounted with c0-c3, capture waits up to 1 s for the joint reading); no acceptance threshold changed. The field tree carries calibration session
  20261216-144109-5bf5f7 (Gemini CP2AA630010R, SOLVED_REQUIRES_VALIDATION). Not merged: the scissor lift (user), transverse-sync, dual Gemini,
  loading, fix/eco65-tasks-20261202. User "相机的位置和d435是一致的": the collision model's camera box stays (2026-12-14 "相机碰撞盒照旧").
- Evening, user "点了“结束作业”后，就再也点不了“开始作业”" (bug fix, always on, f94e773): a repeated click on 连接真空板 keeps the working link (it
  closed it), the operator's own disconnect shows 已断开, and the job text always names why the start button is grey. Start conditions unchanged; in
  no field tree yet. Open: the lift's lowest overall height is ~420 mm (tape 423 mm), every variant still models the 2026-11-27 fixed 300 mm.
# December 16: scissor lift on the vacuum board, operator-commanded, measured height (field variant)

User request 2026-12-16 "继续"放箱改到横带升降同步 2"，剪叉升降的嵌入式程序已经写好，烧到了电路板中（真空控制程序也在其中），你根据我发给你的控制
命令word文档，把剪叉升降集成到现场树中" (`res/电动执行器软件方案1215.docx` section 七). Supersedes, for the scissor lift only and only under
`lift_control`, "Still excluded: conveyor or lift commands" (November 16 section 6), "No conveyors, lift" (November 11) and "fixed value, no
lift sensor" (2026-11-27). Conveyor commands stay excluded. Branch `feat/eco65-lift-field-20261216`; no native change (dev21).

- `lift_control {mode: VACUUM_BOARD_SERIAL, ...}` (absent / DISABLED = unchanged; `single_carton/lift.py`): the vacuum owner's serial
  connection also carries 0x81 (target, 30-835 mm), 0x82 (stop), 0x83 (query), 0x85 (fault reset); 0x84 is received; no other lift or
  conveyor frame can be built (0x87 has no documented frame). The earlier firmware used the same codes with other meanings: 0x81 / 0x85
  only after this connection answered 0x83 with the documented six-byte state. One confirmed operator click = one move; nothing moves the
  lift on start, connect, observation, planning, preview, execution or inside a job.
- Interlocks: while the lift moves or its motion is unknown, no observation, planning, robot motion or valve command starts and the link is
  not disconnected; no lift move while the robot moves, a task / cycle / job runs, a load may be held or a stop is not confirmed. Every
  stop (button, Esc, job stop, close) also sends 0x82. Arrival = the board's own state (within 5 mm), never the write.
- `site_layout.lift {source: DRAW_WIRE_SENSOR, reference_h_m, sensor}` (`single_carton/lift_height.py`): the settled board height is frozen
  with each observation and places the STEP layer (+/-5 mm); another height drops the observation and plan; the execute gate asks the board
  again. The document does not say where the board's millimetres start: the operator measures the overall height once
  (`outputs/workbench/lift_calibration.local.json`, never invented); without it planning is refused, lifting is not.
- Timeouts 2 / 10 / 240 / 60 s, poll periods, 2 mm hysteresis and the 160-858 mm travel (roles_20261216) are the implementer's values.
- Variants `single_carton.field_obsR_20261216_eight_lift.json` / `_gemini335l.json` (= `_eight_far` + the above;
  `docs/evidence/20261216_lift_field/`). Offline replay at the reference height: sent paths identical to `_eight_far`. The lift inside the
  carton cycle (transverse-belt sync) is not included. Physical acceptance NOT_RUN.

# December 15 (night): the UI can always be closed (operator-confirmed forced close)

User decision 2026-12-15 "重启后机械臂抱闸已恢复，但界面无法退出，任何时候界面都应该能退出" (tree 20261215-d833bd1, job a1f487b1:
the controller stopped the approach with error 4109 while the J1 brake dragged; the cycle latched STOP_UNCONFIRMED and
TaskManager.close / the execution process refused every close: "等待实测停止确认，连接暂时保留"). Supersedes, for closing the
window only, the refusal to close with a stop not confirmed or a load possibly held; STOP_UNCONFIRMED stays latched inside a
running UI (no reconnect, resume or retry), and closing still never releases the vacuum, moves the arm or returns home.
Branch `feat/eco65-field-20261215`; always on (no switch: the user's rule for every state).

- Closing with `TaskManager.close_hazards()` (stop not confirmed, a cycle still active, a load possibly held; the continuous UI
  adds a running job) asks the operator once, naming each hazard and what is not done; cancel keeps the window. Confirmed:
  the software stop is sent, a running job is stopped, an active cycle gets up to `FORCED_CLOSE_STOP_WAIT_S` (3 s) to stop,
  the task journal records `forced_close` (hazards, cycle state, vacuum holding, valve not changed), and
  `ExecutionService.close(force=True)` ends an execution process that refuses or does not answer (stop signal again, then
  terminate, then kill). A close that fails for any other reason offers the same forced close.
- A close not finished after `CLOSE_WATCHDOG_S` (20 s) ends the UI process (`single_carton.ui.force_exit`: child processes
  terminated, then `os._exit(0)`); no device command is sent there. 3 s and 20 s are the implementer's values.
- Tests `tests/test_close_always_20261215.py`. Physical acceptance NOT_RUN.

# December 15 (evening): far objects with returns only beyond 3 m are outside the workspace (field variant)

User report 2026-12-15 "真机跑了一次，两轮规划都失败" (tree 20261215-eeaae8e, jobs aabf23f0 / c92c1a3e / a6fdda0f, each one round,
NO_COMPLETE_FEASIBLE_SINGLE_CARTON_PLAN: approach end tool part_027 vs rgbd_neighbor_shadow_15_20_15 / _15_22_15). A small carton
and a red bag on the floor 3.3-4.4 m away (base x -3.1 .. -4.5 m) were detected (0.27-0.38); every mask pixel and every ring pixel
returned beyond the 3 m validity cap, so the 12-14 ring rule (item D) could not judge them and the 12-14 unmodeled-detection rule
(item 5) made their camera rays over the whole 0.1-3 m range a static obstacle, crossing the space in front of the stack. Branch
`feat/eco65-field-20261215`; no native change (dev21).

- `geometry.no_depth_detection_policy.own_far_returns {mode: OWN_RETURNS_BEYOND_THE_VALID_RANGE_ALL_OUTSIDE, basis}` (absent =
  unchanged): before the ring, a detection without returns in 0.1-3 m whose own returns beyond 3 m (finite, z >= 3 m) number at
  least min_ring_points and cover at least half its mask, every one outside the workspace bounds, is OUTSIDE_WORKSPACE_IGNORED
  (same rule and record as the ring, evidence `own_far_returns`; no obstacle). 3 m stays the obstacle validity cap; pixels without
  any return and near detections keep the 12-14 rules. Implementer's bug fix of the 12-14 items D / 5; half the mask is the
  implementer's value. On the three frames all 8 far detections become outside (returns 3.2-4.6 m).
- Variants `single_carton.field_obsR_20261215_eight_far.json` / `_eight_far_gemini335l.json` = the `_eight_smooth` pair + this
  option (`docs/evidence/20261214_field_smooth/make_variant.py`, `far`); the field tree script uses them. Offline planning replay
  of the three frames waits for the field UI to close. Physical acceptance NOT_RUN.
- Field tree 20261215-5ae519e (job 7bc31ae9) still failed the same way: dets 6 / 8 were outside, but det 9 ("box" 0.26) was a
  second detection of the red bag (mask IoU 0.969 with det 8); box recovery skips such a duplicate (IoU >= 0.95,
  `perception.DUPLICATE_MASK_IOU`) without any record, so the scene took it as an unmodeled detection. Bug fix, always on
  (`site_scene.no_depth_outside_duplicates`): a skipped duplicate without valid depth of a detection judged outside by the
  no-depth rule is outside as well (record `outside_workspace_duplicates`, present only when not empty). Nothing else changes.

# December 15 (later): one field line - smooth cycle + top-face envelope + Gemini 335L, camera selectable at start (field tree)

User request 2026-12-15 "把"连续作业 6"的改进都合进来，相机做成d435和gemini可选，改完后生成现场树". Branch
`feat/eco65-field-20261215` = 6c37d74 (the December 14 night later section) + `feat/eco65-gemini335l-single-20261214`
(904ddfd: Gemini 335L as `camera.model`, D435i default) + c098d55 (`grip_face_policy.rebound_face_envelope`); in top_grip.py
both rebindings (preferred face and other face) take the envelope rule. No threshold changed, no native change (dev21).
Evidence `docs/evidence/20261214_field_smooth/README.md`.

- Variants (`docs/evidence/20261214_field_smooth/make_variant.py`): `single_carton.field_obsR_20261215_eight_smooth.json`
  (D435i) = `_eight_norecheck` + rebound_face_envelope + the December 14 night later switches;
  `..._eight_smooth_gemini335l.json` = the same through the Gemini 335L variant maker (camera, extrinsics, camera body only).
- `tools/field_camera.py`, called by the tree's start-field.sh (implementer's reading of "可选", pending user review):
  `--camera d435i | gemini`, else the one camera type found on USB (sysfs ids 8086:0b3a/0b07, 2bc5:*); none or both found:
  refused until `--camera` is given. Gemini 335L: the calibration with the newest calibration time among this tree's and
  the other field trees' (one of another tree carried over: its solved extrinsics file copied into this tree, the panel's
  field_config_with on this tree's variant, the source's time kept); when the connected Gemini's USB serial (sysfs) matches
  some calibrations, only those (a serial matching none only warns: USB iSerial = SDK serial not verified yet);
  `--uncalibrated` or no calibration: the uncalibrated variant (UI runs, planning refused) - gap found by the session
  "相机切换为双 Gemini 335L" (another Gemini would keep the UI from connecting it).
  `--check-only` stops after the config check. Physical acceptance NOT_RUN.

# December 15: a rebound top face is raised only by a coherent group of samples outside the mask edge band (field variant)

User decision 2026-12-15 on the third-layer right carton of job 38a94eaa (frame bf8a51ea): "一是“第三层右箱的箱顶后边缘有十几个点高出
顶面约 4 mm，整个顶面的包络跟着抬高到平面上方 5.45 mm”，这个处理明显是因小失大，不合理，要改", and the question "二是第三层右箱的近边离 J1 轴
0.507 m，而这个高度顶吸最远约 0.53 m，是否意味着把箱子拉得再近一点能有利于顶吸，但不利于正吸？" (analysis only). Branch
`feat/eco65-eight-carton-20261213`; explicit switch, default off; no native change (dev21). Evidence
`docs/evidence/20261215_top_envelope/README.md`.

- `grip_face_policy.rebound_face_envelope {mode: EDGE_BAND_AND_ISOLATED_SAMPLES_DO_NOT_RAISE, edge_band_px, coherent_pixels, basis}`
  (top_grip.envelope_settings; absent = every accepted sample may raise it, unchanged): the envelope of a face the grip face policy
  rebound to (front -> top, top -> front) stays plane (on the box centre line) + the 3 mm depth-noise allowance; an accepted sample
  above that raises it only when it lies more than edge_band_px from the target mask's border and belongs to an 8-connected group
  of such samples of at least coherent_pixels pixels; the others are recorded (`rebound_face_envelope` in the rebinding record and
  quality), never used. Supersedes, under this switch and for rebound faces only, "never inside an accepted sample" (12-11, from
  the 11-21 front-face rule). Faces bound by box recovery are unchanged (their bound stayed at the allowance in every field record
  of 12-14). Values 7 px / 30 px are the implementer's (the 12-11 recheck tolerance's band and group size).
- Finding: in all four rebound frames of 12-14 the bound was 5.07-5.45 mm above the face (threshold about 5.2 mm for the rigid cup
  insert's 1.5 mm): the samples above plane + allowance lay 1-7 px from the mask border along the back edge (the camera at z 0.556 m
  sees the 0.29 m top at a grazing angle, the depth there mixes the top and what lies behind it; the front edge drops the same
  way), plus the measured top tilted 0.6-0.9 deg against the box axes (kept: true geometry in the box frame). With the switch:
  bf8a51ea / 0476046d 3.00 mm, 9d6a3ffb 4.30 mm, 182f91af 4.04 mm (a coherent group of the tilted back part).
- Offline replays (`--targets 0`, `replay.sh`): bf8a51ea (field preplan ~119 s, no plan) PLAN_READY 11.9 s on the first searched
  candidate (old rule: no plan, 71.8 s); 0476046d the same plan; 182f91af PLAN_READY 10.7 s; 9d6a3ffb no plan either way (the carton
  is still pressed by a second-layer carton, forced target).
- Answer to the question (analysis only): nearer helps the top grip's contact (5-6 -> 8-9 sealing cups at 3-7 cm) but a top-gripped
  carton is first pulled out horizontally toward the robot (extent + 6 cm, ~0.29 m): at 7 cm nearer that pull ends with the carried
  carton against link_2 (1.49-1.50 mm of 1.5, then penetration) on every candidate of bf8a51ea (no plan, 74 s); the front grip gets
  worse as the stack comes nearer (12-11 sweep). Placement of the third-layer right carton needs no change.
- Variant `single_carton.field_obsR_20261215_eight_topenv.json` = `_eight_norecheck` + this switch (make_variants.py). No field tree
  (the field tree is the Gemini tree 20261214-a54b14b of another branch).

# December 14 (night, later): smoother field cycle - grip failure looks again, approach and contact chained, no arrival wait, background package record, both grip faces, unmodeled detections as obstacles, faster pressure rule (field variant)

User decisions 2026-12-14 on the analysis of the field jobs of trees 20261214-fbe072a / 20261211-06a8427 (per carton ~9 s at
rest at half speed, grip-failure path 10-133 s, plan failures on a rotated carton and a no-depth detection): "一是1-5都改，二是
到位规则"0.5°、持续 0.4 s"取消，三是吸盘压力读快一点，四是所有改动和"连续作业6"通个气". Branch `feat/eco65-field-smooth-20261214`
(from 491d4bb of the session "连续作业 6"); every item an explicit switch, default off; no native change (dev21). Evidence
`docs/evidence/20261214_field_smooth/README.md`.

- `continuous_job.batch.after_grip_failure {mode: NEW_OBSERVATION, basis}`: a grip-failed round ends the batch (no same-frame
  preplan from the observation start, no recheck); the job looks again. `continuous_job.batch.preplan_budget {max_s, basis}`:
  every in-batch preplan's absolute deadline is its start + min(max_s, plan validity); field 20 s (implementer's value).
- `segment_chain {mode: APPROACH_THEN_CONTACT_QUEUED, basis}` (controlled/engine.py, service.submit_chain, cycle): the approach
  and the contact, each planned, audited, permitted and recorded as before, are submitted together before the motion starts;
  the execution process queues the contact and starts it at the approach's last send (next point one period later, one
  command stream); the approach's result is SUCCEEDED / CHAINED_TO_THE_QUEUED_SEGMENT_NO_ARRIVAL_WAIT; a stop drops the queued
  segment (its record CANCELLED, NOT_STARTED). Read of "接近和接触合成一段，预接触点不停车": joined at rest at the planned zero
  velocity (no rounded corner, so geometry and audits are unchanged); the controller payload check of the approach's submit
  covers the contact.
- `arrival_rule {mode: LAST_COMMAND_SENT_TRACKING, basis}` (user "到位规则取消"; implementer's reading): a segment ends SUCCEEDED
  at the first fresh feedback received after its last command, the tracking monitor passing (no 0.5 deg goal bound, no
  stationary speed, no 0.4 s dwell); a continuation of the held command may be submitted while the arm closes on it (tracking
  bound 3 deg, no stationary check); every other start (0.01 / 0.02 deg, stationary, hard cap 0.5 deg) and every stop rule
  (stop reply + stationary dwell 0.4 s) unchanged; the cycle's at-end guards (release pose, return start, waits there) use the
  tracking bound 3 deg. The valve opens while the arm closes the last ~1 deg. Supersedes, under this switch, the reviewed
  arrival rule (11-11 controlled execution) and "Field files may only tighten" for that rule only.
- `trajectory_package_record {mode: BACKGROUND_IN_UI_PROCESS, basis}`: trajectory-package.json (same bytes) is written after the
  segment was accepted by one nice-19 thread of the UI process, streamed, via a .partial file, plus
  trajectory-package-record.json; not in the execution process (its helper threads run SCHED_FIFO below the sender). A failed
  write refuses every later submit (PACKAGE_RECORD_WRITE_FAILED).
- `grip_face_policy.other_face SEARCHED_AFTER_THE_PREFERRED` + `rotated_front_top_deg` + `other_face_basis`: the other face of
  the same measured carton (top or front, the unchanged rebinding) is searched right after the preferred one (planner, own
  folder other-face-*); a front-bound carton whose measured front lies more than rotated_front_top_deg (field 45) from base X
  prefers its top whatever its height.
- `geometry.unmodeled_detection_policy {mode: RAY_SPAN_FROM_RING_DEPTH, ring_px, min_ring_points, margin_m, pixel_step, basis}`
  (the user-approved criterion change "恢复不出的检测改为点云障碍物，不再整帧作废"): a detection without valid mask depth that is
  neither a box nor outside the workspace (after no_depth_detection_policy) is its own camera rays from the ring's nearest
  depth - margin_m to its farthest + the maximum carton extent (0.1-3 m without ring depth), static neighbour shadow, recorded
  NO_DEPTH_RAY_SPAN_REPRESENTED (represented, so no UNBOUNDED_INSTANCE_GEOMETRY). Values the implementer's.
- `vacuum.pressure_heartbeat_rule {mode: TWO_CONSECUTIVE_HEARTBEATS, min_span_s 0.8-0.99, basis}` (user "吸盘压力读快一点";
  implementer's reading): the board pushes one heartbeat per second (0.979-1.020 s; 48 % of gaps under 1.000 s each waited for a
  third reading) and our code only listens, so the reading rate cannot be raised here; the grip / release rule needs two fresh
  qualifying readings spanning >= min_span_s (field 0.9 s) instead of >= 1.0 s. Supersedes, under this switch, the 11-11
  ">= 1 second" span. A faster rate needs the undocumented query 0x31 (bench capture first) or a board firmware change.
- Variant `single_carton.field_obsR_20261214_eight_smooth.json` = `_eight_norecheck` + all of the above
  (`docs/evidence/20261214_field_smooth/make_variant.py`). Physical acceptance NOT_RUN.


# December 14 (night): no between-carton recheck, resident pool kept after a normal no-plan, no-depth detections outside the workspace, relaxed stationary range (field variant)

User decisions 2026-12-14 on field jobs 89ae9ad9 / d47746a3 / 38a94eaa of tree 20261214-fbe072a: "一是取消箱间复核，我记得之前说过
取消，但一直没取消掉，二是第三层右箱规划慢，你应该要提前告诉我 ... 该箱的摆放该朝哪个方向调整 ... 而不是去做选项B（只是表象，不是根因），三是
一次正常的'规划不出'之后保留常驻进程池，四是D按你的意见改", then "'关节在 0.55 s 内的变化不超过 0.02°'，这个阈值太严格了，要放宽". Branch
`feat/eco65-eight-carton-20261213`; every item an explicit switch, default off; no native change (dev21). Evidence
`docs/evidence/20261214_norecheck_pool_nodepth/README.md`.

- `continuous_job.batch.between_carton_recheck {mode: OFF_START_FROM_LIVE_JOINTS, basis}` (absent = the 6d recheck unchanged;
  refused with taken_presence REQUIRE_GONE): a next carton of a batch that starts at the observation start (after a grip-failed
  round, or without RELEASE_POSE_DIRECT) takes no recheck frame and no depth items. Kept: the cycle item (COMPLETE, release
  confirmed, a grip-failed carton kept), frame / plan validity (6e) and the start item on the live joints: within the start
  tolerance (0.02 deg) the plan starts as planned; at rest within the hard cap (0.5 deg) and without an approach via the approach
  is planned again from those joints (6d item 6); else the batch ends (START_OFFSET_HARD_CAP, START_OFFSET_APPROACH_HAS_VIA,
  START_NOT_SETTLED at the plan validity, CYCLE_NOT_CONFIRMED). "At rest" for a replan = the stationary rule with the position
  range within the start tolerance. Event `box_start_without_recheck`, round `recheck` NOT_RUN_USER_DECISION_2026_12_14.
  The 12-07 "已取箱不再做复核" had been read as the taken_gone item only and the 12-09 direct switch skipped the recheck only for
  direct next cartons, so it still ran after a grip failure (89ae9ad9: OBSERVATION_TIMEOUT after 4 s).
- `resident_pool_after_no_plan {mode: KEPT_FOR_THE_NEXT_TASK, basis}` (top level; absent = unchanged): a non-isolated planning
  task that ends with a ValueError (no complete plan, unbounded geometry, ...) or PlanningBudgetExhausted hands the resident
  pool back to the planner as an isolated task does (workers reset as after every task; the task's own writer, client and
  per-task check workers closed); a cancellation, a closed planner or a retired main worker still closes it. Recorded in
  planning-task-lifecycle.json `resident_pool_after_no_plan`.
- `geometry.no_depth_detection_policy {mode: RING_DEPTH_OUTSIDE_WORKSPACE_IS_OUTSIDE, ring_px 8, min_ring_points 20, basis}`
  (absent = unchanged): a detection whose mask has no valid depth is REJECTED_OUTSIDE / OUTSIDE_WORKSPACE_IGNORED when at least
  min_ring_points valid returns of the ring_px ring around its mask lie all outside `site.workspace_bounds_m` (the scene then
  lists it in outside_workspace_ignored, not unmodeled). Frame 930c593e det 4 (4th layer, job 38a94eaa ended NO_COMPLETE_PLAN on
  UNBOUNDED_INSTANCE_GEOMETRY): ring 48 returns from 1.77 m, none inside; 12 px reaches the stack. Values the implementer's.
  Offline replay of that frame: the new variant plans its first 4th-layer carton (PLAN_READY 23.5 s with cold workers).
- `stationary_rule {mode: RELAXED_POSITION_RANGE, range_deg, basis}` (top level; absent = 0.02 deg unchanged; 0.02 < range_deg
  <= 0.2): the stationary position range of the frame capture (freeze, standing observation, recheck frame) becomes range_deg
  for the UI process (TaskManager start); window 0.4 s, history 0.55 s, gap 0.1 s, speed 0.5 deg/s, frame age and pairing
  unchanged. Field value 0.1 deg (implementer's). The execute start tolerance 0.02 deg and hard cap 0.5 deg are unchanged: under
  this switch the continuous job judges the start on the live joints before each execute as above (event `start_before_execute`).
  Supersedes, under this switch only, the stationary 0.02 deg range (2026-11-12 freeze rule). An arm that keeps hunting by more
  than 0.02 deg still stops at the start check (START_NOT_SETTLED): relaxing the start tolerance is the user's decision.
- Tests: `tests/test_recheck_off_pool_nodepth_stationary_20261214.py` 19 pass; 14 related files 319 pass, 3 fail as on HEAD
  (a stale fake pool signature; two load-sensitive timing tests that also fail on HEAD under the same load).
- Third-layer right carton (analysis, no change): in the frame of preplan 675eab0c (observation bf8a51ea) every sealing top-grip
  placement fails the contact end at the same 1.25 mm (rigid insert part_002 / part_014 vs the target, 1.5 mm required) and the
  rest lie beyond the top-grip reach (~0.53 m; near edge 0.507 m), each spending the 5 s approach budget. The cause is the
  gripped top face's outer bound (MEASURED_TOP_PLANE_PLUS_DEPTH_NOISE_ALLOWANCE_NEVER_INSIDE_AN_ACCEPTED_TOP_SAMPLE): 5.45 mm
  above the fitted plane there (a 4 mm cluster of ~20 samples at the top's back edge), 5.07 mm in the next look (b7f6a343,
  planned in 6-9 s). Offline with the stack 3 / 5 / 7 cm nearer: that frame still plans nothing (contact ends all 1.25 mm,
  72 -> 70 -> 38 -> 17 s), b7f6a343 plans at every distance (6.4 -> 16.5 s). Not the placement; options (top bound from a
  percentile or only under the cups; the insert clearance) are criterion changes left to the user.
- Variant `single_carton.field_obsR_20261214_eight_norecheck.json` (`make_variants.norecheck`) = `_eight_nostop` + the four
  switches. Physical acceptance NOT_RUN.

# December 14: one Orbbec Gemini 335L replaces the D435i (explicit switch; collision model camera body replaced; field tree)

User request 2026-12-14 "把当前工程的相机由d435i换成奥比中光 gemini 335L", with the answers "一台，直接替换", "D435i 原位置" (the
same pitch mount on the link_1 mast) and "848×480@30"; then "相机碰撞盒照旧，标定要重新做，两台相机都没问题，改完后生成现场树，接入相机测试".
Branch `feat/eco65-gemini335l-single-20261214` (from the eight-carton field line da9532a, eight-carton commits merged through
491d4bb; the dual-camera branch stays unmerged, only its single-camera adapter is taken); no native change. Evidence
`docs/evidence/20261214_gemini335l_single/README.md`.

- `camera.model` D435I (absent, unchanged code path) | GEMINI_335L with `serial`, `width`, `height`, `fps`, `align` (SOFTWARE),
  `undistort` (PINHOLE_REMAP | NONE) and `basis` (`single_carton/camera_model.py`; adapter `workbench/orbbec.py`, pyorbbecsdk2
  2.1.3 from `requirements/eco65-orbbec.txt`). Both entries build the configured camera; panel names follow the device.
- Extrinsics are bound to the camera: the calibration panel records the camera serial in each photo and the solved file
  (`camera_serial`; a session mixing cameras is refused); with GEMINI_335L the configuration check refuses extrinsics whose
  recorded serial differs from `camera.serial` (a D435i file never serves the Gemini). The panel's "写入配置" copy takes the
  solved serial (a different configured serial refused); the device file (`stage1.local.json`, camera_serial '') only fills an
  empty Gemini serial on load, never replaces it (D435i unchanged); boards saved under `<record_root>/calibration/boards` are
  listed in the panel (the field AprilGrid 5x5 80 mm without the file dialog).
- "标定要重新做": the D435i extrinsics field correction (15 mm along the heading, 42 mm up, 12-01 .. 12-09) is not carried over.
- Collision model ("相机碰撞盒照旧" = the box below kept): `eco65_camera_body_replace_v1`
  (`layout_installation.apply_camera_body_replace`, in `tools/remount_eco65_field_mast.py`, config
  `configs/workcells/eco65_camera_body_gemini335l_v1.yaml`) replaces the 19 XD500 camera parts by one box: the Gemini 335L outer
  box (124 x 29 x 27 mm) on the old body's lateral centre, bottom and front planes, united with the old body's envelope (where it
  sits on the mount is not measured), grown 10 mm on every side: 144 x 62 x 88 mm (old 83 x 42 x 68). Snapshot
  `outputs/eco65_native/gemini335l_body_20261214` (`build_snapshot.sh`), execution config
  `configs/workbench/controlled.gemini335l_body_20261214.json`. Pitch mount, mast, model optical frame, the robot-body/mast
  exemption and every threshold unchanged.
- Variants (`make_variants.py SOURCE OUT`, named after SOURCE): `<source>_gemini335l` (field: GEMINI_335L 848x480@30, serial and
  extrinsics empty until the panel's calibration fills both; --check-config lists only these two, planning refuses, the UI and
  the panel run) and `<source>_gemini_body_analysis` (offline: only the snapshot changed). Field tree
  `/home/jd/eco65-field/20261214-a54b14b` (`make_field_tree.sh COMMIT [REF SOURCE]`, from tree 20261214-491d4bb's
  `_eight_norecheck`; start-field.sh uses the newest `<variant>.calib-<session>.json` the panel wrote and says which; start.sh
  points to it, D435i entry 20261214-491d4bb/start-field.sh). Replays at base -X 0.15 m with the final box: 8/8 PLAN_READY on
  `_eight_nostop` and again on `_eight_norecheck` with 491d4bb merged (top 3/3, second layer 2/2, bottom 3/3). Detection and geometry thresholds stay the D435i ones (not evaluated on
  Gemini frames). Physical acceptance NOT_RUN.

# December 13 (night): one base position for the eight cartons - lift, side step into the emptied slot, pull (offline what-if)

User request 2026-12-13: "最近的几个对话都在调试真机测试中的顶3、中2、下3这8箱的连续卸货问题，问题主要集中在"隔远了底层顶吸够不着"和
"隔近了上层箱子无法脱垛"这两大问题上，我要你去解决这两个问题，目前所有的条件、门控和layout都允许你修改", then "机械臂底座的位置只能有一个"
(a two-position answer - top layer at 0.05 m, the lower layers at 0.15 m - was rejected). Offline only; branch
`feat/eco65-eight-carton-20261213` (from 987c853); no native change (dev21); the field tree and the active field configuration
unchanged. Evidence `docs/evidence/20261213_eight_carton/README.md`.

- Far: the second layer's top grip is limited by the arm length (TCP <= ~0.534-0.539 m from the J1 axis, tool down, z 0.28), not by
  the upper-arm gate (45 / 60 / 75 / 180 deg give the same reach). `contact_search.top_contact.precontact_m` (0.02-0.15 m with
  precontact_basis; absent = contact_search.precontact_m) lets the top-grip approach end 2 cm above the top (about 5 cm farther):
  4-6 sealing openings on both second-layer cartons need a base shift of 0.13-0.15 m along -X.
- Near: only the top-layer right carton (+Y side) fails there: its straight pull drives J5 to its limit (J5 = 88.5 deg - J1 with the
  tool along -X); a shorter pull leaves the transfer sweeping over the second layer's top (1.48 mm of 1.5 from the lower carton under
  the taken middle one); a higher outward rise (`detach_outward_rise.amount_m`, 0.01-0.10 m with amount_basis, absent = 1 cm) does
  not help without an elbow flip.
- `detach_side_step.lift_m` + `lift_basis` (0.005-0.05 m; absent = unchanged; with a lift step_m up to 0.20 m): the carton is first
  raised straight up by lift_m (free gap and height overlap judged at the lifted height); an own adjacent contact plane on the stepping
  side whose piece tops out at least 5 mm (`LIFT_PASS_MARGIN_M`) below the lifted bottom is passed over instead of refusing the step.
  Lift, side and outward Pilz LINs are joined by joint-space Bezier corners without a stop (`loaded_merge.chain_corner_path`, equal
  to `corner_path` for two lines). From the state where the TCP has risen lift_m less the first corner's back distance, the
  passed-over pieces leave the detach supports (half-space rules): an adjacent contact plane becomes an ordinary obstacle with the
  full pair clearance (stricter); a support piece already allowed record-only by payload_support_contact (12-07) stays so;
  the detach audit, the merged detach_transfer audit and the detach end precheck are split there (q_start of the after-lift part =
  its first state). Implementer's construction; supersedes for this backup profile only the 12-10 refusal
  OWN_ADJACENT_CONTACT_PLANE_ON_THE_STEPPING_SIDE when the plane is passed over.
- `grip_face_policy {mode: TOP_FACE_AT_OR_BELOW_HEIGHT_ELSE_FRONT, max_top_z_m, basis}` (absent = unchanged; field flow and replay):
  a measured carton with its measured top at or below max_top_z_m is bound to its top face, one above it to its front.
- Variant `single_carton.field_obsR_20261213_eight_single.json` (`make_variants.py`) = `_box233_top_touch` + precontact 0.02 +
  min_sealing_cups 4 + grip_face_policy 0.36 m + detach_side_step step_m 0.14 / lift_m 0.03 (values the implementer's). At a base
  shift of 0.15 m all 8 PLAN_READY: top 3/3 front (right carton lift 3 cm, step 14 cm towards -Y into the emptied middle slot, pull),
  second layer 2/2 top (6 cups, long side X), bottom 3/3 top (9 / 9 / 6 cups); holding capacity record-only PASS. The right
  carton's step needs the middle AND the left carton taken (0.121 m between it and the left carton). The same variant also plans
  8/8 at 0.13 and 0.17 m (at 0.13 m second-layer carton 1 seals 4 cups, holding record-only INSUFFICIENT). Physical acceptance
  NOT_RUN.
- User 2026-12-14 "生成现场树，做真机测试": field tree `/home/jd/eco65-field/20261214-8901493` (make_field_tree.sh from
  20261211-06a8427, the variant regenerated and checked equal to the replayed one; dev21, ROS domain 42; start.sh points to it,
  old entry start.sh.bak-20261214-06a8427); --check-config clean, --ui-smoke rc 0. Field premise: the stack is 0.15 m nearer
  the whole unit (front faces ~0.51 m from the J1 axis, job 51dcb764 ~0.66 m). Not modelled by the replays (same image): from
  the recorded observation start the nearer stack leaves the image - top layer 659 px wide for 640 (left carton's left edge
  ~33 px out), second layer fronts' lower ~25-33 px out, bottom layer fronts below the image and its top faces' front edge just
  out (estimate: measured boxes projected with the original camera pose, README).
- Field job 3e664f7c (2026-12-14, pump off - grip failures ignored by the user) round 3: the left middle carton was refused at
  rest by the right carton's seam returns (adjacent_contact bound to the right carton) whose part over the left carton's top
  the rest-overlap split had put back to category observed, so the 12-10 detach neighbour permission missed it; the right
  carton needs the side step into the emptied left slot. User "修好左箱这个临箱识别缺口，然后再真机测一遍": under
  payload_neighbour_contact such a piece keeps adjacent_contact and its binding (`rest_overlap.target_world neighbour_pieces`,
  1487ad1; implementer's construction of the existing rules, no new criterion; off = unchanged). Offline replay of that frame:
  left PLAN_READY (OUTWARD), then right PLAN_READY (SIDE_OUTWARD into the emptied slot).
  Field tree `/home/jd/eco65-field/20261214-25cf3fb` (same variant and GPU files as 8901493; start.sh points to it, old entry
  start.sh.bak-20261214-8901493); --check-config clean, --ui-smoke rc 0, start.sh --check passed. Physical acceptance NOT_RUN.
- Field job f496bca5 (tree 25cf3fb, pump off): top and second layer planned and run (top carton by SIDE_OUTWARD: centred on
  the J1 axis its straight pull fails, so it is lifted 3 cm, stepped ~14 cm along -Y and pulled); the job ended
  GRIP_FAILED_REPEATEDLY after 3 grip-failed rounds before the bottom layer. User decision 2026-12-14 "目前都在没有开真空泵的条件
  下来测试运动规划，所以把'三轮吸附未确认而停止'的条件去掉": `continuous_job.grip_failed_streak {mode:
  NO_JOB_STOP_EVERY_COMPLETED_ROUND_COUNTS_TOWARD_THE_BOX_COUNT, basis}` (absent = unchanged): no job end on consecutive grip
  failures; every completed round counts toward max_cartons (implementer's reading, so the job still ends at the operator's
  count; `completed` still counts confirmed cartons). Variant `single_carton.field_obsR_20261214_eight_nostop.json`. Field tree `/home/jd/eco65-field/20261214-fbe072a`
  (start.sh points to it, old entry start.sh.bak-20261214-25cf3fb); checks passed. Physical acceptance NOT_RUN.

# December 13 (later): shorter straight pull and early turn for the top-layer right carton (offline what-if)

User request 2026-12-13: "尝试缩短外拉、提前转身这两个办法" (the options left open by the section below). Analysis and offline
options only, robot base 0.15 m along -X (whole unit), no -Y shift; branch `feat/eco65-direct-next-20261209`; no native change
(dev21); the field tree and the active field configuration unchanged. Evidence `docs/evidence/20261213_pull_short_early_turn/README.md`.

- Shorter pull: variant `_box233_pull_short_analysis` = `_box233` + `detach_outward_clearance_m [0.06, 0.02, 0.005]` (6 cm first
  as before, then 2 cm, 0.5 cm beyond the extent along the pull; the 12-02 turn rule unchanged). No code change.
- `detach_transfer_early_turn {mode: TURN_AT_THE_PULL_EXTENT, basis}` (absent = off; PYTHON flow, OBSERVATION_RELEASE_SEPARATE +
  DETACH_TRANSFER_ONE_SEGMENT + detach_pull_extent ALONG_PULL_DIRECTION, config.issues): one more straight profile
  OUTWARD_EARLY_TURN after the OUTWARD ones (before the side step) whose LIN ends at the extent along the pull (rise unchanged);
  in the merged segment the turn starts at the LIN end, rounding a corner extrapolated in joint space by 6 / 3 / 1.5 cm of TCP
  travel along the LIN (loaded_merge.early_turn_path; turn samples inside the joint limits; none: joined at rest as before), and
  the release-point screen of that profile checks the path it would send (turn + joint line, 0.05 deg) instead of the joint line
  from the LIN end. Every other check unchanged. Implementer's construction; supersedes for that profile only the 12-02 "turn
  2 / 1 / 0.5 cm before the end". Variant `_box233_early_turn_analysis`.
- Results: the right carton's straight pull now plans and passes its audit with both (2 cm: J5 166 deg, 0.5 cm: 158, early turn:
  155), but every longitudinal release point fails at the start of the transfer at 1.47-1.50 mm (1.5 mm required): the carried
  carton vs the lower carton under the taken middle carton (its adjacent-contact piece, allowed in the detach only; after a pull
  by the extent only the carton's back bottom edge is ~5 mm from its front edge), vs the right side panel part_341 (4.4 cm at
  rest), vs observed returns. Middle / left unchanged (7.1 / 8.5 s). Second layer still 0/2 (carton 1: link_3 vs valve part_039,
  early turn: still touching carton 0's adjacent piece; carton 0: link_1 / link_2 vs link_5 in the detach audit). Options left to
  the user (not done): record-only contact with that lower carton in the transfer, take the right carton before the middle one.
  Physical acceptance NOT_RUN.

# December 13: robot base along -Y for the top-layer right carton, tool parallel to YZ on the transverse belt, top-grip cups (offline what-if)

User request 2026-12-13: "一是将机械臂底座向-y方向移动，能否解决顶层右箱的直线外拉问题，这点你也去问问“放箱改到横带升降同步”这个对话，二是第二层的
1号箱的正吸失败，改为脱垛后以吸具平行于yz平面的姿态释放到横带上，能否成功？三是第二层的1号箱和0号箱的顶吸成功，吸盘有多少附着到了箱面". Analysis
and offline options only; branch `feat/eco65-direct-next-20261209`; no native change (dev21); the field tree and the active field
configuration unchanged. Evidence `docs/evidence/20261213_base_shift_y/README.md`.

- Robot base along -Y, modelled as the robot alone moving relative to the machine and the stack (the whole unit would push the right
  side panel layout_part_341 into the stack): `site_layout.offline_robot_base_shift {xyz_m, basis}` (offline only; STEP parts at
  -xyz_m in the base frame) + `tools/replay_single_carton_record.py --stack-shift-y-m DY` + the variant's machine coordinates moved
  (release point / region, both belts, side-step walls, channel bounds): `_box233_ybase{05,10,15}_analysis_20261213`, with the 12-12
  base shift 0.15 m along -X. Result: the right carton's straight pull fails at every -Y (0.05 / 0.10 / 0.15 m) at the same point
  (0.225 m of 0.251 m, TCP x -0.284, J1 -88 deg, J5 +/-176 deg): with the tool axis horizontal along -X, J5 is locked to J1 and the
  wrist point reaching x ~-0.06 m (the arm-plane offset 0.0589 m) drives J5 to its limit, independent of Y (explanation from the
  session "放箱改到横带升降同步", confirmed by the replays). Middle / left: planned at 0.05 m; at 0.10 / 0.15 m the carried carton
  hits the right side panel on the transfer line (left at 0.10 m: approach OMPL budget). Options left to the user (criterion
  changes, not done): pull only the extent along the pull (0.191 m), less -X shift (0.10 m: pull passes, transfer hits part_341),
  turn earlier in the merged segment.
- `release_pose.transverse_belts.tool_orientation {mode: TOOL_FACE_PARALLEL_TO_BASE_YZ, basis, carton_bottom_z_m (optional)}`
  (absent = tool -Z unchanged; belt points only): tool axis base -X (plate parallel to base YZ) by the smallest rotation from the
  contact, rolled about base X so that the carried carton stands upright; the belt point is the carton footprint centre; the carton
  bottom at the tool-down rule's height or at carton_bottom_z_m; footprint, IK (detach end first seed, least travel), FK (1 mm,
  0.5 deg) and every later check unchanged. Implementer's reading. Variants `_box233_belt_tool_yz` / `_low` (bottom z -0.12 m).
  Second-layer carton 1 at base -X 0.15 m: no plan with either (belt 356 keeps the TCP at x -0.26 .. -0.30, on the same J1/J5 lock
  line: 10 of 15 fitting points without IK, 5 folded to J3 -155 deg with link_2 vs link_5 1.48 mm on the transfer line; low: no
  native IK; tool +X out of reach; belt 387 0.20 m along Y < the 0.233 m carton).
- Second-layer top grip at base -X 0.15 m (12-12 plans): 3 of 12 cups on the top face for each carton (part_002 / 004 / 006, one
  row); holding capacity record-only HOLDING_CAPACITY_INSUFFICIENT (peel margin 0.155 / 0.171). Physical acceptance NOT_RUN.

# December 12 evening: base moved 0.15 m along -X - front grip of the top and second layers, top and front grip of the bottom layer (offline what-if)

User request 2026-12-12: "在底座沿 -X 移0.15m处，尝试两件事，一是顶层3箱和第二层的2箱，正吸能否成功，二是最底层的3箱，其尺寸和第二层的2箱
一致，只是其长边沿着x轴，试试这3箱的顶吸和正吸能否成功". Analysis and offline options only; branch `feat/eco65-direct-next-20261209`; no
native change (dev21); the field tree and the active field configuration unchanged.

- Base shift as the morning section (`--stack-closer-m 0.15`, whole unit moves). Front grip of the top / second layer taken
  from the 12-11 sweep at 0.15 m (variant `_box233`, front-grip code unchanged since): top layer 2/3 (the right carton's
  0.25 m straight pull ends with the wrist centre near the J1 axis: J1 jumps 20 deg at 90 %); second layer 0/2 (carton 1:
  no release point - link_3 vs tool valve part_039 on 20 of 25 longitudinal points; carton 0: link_5 vs link_1 at the
  pull end).
- Bottom layer (round 4 dets 2/3/4, only their clipped fronts seen): offline synthetic frame
  (`docs/evidence/20261212_base_shift_layers/make_bottom_frame.py`): second layer removed, each bottom carton rendered as a
  cuboid of its own measured face width x the second layer's height 0.156 x length 0.228 along X, top at its measured
  front top edge, own median colour; recorded `offline_synthetic_frame`. Recovery binds them to their top (larger face),
  so the front grip refuses them (SINGLE_CONTACT_NO_FACE_SPANNING_BASE_Y_Z): with tops visible the field variant would
  take none of them.
- `top_grip.rebind_to_front_face` + `tools/replay_single_carton_record.py --front-grip DETS|all` (offline only): a top-bound
  carton is bound back to its measured front (same axis permutation, gripped-face rule on the front: plane + 3 mm);
  `rebind_to_top_face` output unchanged (shared `_rebind`, record keys pinned by a test).
- Results at 0.15 m: bottom top grip 3/3 in one batch (long side along X 9 cups / X 9 / Y 6, front pull 0.29 m then
  transfer); bottom front grip 0/3 (middle / left: the 0.30 m straight pull at TCP z 0.08 drives J3 to its -160 deg limit
  after 0.13 / 0.22 m; right: link_3 vs right side panel part_341 at the approach end), also 0/3 without the upper-arm
  gate (`_box233_gate180_analysis_20261212`). Holding capacity record-only. Physical acceptance NOT_RUN.

# December 12: robot base moved along -X for a top touch of the second layer; why the front grip fails without the pull-in (offline what-if)

User request 2026-12-12 on job 51dcb764 round 4 (second layer, cartons 0 / 1, frame ae234be9): "如果可以移动机械臂的底座，其沿-x移动
多少可以保证对0和1箱的顶吸(一是吸具的长边沿x轴还是y轴，可以根据能否够得着和碰撞情况灵活选择，二是不要求吸盘全都附着到箱面，先保证吸具能碰到
箱子)成功，二是若不拉近箱堆，0和1箱正吸失败的原因是什么，是大臂门吗还是其他原因", then "做完在三维查看器给我看". Analysis and an offline option
only; branch `feat/eco65-direct-next-20261209`; no native change (dev21); the field tree and the active field configuration unchanged.

- A base shift along -X by D is modelled as the 12-11 stack-closer shift (`--stack-closer-m D`): the whole unit (robot, belts,
  side panels, top cover, workspace) moves with the robot. A robot moving alone past fixed panels is not modelled.
- `contact_search.top_contact.placement {mode: IN_FACE_GRID_NEAREST_THE_J1_AXIS_PER_SEALING_COUNT, grid_step_m, min_sealing_cups,
  basis}` (`geometry.top_placement_settings`, PYTHON flow only; absent = unchanged): every listed long_side_toward puts the
  array's long side along that base axis; the array moves in the top face on a grid, and for each number of sealing openings
  (>= min_sealing_cups) the placement with the TCP nearest the J1 axis is one candidate (most cups first, then nearest). Seal
  rules unchanged; grid 0.01 m, one per count and the order are the implementer's. Variant
  `single_carton.field_obsR_20261212_box233_top_touch.json` = `_box233_top_front` + this option (min 1 cup, +X/-X/+Y/-Y).
- Results (`docs/evidence/20261212_base_shift_top_touch/README.md`, collision-checked planner sweep, 1 cm steps):
  - Touch (approach and contact sent paths pass): both cartons from 0.13 m (0.12 m: no approach-end IK; kinematic 0.116 / 0.125 m).
  - Full plan: carton 0 from 0.13 m, carton 1 from 0.15 m (both in one batch from 0.15 m). At 0.13 / 0.14 m carton 1 fails in
    the detach (front pull end: link_2 vs the cups; other profiles native failure / payload into its support / no release).
  - Long side along base X in every plan (reaches about 2 cm farther than along Y). Only 2-3 of 12 cups seal at
    0.13-0.15 m, 5-6 at 0.20 m (holding capacity record-only, not judged).
- Front grip without the pull-in is not failed by the upper-arm gate: with the gate at 45 / 65 / 90 deg the planner uses the
  same 28-38 deg branches. Carton 1 fails on the transfer (forearm link_3 within 5 mm of the tool valve part_039 on all 21
  belt points). Carton 0 fails at the end of its 0.30 m pull (link_5 vs link_1; its 228-229 mm face matched no 175 / 213
  type). Without the gate the first branch is elbow-down (100-103 deg) and the straight pull cannot be planned. With type
  233, carton 1 plans and carton 0 fails on the transfer (link_3 vs its own carried carton). Analysis variants
  `*_gate65/90/180_analysis_20261212.json` (`make_gate_off_variants.py`). Physical acceptance NOT_RUN.

# December 11 evening: carton type 233, stack pulled closer offline, top grip of the second layer (offline what-if)

User request 2026-12-11 on job 51dcb764: "一是加入233×160×133mm 的箱，二是尝试把箱堆拉近后，再测试第二层的顶吸和第一层的正吸",
with "第一层说的是顶层，第二层说的是顶层下面的那一层" (top layer: the 3 cartons of rounds 1-3, frame 0860883c; second layer:
round 4 cartons 0 / 1, frame ae234be9). Branch `feat/eco65-direct-next-20261209`; every item an explicit switch or an
offline tool option, default off; no native change (dev21); the field tree and the active field configuration unchanged.

- Carton type LARGE_233 [0.233, 0.160, 0.133] (third entry of `missing_boundary_policy.carton_types`) with
  `max_carton_extent_m` 0.23 -> 0.25 (implementer's value): variant `single_carton.field_obsR_20261211_box233.json` =
  `_belt_release` + both (`docs/evidence/20261211_stack_closer/make_variant.py`). Round 4 cartons 0 / 1 match it.
- Offline only: `tools/replay_single_carton_record.py --stack-closer-m D` moves the frozen camera pose +D along base X
  (every measured return comes D nearer; STEP layout, workspace and robot unchanged; recorded `offline_stack_shift`; the
  camera's own view of a nearer stack is not modelled). `--top-grip DETS|all` rebinds measured boxes to their measured
  top face (`single_carton/top_grip.py`): the gripped top takes the gripped-face rule of 11-21 (measured top = fitted top
  plane, envelope top = plane + 3 mm or the highest accepted sample; was the default-size growth, ~10.5 mm above it).
- `contact_search.top_contact` (top-face-centre candidates, ported from a2137ed; PYTHON flow only) and its option
  `detach {mode: HORIZONTAL_ALONG_THE_MEASURED_FRONT_FIRST, rise_m, basis}`: a top-gripped carton is first pulled out
  horizontally along its measured front by its extent along it + the first outward clearance, rising rise_m (0.01 m),
  before the unchanged profiles. Implementer's proposal pending the user. Variants `_box233_top` and
  `_box233_top_front` (offline only).
- Offline results (`docs/evidence/20261211_stack_closer/README.md`): top layer front grip 3/3 at 0-0.05 m, 2/3 at
  0.10-0.20, 1/3 at 0.25, 0/3 at 0.30; second layer front grip 1/2 at 0-0.05 m, 0/2 from 0.10 m (link_3 vs tool
  part_039); second layer top grip unreachable below 0.25 m (precontact 0.06 m above the top), 0/2 with the existing
  profiles, with the front pull 1/2 / 2/2 / 1/2 at 0.25 / 0.30 / 0.35 m. No single distance serves both layers.
  Physical acceptance NOT_RUN.

# December 11 late afternoon: release on a transverse belt when no longitudinal point passes (current active override)

User request 2026-12-11 on round 4 of job 51dcb764 (frame e0db8266, cartons 0 and 1 NO_COMPLETE_PLAN): "一是0号和1号可以尝试顶吸，
吸具的长边平行于x轴或y轴都行，二是0号和1号可以放横带，两条短的，平行于y轴的传送带，都是横带". Branch
`feat/eco65-direct-next-20261209`; explicit switch, default off; no native change.

- Top suction not implemented: tool straight down, the TCP reaches at most 0.556 m from the J1 axis at z 0.29 m (0.626 /
  0.672 / 0.695 m at z 0.20 / 0.10 / 0.0, either long-edge direction; `docs/evidence/20261211_belt_release/top_grip_reach.py`);
  the tops of cartons 0 / 1 are 0.66-0.79 m away, the farthest cup still ~3 cm short of the near edge.
- `release_pose.transverse_belts {mode: AFTER_THE_LONGITUDINAL_REGION, belts: [{id, x_m, y_m, top_z_m, geometry_basis}],
  step_m, reserve_m, basis}` (OBSERVATION_RELEASE_SEPARATE only): after the position_region points, grid points (step 0.02 m,
  centre first) on layout_part_356 and layout_part_387 (STEP rectangles with the site lift) are screened with every
  unchanged check (release height rule, tool down, edge alignment, transfer line, loaded endpoint, layout clearance, empty
  return); a belt point is used only with a turn whose carried measured box footprint lies inside the belt shrunk by
  reserve_m (0.01 m) - checked before IK (CARRIED_CARTON_FOOTPRINT_NOT_INSIDE_THE_TRANSVERSE_BELT). The belts lie below the
  workspace floor (z -0.15 m) and are not world objects; the released carton is still modelled landing on that floor
  (~0.12 m above the belt surface). Step and reserve are the implementer's values. In the STEP, 387 is 0.29 m along X and
  0.20 m along Y (its nuts suggest it runs along X), unlike "都平行于 y 轴": pending the user.
- Variant `single_carton.field_obsR_20261211_belt_release.json` = `_speed_half` + this switch (`make_variant.py`), dev21.
  Offline replay of round 4: carton 1 PLAN_READY on belt 387 (point (-0.322, -0.293), turn -119 deg, 8.0 s); carton 0
  unchanged (detach end: link_1 vs link_5 after a 0.30 m pull - both cartons' 228-229 mm face matches no carton type, so
  the pull takes the largest extent; a release point cannot help). Physical acceptance NOT_RUN.

# December 11 afternoon: why a job stopped, in the 3D viewer (record only, display only)

User request 2026-12-11 "把作业停下的原因，做到三维查看器里" (job 4d2f25f8 of tree 20261211-06a8427 ended NO_ELIGIBLE_TARGET).
No decision, threshold or plan changed. Branch `feat/eco65-direct-next-20261209`.

- Always on, record only: a continuous job that ends at a round's observation before that round has a task record
  (NO_TARGET_DETECTED, NO_PLANNABLE_TARGET, NO_ELIGIBLE_TARGET, ONLY_GRIP_FAILED_TARGETS_LEFT) writes that frame
  (standing: `write_standing_diagnostic` state JOB_STOP_FRAME; operator observation: its own task record) and names it
  in the round (`stop_frame`, event `stop_frame_recorded`); a write failure is recorded, the job ends as before.
  Effective from the next field tree.
- `tools/view_field_failures_in_sim.py` + `tools/viewer_job_stop.py`: a job list (time, cartons taken, why it stopped),
  the stop round as an entry with the end in words (batch ends, recheck shift in mm, grip-failed rounds, pressed / unseen
  cartons), pressed lower cartons (light purple, demoted envelope) and unseen ones (amber, visible returns only) drawn in
  3D, the cartons on top of a chosen pressed one red. Older jobs without the stop frame show the previous batch head
  frame without its taken cartons, said so. Evidence `docs/evidence/20261211_job_stop_viewer/`. Physical acceptance NOT_RUN.

# December 11 noon: half the rated joint speed, tracking allows trailing along the path (current active override)

User decisions 2026-12-11: "三是打开新做的第三和第四条，四是把机械臂运行速度提到正常速度的0.5。改完后重新建树"; asked about
the tracking monitor (at that speed the measured 17-72 ms feedback lag gives 4-8 deg against the 3 deg / 0.10 s stop),
chose "0.5 + 允许滞后". Supersedes "speed 0.10 rad/s and acceleration 0.20 rad/s^2" (every earlier section) under
this switch. Branch `feat/eco65-direct-next-20261209`; explicit switches, default off; no native change.

- `motion_limits {mode: CONTROLLER_RATED_FRACTION, fraction 0.5 (cap), rated_velocity_deg_s, rated_acceleration_deg_s2,
  rated_basis, basis}` (single_carton/motion_limits.py): planning (native joint_limits parameters) and send (prepare)
  limits = fraction x the controller's own report (rm_get_joint_max_speed [180,180,225,225,225,225] deg/s,
  rm_get_joint_max_acc 600 deg/s^2), never above the URDF velocity; execution still checks the controller limits.
  Pilz LIN Cartesian limits unchanged (no Cartesian rating reported).
- prepare's command step guard 0.002 rad becomes max(0.002, velocity limit x period) (unchanged at 0.10 rad/s). The C++
  native_prepare.h keeps 0.002 rad: config issue for > 0.4 rad/s with prepare_implementation NATIVE_LIBRARY.
- `tracking_lag_allowance {mode: ALONG_PATH_WITHIN_LAG, max_lag_s 0.15, basis}` (controlled/engine.py, passed to the
  execution process): tracking error = smallest deviation from the commands sent within max_lag_s before the feedback
  receipt; the 3 deg / 0.10 s rule unchanged on it. 0.15 s is the implementer's value (measured max lag 125 ms).
- Variant `single_carton.field_obsR_20261211_speed_half.json` = `_grip_retry` + both + prepare_implementation PYTHON
  (`docs/evidence/20261211_speed_half/`), dev21. Offline replay of frame 95dddafb: both cartons planned, motion
  66.8 -> 7.2 s and 74.9 -> 7.8 s, peak 106.9 deg/s. Physical acceptance NOT_RUN.

# December 11: grip-failed carton searched again at the next look, looser recheck between cartons (current active override)

User decisions 2026-12-11 after field job 5d1d12cc of tree 20261210-0ad9b02 (vacuum pump off, every grip failed): "三是抓取
失败是正常的，'箱间深度复核'是不是太严格了，四是'本次作业吸附失败过'，这条取消，失败箱子仍然要进下一轮的规划". Items one ("大臂门可以
适当放开") and two ("吸盘没有对准箱面") are analysed only, answer pending. Everything below stays in force unless named here.
Branch `feat/eco65-direct-next-20261209`; explicit switches, default off; no native change.

- `continuous_job.grip_failed_target` mode SEARCHED_AGAIN_NEXT_OBSERVATION: inside the batch as SKIP_REST_OF_JOB (the
  failed carton stays in place, the next carton of the frame is planned again with it and rechecked); a later observation
  searches it again in the normal order. Supersedes, under this mode, 12-07 "not searched again in this job";
  GRIP_FAILED_REPEATEDLY (3 consecutive) unchanged.
- `continuous_job.batch.recheck_tolerance {mode: MASK_EDGE_BAND_AND_SPECKLE, target_edge_band_px 7, coherent_pixels 30,
  basis}` (batch.recheck_tolerance_settings): target_unchanged judges the next carton's mask without a 7 px border band
  (4 mm / 5 % / colour / 95 % coverage unchanged); the free-space item fails only on a coherent new region >= 30 px (was
  9; 4 mm, taken space and sweep unchanged). 7 / 30 px are the implementer's values. On 5d1d12cc batch 1 both failed items
  pass (7.5 % -> passes inside the band; largest new region 12 px).
- Variant `single_carton.field_obsR_20261211_grip_retry.json` = `_side_step` + both
  (`docs/evidence/20261211_grip_retry/make_variant.py`), dev21. No field tree yet; replays wait for the field UI to close.
  Physical acceptance NOT_RUN.

# December 10 night: side step before the outward pull for a wall-side carton; field tree (current active override)

User decision 2026-12-10, on the proposal "靠箱壁的左箱或右箱，若走直线会碰到箱壁，可以考虑先沿着y轴横向移动再沿+x脱垛。以左箱为例，
可以先向+Y运动再沿+X脱垛" and the implementer's reply (the straight pull never touched the wall in the records; a backup
after the straight profiles, 3 cm away from the wall within the free gap, the corner rounded without stopping): "按这个做，
然后生成新的现场树，做真机测试". Everything below stays in force unless named here. Branch `feat/eco65-direct-next-20261209`;
explicit switch, default off; no native change (install/moveit-dev21 as neighbour_detach).

- `detach_side_step {mode: AWAY_FROM_SIDE_WALL_THEN_OUTWARD, step_m, min_step_m, margin_m, walls_base_y_m, walls_basis, basis}`
  (side_detach.py; OBSERVATION_RELEASE_SEPARATE + DETACH_TRANSFER_ONE_SEGMENT, PYTHON only): after every straight outward
  profile failed, a carton with no measured carton between it and its nearer side wall (left inner face y -0.497, right
  +0.210, STEP parts 072 / 341) first moves along the gripped face's horizontal in-plane axis away from that wall by
  min(step_m 0.03, free gap - margin_m 0.005) - the gap to the nearest scene object on that side whose depth and height
  ranges overlap the carton's by >= 2 cm; not tried below min_step_m 0.01 or when one of the carton's own adjacent
  contact planes is on that side (the native 0.4 mm rule) - then is pulled out like OUTWARD (extent along the pull +
  clearance, same rise). Both legs are native Pilz LINs joined by a joint-space Bezier corner 1 cm before / after the
  junction without stopping (loaded_merge.corner_path), timed as one path (joint limits; LIN Cartesian limits along the
  path tangent - unchanged for straight detaches), audited in full as the detach (`detach-side`), and joined to the
  transfer as one segment (turn not before side step + extent along the pull). Supersedes, for this backup profile only,
  the 11-28 code default "正吸的脱离方案只能是走直线". All values are the implementer's.
- Variant `single_carton.field_obsR_20261210_side_step.json` = `_order_pieces` + this switch
  (`docs/evidence/20261210_side_step/make_variant.py`). Replays of the 3 frames still failing: unchanged (1/6; where the
  side step was tried an own adjacent plane refused it, now judged before). Of 47 searched cartons only 1 qualifies
  (d2cb0744 carton 3); a forced diagnostic replay (straight profiles removed for that carton only) planned 3/3 with the
  side step, corner and turn without a stop and every audit passing.
- Native request timeouts in replays (contact Pilz ladder 120 s, PIPELINED_AUDIT_WORKERS_EXCEED_POOL) happened only while
  another session's simulation workers ran in the same default ROS domain 0 (workers hung after loading the robot
  model); with an own ROS_DOMAIN_ID the same frames planned normally. The new field tree's start-field.sh sets
  ROS_DOMAIN_ID=42 (the UI, camera and robot use no ROS; workers talk to the UI over standard input / output).
- Field tree built by `docs/evidence/20261210_side_step/make_field_tree.sh` from 20261209-a1fb97b (variant chain
  rest_seam -> neighbour_detach -> order_pieces -> side_step, install/moveit-dev21). Physical acceptance NOT_RUN.

# December 10 evening: taken cartons' seam pieces removed, two-carton layer left first (current active override)

User decisions 2026-12-10 on the analysis of the 6 cartons still unplanned after neighbour_detach (and the proposals made
for them): "一是删掉已取箱的残块，二是若一层只有两箱，那就先左后右，三是接近段大臂往后倒按你说的来"; item three withdrawn the
same day once told that the arm stops at the via: "接近段大臂往后倒，到后倒点停一下，这不可接受，我会手动调整初始时的姿态，让直线
接近不会再撞到左壁" (approach_via_point stays the 12-02 code default DISABLED; no back-tilt option was kept). Replays: "一是
不等，二是只重放失败的". Everything below stays in force unless named here. Branch `feat/eco65-direct-next-20261209`;
explicit switches, default off; no native change (install/moveit-dev21 as neighbour_detach).

- `continuous_job.batch.taken_carton_pieces {mode: REMOVED_WITH_TAKEN_CARTON | KEPT, max_distance_m, basis}` (batch.py,
  absent / KEPT = unchanged): in the batch predicted scene an adjacent-contact piece made from observed returns, bound to
  a carton still on the stack, is removed when the nearest measured carton of the batch-head frame to it (other than the
  one it is bound to; vertex distance to the envelope) is a taken one within max_distance_m (0.01 m, implementer's
  value): it is that touching neighbour's returns at the contact plane and the neighbour is gone. Pieces bound to a taken
  carton, pieces cut from neighbour shadows or measured cartons, and every other object are unchanged; recorded in
  `batch_prediction.taken_carton_pieces`.
- `continuous_job.target_order.two_carton_layer {order: LEFT_THEN_RIGHT, basis}` (TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT only):
  a layer with exactly two detected cartons (its height band, measured or not) is taken left first, then right
  (rule TWO_CARTON_LAYER_LEFT_THEN_RIGHT); supersedes there the middle rule and the 12-07 middle tie "先右后左". Layers of
  one or of three and more cartons are unchanged (middle, left, right with the middle tie).
- Variant `single_carton.field_obsR_20261210_order_pieces.json` = `_neighbour_detach` + the two
  (`docs/evidence/20261210_order_pieces/make_variant.py`); needs dev21. The left-carton batch heads keep the recorded
  observation start in the offline replays (the user adjusts the start pose in the field). Replays of the 5 frames with
  failures only (no memory gate, user "把2.5 GB的内存关掉"): 5/12 -> 7/12 (466f306f and 5303a106 3/3 after the seam
  pieces left with the taken middle carton; 102f3c75 / 96cc70b2 0/2 and fd7b6a12 1/2: the left batch head from the
  recorded start still fails its contact). The 4 two-carton frames that were 2/2 (09e91ca0, 62c18414, 67e09be3,
  e04a89d7) now start with the left carton and were not replayed. Physical acceptance NOT_RUN.

# December 10: the carried carton may touch its neighbouring cartons in the detach (current active override)

User decision 2026-12-10, on the analysis of the 16 cartons the offline replays of the 12-09 field frames still left
unplanned: "现在来解决16 箱规划不出来的事。一是脱垛段允许被抓箱与其临箱接触，这可以解决重叠、相交的问题。现实中的箱子，是不可能
出现重叠、相交的。二是原生规划超时、原生规划失败的原因是什么。三是转运线离侧挡板太近，是不是又规划了J1顺时针转运的线路而撞到了右
挡板 ...". Everything below stays in force unless named here. Branch `feat/eco65-direct-next-20261209`; explicit switch,
default off.

- `payload_neighbour_contact {mode: PAYLOAD_NEIGHBOUR_CONTACT_DETACH_RECORD_ONLY, reach_m, basis}` (payload_neighbour.py;
  native capability `payload_neighbour_record_only_v1`, built into `install/moveit-dev21`, never `install/moveit`): in the
  detach stage only (the straight pull, and the detach part of a detach_transfer segment) the carried carton vs every
  neighbouring carton is an allowed pair; robot, tool and cups keep every rule; approach, contact, transfer and the
  returns are unchanged. Implementer's reading pending review: a neighbouring carton is a measured carton envelope, an
  adjacent-contact piece (a touching neighbour's returns at a contact plane, also when made from observed returns), an
  unresolved carton volume or a neighbour shadow within reach_m (0.02 m, implementer's value) of the target envelope at
  rest, other than its own supports and support bodies (they keep their rules); observed returns not bound as adjacent
  contact, layout and boundaries keep every rule. The at-rest overlap check before the search records such an overlap
  (`payload_neighbour_contact` in `*-payload-rest-check.json`) instead of refusing; each detach sent path is checked again
  without the permission as a record only (`*-payload-neighbour-contact.json`).
- Variant `single_carton.field_obsR_20261210_neighbour_detach.json` = `_rest_seam` + this switch
  (`docs/evidence/20261210_neighbour_detach/make_variant.py`); needs dev21. dev21: `m710_clearance_test` optimized /
  reference, `check_eco65_single_carton_native.py` and `tools/check_payload_neighbour_native.py` pass. Offline replays of
  the same 18 frames: first-layer cartons planned in the same frame 32/48 -> 42/48, no frame worse.
- Analysis only (no change, reported to the user): the 3 approach "timeouts" and 3 contact failures are batch heads from
  the observation start on the left carton: the first IK branch's approach (direct line, observation via, Pilz) brings
  cup lip part_002_lip within 1.5 mm of left side panel layout_part_072 at J1 63-65 deg, then OMPL's 5 s budget runs
  out, or the second branch's 6 cm contact LIN drives J3 towards the stretched elbow (Pilz: joint_2 / joint_3 limits even
  at 5 % speed). The transfer lines are J1 counterclockwise (towards the belt) except the 2 release points per target
  whose IK takes J1 ~-86..-90 deg (clockwise, they reach the right side panel layout_part_341). With the J5-negative grasp
  branch J4 turns ~280 deg (limit +/-178 deg) and lifts the carton to 0.80-0.85 m against the top cover layout_part_125
  (z 0.800 m); with the J5-positive branch the carton sweeps sideways into the left neighbour not yet taken (102f3c75)
  or ~6 mm seam fragments left by the taken ones (466f306f). Physical acceptance NOT_RUN.
- 3D viewer (user "把现在成功和失败的，都做到三维查看器里", display only): `tools/view_field_failures_in_sim.py` replays, for a
  failed carton, each kind of line its search rejected (stage + object hit, from its own records, `tools/viewer_failure_paths.py`)
  up to the failing state with the hit object red, and for a planned carton its plan with the detach neighbours orange and
  the record-only findings; each carton in its own search world. Command in `docs/evidence/20261210_neighbour_detach/README.md`.

# December 9 night: lower top edge and side-by-side seams, failure reasons in the 3D viewer, field timing (current active override)

User decision 2026-12-09 (after field jobs 9bfd2c65 and 16:38-16:53 of tree 20261209-a1fb97b, most ending NO_COMPLETE_PLAN):
"一是修这两处包络（下层顶边、并排侧边），二是把规划不出来的原因做到三维查看器里，三是统计最近几次执行时的耗时，看前期的改进是否落实到位".
Everything below stays in force unless named here. Branch `feat/eco65-direct-next-20261209`; both geometry items are explicit
switches, default off; no native change.

- `geometry.resting_lower_policy {mode: LONE_FACE_ENVELOPE_FOOTPRINT_HEIGHTS_AT_UPPER_CENTRE, basis}`: in the resting-lower
  test (stack_support.demote_resting_lowers) a lone face (depth_measured False, 1 mm placeholder) uses its collision
  envelope's horizontal footprint, and the lower's top face and the upper's bottom face are compared at the upper's centre
  (each on its own plane; the boxes lean 2-5 deg); tolerances unchanged. The continuous job's "carton resting on top" order
  test uses the same footprint (this also fixes the bottom row searched under the middle layer, job 86949658).
- `geometry.measured_neighbour_seam_policy {mode: MISSING_EDGE_AT_SEAM_BETWEEN_MEASURED_FACES, max_gap_m: 0.02, basis}`
  (neighbour_seam.py, after non-interpenetration): a side toward a side-by-side measured neighbour (same layer, vertical
  overlap >= 3 cm, fronts within 5 cm, gap -5 mm .. 2 cm) without a depth boundary of its own (missing boundary, seam/colour
  policy, or only the non-interpenetration cut) ends at the middle of the gap, never inside the measured box; a neighbour
  side with evidence bounds it instead. That seam is also the side's adjacent contact plane (the neighbour is clipped to it
  and bound as adjacent_contact: payload only, detach only, 0.4 mm), as a plane found from the neighbour's returns.
  max_gap_m 0.02 and the limits are the implementer's values. Supersedes, under this switch, the "own returns inside the
  envelope" growth only where it crosses the seam.
- Always on (bug fixes, no decision change): convex_clip.mesh keeps only vertices on hull facets (a vertex on no facet made
  the native scene refuse the whole frame, "Not all vertices are connected"); a plan that succeeds after earlier targets
  failed records them in `skipped-target-failures.json` (record only).
- 3D viewer `tools/view_field_failures_in_sim.py` (job rounds or `--replay` batch outputs): each searched carton's outcome and
  reason, the overlapped objects / nearest layout part highlighted, the frame's RGB labelled by outcome.
- Variant `single_carton.field_obsR_20261209_rest_seam.json` = `_direct_edge_nolock` + both switches
  (`docs/evidence/20261209_rest_seam/make_variant.py`). Timing of the recent field runs: `docs/evidence/20261209_timing/`.
  Physical acceptance NOT_RUN.

# December 9: next carton straight from the release pose, carton edges along base X/Y at release (current active override)

User decisions 2026-12-09 after field job 86949658 of tree 20261208-bf91403 (both top cartons GRIP_PRESSURE_TIMEOUT at -2 kPa,
the arm ran each round empty; between cartons it went back to the observation start): "先解决问题一，前箱释放完，直接去下一箱";
then "我补充一点，释放时要求箱子的边要平行于x轴或y轴，这样才能被纵带很好的运走". Everything of the sections below stays in force
unless named here. Branch `feat/eco65-direct-next-20261209` (from 80cbcbf); both explicit switches, default off; no native change.

- `continuous_job.batch.next_carton_start {mode: RELEASE_POSE_DIRECT | OBSERVATION_START, basis}` (absent = OBSERVATION_START,
  unchanged): the next carton of a batch is planned from this carton's planned release pose (`q_start` = its `q_release`; the
  empty return keeps the batch head's J1, `observation_return.j1_rule` OBSERVATION_START_ARM_WITH_BATCH_HEAD_J1). After the
  release confirmation the arm waits empty at rest at the release pose (cycle state WAIT_NEXT_CARTON_AT_RELEASE) until that plan
  is ready; the round then completes there (`ended_at` RELEASE_POSE_DIRECT_TO_NEXT_CARTON) and the next approach starts from
  the release pose. Supersedes, under this switch, "COMPLETE only back at q_start" (11-22) and the 6d local depth recheck
  between cartons (B1, 12-03) for such a carton: the link_1 camera sees the stack only at the batch head's J1, so the recheck
  is not run (recorded NOT_RUN_CAMERA_NOT_AT_BATCH_HEAD_VIEW_USER_DECISION_2026_12_09; the user chose the direct move after
  being told "批内每箱之间不再有复核"). Implementer's reading pending user review: a grip-failed round, no / expired plan, an
  expired batch frame, a start offset beyond the hard cap (or one needing an approach with a via) take the planned empty
  return as before (a grip failure then runs the unchanged S flow with its recheck); the batch's last carton returns as before;
  a round that completed at the release pose without the next carton starting ends the job ARM_AT_RELEASE_POSE (the job never
  moves the arm by itself; the operator uses "移到观测起点"). Needs OBSERVATION_RELEASE_SEPARATE, return_to
  OBSERVATION_START_KEEP_J1, withdraw NONE and pre_execute_visual_recheck disabled (`config_issues`). Start check unchanged
  (0.02 deg, hard cap 0.5 deg; measured release offsets 0.003-0.011 deg on 13 field releases of 12-07/12-08).
- `release_pose.edge_alignment {mode: CARTON_EDGES_PARALLEL_TO_BASE_XY, basis}` (OBSERVATION_RELEASE_SEPARATE only; absent =
  unchanged): the tool still faces -Z at the same region point and height rule; the release pose is turned about the
  vertical through the TCP by the smallest angle (|turn| <= 45 deg) that puts the carried carton's horizontal edges along
  base X/Y, then +90 / -90 / 180 deg when that has no valid IK solution; FK evidence of the edge angle within 0.5 deg
  (implementer's value). The carton orientation is the measured one carried rigidly from the contact (its error stays).
- Variant `single_carton.field_obsR_20261209_direct_next.json` = multi_type + both (`docs/evidence/20261209_direct_next/
  make_variant.py`). Offline replays of 8 real frames (`replay-summary.json`): same in-batch feasibility as multi_type, no
  approach via, release edges 0.00 deg (multi_type -34..+43 deg); about 2.6-2.8 s saved per in-batch carton (one 11 s) because
  J4 turns about 130 deg from the tool-down release to the grasp. User "先建现场树": merged with
  `fix/eco65-standing-force-after-stop-20261209` (19a2cd3); field tree `/home/jd/eco65-field/20261209-a1fb97b`, variant
  `single_carton.field_obsR_20261209_direct_edge_press15.json` (= memory_press15 + both switches, dev20); start.sh points to
  it. Physical acceptance NOT_RUN.
- Field 15:32-15:37 (no motion): user "防护要求的 4 GiB，这个先取消" and, for the execution process memory lock (job 1ccf5507:
  MemoryError in the execution process with 7 GiB available, mlockall(MCL_FUTURE) against RLIMIT_MEMLOCK 3.87 GB), "一起关掉":
  variant `single_carton.field_obsR_20261209_direct_edge_nolock.json` = direct_edge_press15 with memory_guard
  start_min_available_gib null and lock_execution_memory false (preplan 2 GiB yield and oom_score_adj 500 kept);
  start.sh and the tree's start-field.sh use it. Supersedes those two items of the "December 9 evening memory guard" section.

# December 9 evening memory guard, approach 5 mm further (current active override)

User decisions 2026-12-09: "一是内存耗尽导致停机这一点，要从软件上加防护，二是接近段需要吸盘再多压向箱体5mm，你改一下标定文件".
- `memory_guard {mode: ENABLED, basis, lock_execution_memory, start_min_available_gib, preplan_min_available_gib,
  planning_oom_score_adj}` (absent/DISABLED = unchanged): the execution process mlockall(CURRENT|FUTURE|ONFAULT) plus
  every readable file mapping, refusing a submit when the lock is missing or its RLIMIT_MEMLOCK headroom < 512 MiB; no
  cycle start below start_min_available_gib MemAvailable (nothing started, plan left valid); a batch preplan cancelled
  below preplan_min_available_gib (batch NEXT_NOT_PLANNED); planning process and native workers oom_score_adj raised.
  Field variant values 4 GiB / 2 GiB / 500 are the implementer's, pending user review. No monitor threshold changed.
- `camera_extrinsics_field_correction.distance_m` 0.010 -> 0.015 (the extrinsics file unchanged; the whole measured scene
  moves 15 mm farther along the camera heading, neighbours and supports included).
- Variant `single_carton.field_obsR_20261209_memory_press15.json` (= multi_type + these two; generator and tree script
  `docs/evidence/20261209_memory_guard`), field tree `/home/jd/eco65-field/20261209-ecfa1c1` (start.sh points to it).
  Physical acceptance NOT_RUN.

# December 9 forced standing observation after a stopped cycle (bug fix, always on)

User report 2026-12-09 after field task b767173e (14:24, tree 20261208-bf91403): the approach stopped SDK_SEND_OVERRUN (one
SDK call 2.83 ms > the unchanged 2 ms; the field PC was out of memory, OOM 4 s later; feedback and pressure on time), then
"立即观测" and new jobs never got an observation. Decision "提交并建新现场树". `StandingObserver` now keeps a forced
request's force through its build (it was cleared before the build, so a FAILED/CANCELLED cycle cancelled every forced
build until the UI restarted); the force still only gives up the stopped cycle's reset start, never a running cycle, a
held load or an unconfirmed stop. Branch `fix/eco65-standing-force-after-stop-20261209` (from 80cbcbf), field tree
`/home/jd/eco65-field/20261209-5f64ab1` (start.sh points to it) = 20261208-bf91403's variant and dev20 unchanged; evidence
`docs/evidence/20261209_standing_force`. No threshold changed; physical acceptance NOT_RUN.

# December 8 evening: carton types, own supports, multi-layer unloading preparation (current active override)

User decisions 2026-12-08 after the field jobs 18:12-18:23 of tree 20261208-a86f6eb (larger cartons all refused
MEASURED_BOX_EXCEEDS_CONFIGURED_MAXIMUM_EXTENT at 0.20 m; the old cartons refused by the native worker
SINGLE_CARTON_PAYLOAD_SUPPORT_OBJECT_INVALID): "一是要做多箱型，大箱子的尺寸是长213mm*宽140mm*高113mm，二是'任何物体只要
顶面贴着箱底（0.4 mm 以内）就算支撑'，这个条件是不合理的，现在要开始做多层连续卸货了（卸完一层再卸下一层），每一层的每个
箱子都要识别和规划出来"; then, asked: carton type by "按测得的面匹配", the bottom row cut by the image border
"截断边按箱型补全", and on the front and top of one carton recovered as one face "正面和顶面被分割成了一块，这是明显的错误，
要去解决". Everything of the sections below stays in force unless named here. Branch
`feat/eco65-multi-type-support-20261208` (from 3659fdb); every item an explicit switch, default off; no native change.

- `geometry.missing_boundary_policy.carton_types {types: [{name, size_m}], face_match, basis}` (first type = size_m):
  SMALL_175 [0.175, 0.133, 0.113], LARGE_213 [0.213, 0.140, 0.113]. face_match SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION:
  a face span within the thickness check tolerance (12 mm) of a type edge counts as that edge in any orientation, the
  remaining edge is the thickness; most matched spans, then the smallest error; within 5 mm the larger type and
  thickness (133 vs 140 is not separable: the larger); an unmatched span stays a lower bound; two matched face spans are
  not overruled by a measured side depth (a top seen continuing into the coplanar top behind); the envelope still grows
  over every own return. Supersedes, under this switch, the LENGTH_WIDTH_FACE_TOWARD_ROBOT facing (12-07, the lower row
  showed its 113 mm high face) and task 3.4 "an unevidenced edge takes the largest consistent edge" where a span matches.
  The loaded payload layout clearance judges a non-first type with its size (the first keeps 177x134x113, 12-01).
- `geometry.max_carton_extent_m` 0.20 -> 0.23 in the variant (213 + 12 mm tolerance, implementer's value).
- `own_support_binding {mode: BOUND_SUPPORTS_ONLY, basis}`: own supports are the bound ones (stack support body,
  rest-overlap pieces, adjacent contacts) and a measured support surface (observed_support) that is the target's own or
  within 0.06 m of its footprint; other objects never become supports by their height (saved records: 21 objects
  14-21 cm beside the target were bound by the old rule, every own support kept). The record-only list of
  payload_support_contact keeps only the categories the native worker accepts (bug fix, always on).
- `geometry.face_common_edge_policy {mode: SAMPLES_BEYOND_ADJACENT_FACE_NOT_THIS_CARTON, basis}`: face-plane samples on
  the far side of an accepted adjacent face's plane (more than max(4 mm, 3 x residual)) are not this carton (measured
  face, envelope samples, own-surface extension); frame d3568bd4 det 3: 221 x 209 -> 143.5 x 209.6 mm.
- `geometry.image_border_policy {mode: CLIPPED_EDGE_AT_CARTON_TYPE, basis}` (needs carton_types): a mask at the image
  border is not refused BOX_ENVELOPE_CLIPPED_BY_IMAGE; its clipped edges are missing boundaries at the matched type.
- `geometry.adjacent_contact_policy.lone_face_depth: FRONT_FACE_BAND` (with `lone_face_basis`; the variant writes the
  code default plus this option): for a lone face (1 mm placeholder thickness) the measured touching neighbour's
  returns are counted in the front face plane band (4 mm) instead of +/-0.5 mm; frame 75149a21: two large cartons
  standing 7.5 mm apart overlapped 8-17 mm at rest without it. Measured sides unchanged.
- `geometry.side_beyond_type_thickness_policy {mode: CARTON_BEHIND_BEYOND_THE_TYPE_THICKNESS, basis}` (needs the span
  face match; user 2026-12-08 on the 3D viewer, frame d3568bd4: "3号箱子，其实是两个同尺寸的箱子沿x轴并排放，把两个箱子
  识别为了一个。旁边的7号箱也是同样的情况（8号箱子就是后排被挡住的箱子）"): when both face spans match one type and the
  side measured deeper than that type, side samples beyond the type thickness + 5 mm are the carton behind (they stay
  scene returns, out of the cuboid consistency check); measured box and envelope stop there (det 3: 130 -> 118 mm).
- The 3D viewer shows the frame's RGB and, for 改后, the frame's batch planned offline (`tools/batch_feasibility.py`, the
  first layer in the job's order, carton k on the predicted scene); a lower carton with a recognised carton resting on it
  (RESTING_UNDER_RESOLVED_UPPER) is shown as "下层·被压（这轮不抓）", not as refused. The continuous job is unchanged: one
  observation per batch (the first layer's measurable cartons), re-observation after the batch, layer by layer.
- Variant `single_carton.field_obsR_20261208_multi_type.json` = field_merge + all of the above
  (`docs/evidence/20261208_multi_type/make_variant.py`); 3D comparison viewer `tools/view_multi_type_in_sim.py`.
  Physical acceptance NOT_RUN.

# December 8 one field tree from the merged trunk (in force where not superseded)

User decision 2026-12-08, on the review of every session's changes: "除了'放箱改到横带'和'双相机视觉重叠区融合'这俩外，
其余都合并并建树，K=1不打开，你提到的可清理的东西都可以清掉". Everything of the sections below stays in force.

- Merged into `feat/v0.6-eco65-ubuntu-real-integration`: `feat/eco65-field-20261207b` (supports record-only native
  dev20, grip-failed skip, right first, start_rebind), the remote detector / VLM exact-read fix
  (`claude/fervent-robinson-850f6c`), `feat/eco65-batch-unseen-behind-20261206` (`hidden_behind_taken`), the
  taken_gone recheck as the explicit switch `continuous_job.batch.taken_presence` (absent = OFF: "已取箱不再做复核"
  stays in force), the support_front_pull viewer with the scene_gpu task-pool rotation fix (display only) and the
  detach switch k=1 evidence. Not merged: `feat/eco65-transverse-sync-20261207`, `feat/eco65-dual-gemini335l`.
- Field variant `single_carton.field_obsR_20261208_field_merge.json` = `_support_skip_rebind` (tree 20261207-b3567f4)
  + the three support_front_pull switches (support front vertical and aligned, pull = extent along the pull + 0.06 m,
  thickness check) + `hidden_behind_taken: NOT_ADDED` (user decision 2026-12-06 "整块不加"); no
  `detach_profile_switch` ("K=1不打开"), no `taken_presence`. `install/moveit-dev20` (native source unchanged since
  a824695). Generator and tree script `docs/evidence/20261208_field_merge/`; field tree
  `/home/jd/eco65-field/20261208-a86f6eb` (`start-field.sh`). Offline replays: 6071ad08, be8ad081 left/right,
  0a a4fd78b6 / f2482243 all PLAN_READY; the record-only support list carries the split `_top` / `_body` ids.
- No threshold, clearance or criterion changed by the merge; physical acceptance NOT_RUN.

# December 7 own support front vertical and aligned, pull by the extent along the pull, thickness check (current active override)

User decisions 2026-12-07 (after the 0a analysis: 96 of 125 rejected release points were the five
long-edge-inward records 21610fb9, a4fd78b6, bf0ab8b6, ca7aee32, f2482243, all hitting their own
support on the transfer line). Everything of the earlier December 7 sections stays in force.

- "在真实场景中，上层箱子和下层支撑体沿在x轴最大值处是对齐的", "支撑体去掉倾斜外凸（正面竖直），让顶面前棱
  和上箱正面对齐": `geometry.support_front_policy {mode: VERTICAL_ALIGNED_TO_UPPER_FACE,
  alignment_tolerance_m: 0.05, basis}`. The possible-lower-body box of `infer_supports` and
  `general_supports` was aligned with the fitted (2-4 deg tilted) support plane, so its front leaned
  out by height x tan(angle): the top-front edge stood 14-46 mm (median 29) in front of the upper's
  measured face at the target (0a replays; the task table 15-47). Now: front a vertical plane through
  the upper's measured bottom-front edge (when the lower's own front bound is within 0.05 m, else
  vertical at that bound, recorded LOWER_FRONT_NOT_ALIGNED), top still the support plane, nothing
  above it; built as a top slab (plane pose) plus a body (vertical front), ids `<body>_top` /
  `<body>_body` with the body's category, binding and support plane. With an aligned front the lower's
  own returns in the removed lean stay represented by the support (the user's premise above, confirmed
  2026-12-07 "可以，就这样"; recorded per body); the same switch cuts an observed support and a rest-overlap support piece under the target
  at that plane (task section 1.2: measured 7.6-16.3 mm past it on 9 of 9 such objects of the 0a / be8ad081
  targets).
- "外拉 = 厚度 + 6 cm，对高箱是ok的", "矮箱的余量定 6 cm": `detach_pull_extent {mode:
  ALONG_PULL_DIRECTION, basis}` - the straight pull is the envelope's extent along the face normal
  plus the clearance (was its largest extent; also the merged segment's straight minimum of the
  OUTWARD profiles); the new variant has `detach_outward_clearance_m: [0.06]`.
- Thickness check (answer to "如果厚度测得不准，要怎么办"): `missing_boundary_policy.thickness_check
  {mode: GROW_TO_TYPE_EDGE, tolerance_m: 0.012, basis}` - own measured thickness above the default
  by more than the tolerance takes the carton-type edge that covers it (THICKNESS_GREW_TO_TYPE_EDGE);
  an evidenced face edge matching no type edge falls back to the maximum extent and the largest-extent
  pull (CARTON_SIZE_MISMATCH); an edge without boundary evidence is a lower bound (largest consistent
  edge); midway spans take the larger; `carried_box` uses the same per-axis assignment.
- Explicit switches, default off, PYTHON planning flow only; new dated variant
  `single_carton.field_obsR_20261208_support_front_pull.json` (= `..._20261207_default_size.json`
  + the three). Offline replays (docs/evidence/20261207_support_front_pull): 25/25 0a and both
  be8ad081 cartons PLAN_READY; the five long-edge-inward records take their first release point with
  no own-support rejection (V0 of this task: 66), 18.7-22.7 mm from their own support on the transfer
  (V0: 1.6-4.5); straight pull of the tall cartons 0.248 -> 0.179 m, detach_transfer -2.4 s median.
  0f with the scene rebuilt per variant (`batch_feasibility.py` alone reads the record's frozen
  scene, where neither geometry switch acts): V3 50/50 cartons planned with the one 60 mm profile, no
  own-support rejection; V0 46/50. With one straight clearance `detach_profile_switch` would end the
  only profile, so `config.issues` refuses it (DETACH_PROFILE_SWITCH_NEEDS_A_FURTHER_STRAIGHT_PROFILE).
  No threshold, release grid or J1 rule changed; the active field configuration is unchanged.
  Physical acceptance NOT_RUN.

# December 7 afternoon: into the field - supports record-only, no taken-carton recheck, right first, grip-failed skipped, observation start relaxed (current active override)

User decisions 2026-12-07 15:2x, after the review of the day's real jobs b1646022, 11d94875, 634ed48a
(tree 20261207-a96a611, `_default_size`): "一是支撑体碰撞只记录、已取箱不再做复核、先右后左、吸附失败跳过都进现场，
二是观测起点不要做那么严格的要求，也没必要做那么严格的要求，重点不是回到观测点，重点是尽快开展下一轮观测和规划". Everything of the
sections below stays in force unless named here.

- `payload_support_contact` RECORD_ONLY goes into the field: the native worker now has the capability
  `payload_support_record_only_v1` (`install/moveit-dev20`): in a loaded stage it appends the allowed pairs carried
  carton vs `single_carton_contact.payload_support_record_only.object_ids` after the supports; an id must be a
  confirmed stack support, an observed support or an unresolved rest-overlap piece, never the target or a duplicate;
  the key in an unloaded stage is refused. The record re-check of a detach_transfer segment now uses each part's own
  rules (detach / transfer) as its audit did (`record_audit_parts`, dropped before the plan is built; record content
  only, never a decision).
- "已取箱不再做复核": the taken-carton presence item (taken_gone) is not deployed; the batch recheck keeps its six
  items. Merged 2026-12-08 as the explicit switch `continuous_job.batch.taken_presence {mode: REQUIRE_GONE|OFF,
  basis}`, absent = OFF (settings and recheck unchanged); no field variant sets it.
- "先右后左", "吸附失败跳过": `target_order.middle_tie` and `grip_failed_target` (section below, 84af7a3) go into the field.
- Observation start: `standing_observation.start_rebind {mode: LIVE_JOINTS_AT_BIND, max_drift_deg, basis}` (absent =
  unchanged): the standing frame stays while the joints are within max_drift_deg (0.02-0.5 deg; field 0.5 = the existing
  start hard cap and arrival tolerance, implementer's value) of its q_start, and planning re-binds the task's q_start to
  the fresh live joints when they drifted beyond 0.02 deg. Frame, q_capture and camera pose stay the exposure's (camera
  on link_1). The execute start check (0.02 deg, hard cap 0.5 deg) is unchanged, against the re-bound q_start.
  Supersedes, under this switch, the 0.02 deg standing drift rule (2026-11-25) and "q_start ... immutable" (November 12)
  between the frame and planning only; q_start stays frozen from planning on.
- Field variant `single_carton.field_obsR_20261207_support_skip_rebind.json` (`_default_size` + the four switches),
  field tree `/home/jd/eco65-field/20261207-b3567f4` with `install/moveit-dev20` (`start-field.sh`); evidence
  `docs/evidence/20261207_field_support_standing`. Offline replay of
  frame 6071ad08 (11d94875 round 3): `_default_size` no plan (detach SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION, as in
  the field), the new variant PLAN_READY 18.8 s. Physical acceptance NOT_RUN.

# December 7 grip-failed carton skipped, batch goes on, right first on a middle tie (current active override)

User decisions 2026-12-07 after field job 11d94875 (tree 20261207-a96a611, variant `_default_size`,
two cartons side by side: round 1 took the right one, 0.7 mm nearer the fixed layer middle; its grip
built no vacuum (-2 to -4 kPa), the batch ended CYCLE_GRIP_FAILED and the left carton's preplan was
dropped; the next look took the right one again, 1.2 mm nearer). Everything of the earlier sections
stays in force unless named here.

- "吸附失败的箱子下一轮就跳过，继续下一箱": `continuous_job.grip_failed_target {mode:
  SKIP_REST_OF_JOB, match_tolerance_m, basis}`. The carton of a grip-failed round stays on the stack and
  in every scene unchanged (obstacle, support, neighbour, resting-on-top rule) but leaves the search
  order for the rest of the job; a later frame's measured box is that carton when its centre is the
  nearest within match_tolerance_m (0.05 m, implementer's value) of the failed carton's measured centre.
  Read as "not searched again in this job" (not "retried last").
- "应该是看一次，把视场中能看全的箱子都规划出来" (the batch, B1-B6): under this switch a grip failure no
  longer ends the batch. The preplan made during that cycle assumed the carton gone and is dropped;
  the next queued carton of the same batch-head frame is planned again with the failed carton kept
  (not taken), then the unchanged 6d recheck (its cycle item passes a grip-failed round only with its
  carton kept; COMPLETE and release confirmation still required) and promotion
  (`plan_source` BATCH_PREPLAN_AFTER_GRIP_FAILURE). The arm waits at rest at the observation start
  while that plan is made. Three consecutive grip failures still end the job (GRIP_FAILED_REPEATEDLY,
  inside a batch too); only failed cartons left ends it ONLY_GRIP_FAILED_TARGETS_LEFT.
- "先右后左": `target_order.middle_tie {prefer: RIGHT|LEFT, tolerance_m, basis}`
  (TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT only): every carton within tolerance_m (0.02 m, implementer's
  value) of the nearest distance to the layer middle is a tie and the preferred side's nearest one is
  the middle; the order after it (left near to far, then right) is unchanged. Under this switch it
  supersedes D4 "equal distance takes the left one first".
- Both are explicit switches, default off. New dated variant
  `single_carton.field_obsR_20261207_default_size_skip_right.json` (`_default_size` + both); the active
  field configuration and the running field tree are unchanged. Fake-IO job on the real
  TaskManager/Job/Cycle: one look, the failed carton kept and never searched again; order replay of
  11d94875: the failed carton matched 3.7 / 5.4 mm away in the later frames
  (docs/evidence/20261207_grip_skip_right_tie). Physical acceptance NOT_RUN.

# December 7 field decisions: missing boundary at the default size, carried carton vs supports record-only (current active override)

User decisions 2026-12-07 after field job d1845009 (tree 20261207-c3051ff, variant `_ui_sweep`, frame
be8ad081: no complete plan; the left carton's left edge had no boundary evidence and grew 7.2 cm by
the maximum extent, so every loaded transfer swept side panel layout_part_072; the right carton was
rejected by SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION at the detach end). Everything of the earlier
sections stays in force unless named here.

- "缺失边界、取最大尺寸这条要取消掉，缺失边界，按默认尺寸"; the default size the same day "长175mm×宽
  133mm×高113mm" with "最近的测试都是长宽这一面面向机械臂" (first chosen 170x128x101):
  `geometry.missing_boundary_policy {mode: DEFAULT_SIZE, size_m: [length, width, height], facing,
  basis}`. A measured box's edge with no boundary evidence (MISSING_BOUNDARY_MAXIMUM_EXTENT, the
  visible face's edges and the unobserved back) ends at the opposite measured edge plus that axis's
  default dimension, never inside the measured span plus its pixel pad; facing
  LENGTH_WIDTH_FACE_TOWARD_ROBOT (default): the thickness is the height, the face axes take length and
  width in the order closest to their measured spans (CLOSEST_SPANS: any dimension may be the
  thickness); free-ray, shadow, seam and colour bounds replace it only when tighter; own returns
  still grow it. This supersedes, under this switch, "the true carton must
  stay inside the envelope" (November 19) and the maximum extent for missing edges (November 23): a
  carton larger than the default may exceed its envelope. Rejected detections, unresolved neighbour
  extrusion and `max_carton_extent_m` checks are unchanged.
- "与支撑体的碰撞，只记录，不否决" (scope chosen: "只限被抓的箱子"): `payload_support_contact {mode:
  PAYLOAD_SUPPORT_CONTACT_RECORD_ONLY, basis}`. In every loaded stage the carried carton vs every support
  body (confirmed stack supports, observed supports, unresolved rest-overlap pieces, the target's own
  detach supports except a measured touching neighbour's adjacent-contact plane) is an allowed pair and
  its support-plane rule (0.4 mm) is left out of the request; each loaded sent path is checked again
  with the unchanged rules after PLAN_READY (`record_only_audits`, file `*-payload-support-contact.json`),
  never a decision. Robot, tool and cups keep every rule; unloaded stages are unchanged.
- Both are explicit switches, default off, PYTHON planning flow only. The worker binds every allowed
  pair, so `payload_support_contact` needs the native capability `payload_support_record_only_v1`
  (pairs from `single_carton_contact.payload_support_record_only.object_ids`, appended after the
  supports); without it the planner refuses at worker start. Until that native change, the field
  tree `20261207-9a7d815` runs `single_carton.field_obsR_20261207_default_size.json` (`_ui_sweep` +
  the default size only; offline replay of be8ad081: both cartons PLAN_READY alone). The active
  field configuration is unchanged. Physical acceptance NOT_RUN.

# December 6 software gap round 4 (current active override)

User decision 2026-12-06 with the task file `task_eco65_software_gap_round4_20261206.md`
(copy `docs/evidence/20261206_round4/`; its own text says "第三轮" and "D9", written
from 756bc8a; recorded here as D12 because the round 3 section below already uses
D9-D11 and the variant name 20261207). Everything of the round 3 and earlier
sections stays in force unless named here.

- D12 "1. 箱体恢复加建场景，从 3.4 s 压到目标的 0.5 s。2. 把候选循环整体搬进 C++ 进程，
  去掉每个请求约 2.4 ms 的往返。3. 让注定失败的目标尽早被否掉。0b 里这类目标每次白花中位
  4.5 s，5f 每条能省 1.0–2.3 s。":
  (1) carton recovery + scene ("segmentation result arrives -> scene ready", measured
  on the dated variant's real path first) towards a 0.5 s median with unchanged results:
  `boxes`/`rejected` JSON byte-identical, scene world objects byte-identical (geometry,
  category, id, order), 0a plans identical in deterministic mode; C++ ports follow
  `libm710_kernels` (ctypes, GIL released during the call, interface version, start-up
  self-test refusing start beyond tolerance); parts that cannot be reproduced bit for
  bit (`np.linalg.inv` and the like) stay Python.
  (2) the remaining Python on the candidate critical path goes to C++ slice by slice
  under `candidate_loop_implementation` (candidate generation incl. the GEOMETRIC probe
  grid, endpoint-screen orchestration, J1 direction rule, holding post-check; the lane
  thread's evidence serialisation off the critical path or without the GIL, same file
  names and contents), compared to rounding (D9), keeping the release-grid point
  parallelism and the per-segment audit overlap. The task's `cpu_placement` is round 3's
  `cpu_affinity` (P_LANES_E_AUDITS, unchanged semantics); in-process multithreading
  (task 3.5) only if the CPU placement data supports it, else report and keep off.
  (3) early rejection with unchanged results: class A (a cheaper check of the same rule
  and geometry decides the same rejection first, like 5f / LINE_FIRST) and class B
  (cancel work still running for an object already rejected) as explicit switches,
  default off; reordered checks may change a failure label only where listed case by
  case; class C (needs a criterion change, e.g. "the first profile pulls out too little,
  skip the whole profile") is only reported as options for the user, never implemented.
  The Python flow stays the reference; C++ slices follow the same order and labels.
- Machine change preparation (a new x86 field PC may come): process counts, thread
  counts and CPU sets are configuration, never i5-12500H (4P+8E) constants;
  `tools/machine_equivalence_check.sh` runs every start-up self-test, the native checks
  and 5 0a records in deterministic mode against saved references and names the library
  or kernel that differs. Every timing table states CPU model, P/E core counts,
  threads, kernel version and preemption mode.
- New dated variant `single_carton.field_obsR_software_gap_20261208.json` (the task's
  20261207 is round 3's merged variant) carries only switches that passed equivalence
  and gain beyond the 0.17 s pairing noise.
- Recorded 2026-12-06 "直接做整条车道": already in the round 3 section below.

Unchanged: speed 0.10 rad/s and acceleration 0.20 rad/s^2, every threshold, geometry
rule and audit semantics (no criterion change is authorised in this round: an item that
would need one stops and is written up with options); every new mechanism is an explicit
switch, default off; Python flows stay the reference; the active field configuration is
not changed; native changes only into new development prefixes (dev19 on), never
`install/moveit`; `m710_clearance_test` optimized/reference and
`check_eco65_single_carton_native.py` before each native commit; every C++ part copying
numpy/scipy/glibc rounding is in the start-up self-test of its process. No robot
self-filter cache (D5 5.6), no model-input change, no detection-model change. No device
is connected; physical acceptance stays NOT_RUN.

# December 6 unseen space behind a taken carton (current active override)

User decision 2026-12-06, relayed by the session "连续作业1和2的改动展示" ("第 1 箱背后那块原帧没看到的空间
被剔除，我认为是合理的，原因是看不到就无法正确估计，而错误的估计会影响接下来其余箱的规划"), scope chosen
by the user in this session: "整块不加，且箱间复核先不做".

- `continuous_job.batch.hidden_behind_taken: {mode: OBSTACLE | NOT_ADDED, basis}` (absent = OBSTACLE,
  bit-identical to before): with NOT_ADDED the batch predicted scene adds no `batch_hidden_behind_<taken>`
  object at all; its geometry is only recorded (`unseen_behind_taken`, NOT_ADDED_NOT_SENSOR_FREE_SPACE).
  Supersedes, for this switch only, the 12-03 task 6c "kept as an obstacle ... never free space".
- The between-carton recheck (6d) is unchanged and is not extended to that space.
- On in the dated variant `single_carton.field_obsR_software_gap_20261207_unseen.json` (= 20261207 + the
  switch; `debug_near_target_obstacles` as in 20261207); the active field configuration is not changed.

Everything else unchanged; physical acceptance stays NOT_RUN.

# December 6 software gap round 3 (current active override)

User decisions 2026-12-06 on the round-2 reviews (task file
`docs/evidence/20261206_round3/task_eco65_software_gap_round3_20261206.md`);
everything of the December 5 sections below stays in force unless named here.

- D9 "切片这项工作继续做，按'到舍入相同'": new native slices and the remaining
  candidate-lane work are compared to the Python reference to rounding, not bit for
  bit: selected target, candidate index, segment structure, release point and the
  failure labels of failed candidates identical; sent points |dq| <= 1e-12 rad;
  segment durations within 1e-9 s; audit verdicts identical. Carton geometry
  (box recovery): position and size within 1e-9 m, orientation within 1e-9 rad,
  accept/reject and reject reasons identical. `ECO65_VERIFY_*` modes compare with
  these tolerances and write a mismatch record beyond them or on any differing
  decision. Parts already bit-identical (tcp_fk, LIN retime, merged-segment turn
  loop) stay as they are; their start-up self-tests use the same tolerances (a
  last-bit difference is recorded, only a difference beyond tolerance refuses
  start-up).
- D10 "独立规划进程的优先级按 nice 5": `batch_preplan_process` uses nice 5 in the
  merged variant (was the implementer's value pending review).
- D11 "箱体恢复还是要做，但要提速，同意你说的提前判拒、搬进 C++ 和只在每批第一箱做一次":
  carton recovery runs once per batch head (a test pins it), a provable early
  reject `box_recovery_early_reject` (default off; recovered boxes byte-identical,
  rejected detection indices and reason labels identical, consumers' fields
  identical, shorter evidence marked EARLY_REJECT with its basis), and
  `box_recovery_implementation: PYTHON | NATIVE_LIBRARY` (default PYTHON, compared
  under `ECO65_VERIFY_BOX_RECOVERY=1` with the carton tolerances above).
- Recorded 2026-12-06 (was only in code comments and evidence): "直接做整条车道"
  - the candidate lane goes to C++ slice by slice (round 2 section 4.3 step 1).
- Recorded 2026-12-05 (already below): "改成独立进程规划" - batch preplans in a
  separate planning process; kept by the merge of feat/eco65-plan-process-20261205.
- Until the merged variant passes the round-3 tasks 3.1 and 3.2, field batch runs use
  the separate-process variant, not the mainline variant (its preplans still run in
  the UI process and may stop the arm again as in eb2f57f6).
- User decision 2026-12-07 "换 _ui_sweep" (on the round 3 results,
  `docs/evidence/20261206_round3/README.md`): field batch runs now use the merged variant with
  the 3.2 switches and the recheck sweep, `single_carton.field_obsR_software_gap_20261207_ui_sweep.json`
  (passed 3.1 and 3.2; in-batch gap 2.98 -> 0.65 s), in field tree
  `/home/jd/eco65-field/20261207-c3051ff` with `install/moveit-dev19` (same source and prefix as
  round 4 queue F's fake-IO run of this variant: 6 cartons, 0 stale, cycle tick max 26.9 ms).
  This replaces the separate-process variant of the item above. Thresholds and criteria unchanged.

Unchanged: speed 0.10 rad/s and acceleration 0.20 rad/s^2, every threshold,
geometry rule and audit semantics; every new mechanism is an explicit switch,
default off; the active field configuration is not changed (new dated variants);
native changes only into new development prefixes (dev19 on), never
`install/moveit`; `m710_clearance_test` optimized/reference and
`check_eco65_single_carton_native.py` before each native commit. No device is
connected; physical acceptance stays NOT_RUN.

# December 5 batch preplans in a separate planning process (current active override)

User decision 2026-12-05 "改成独立进程规划", after field job eb2f57f6 (the UI-process
cycle check `cycle._tick` did not run for 0.39 s while the next carton was preplanned in
the same process; its unchanged 0.1 s live-robot freshness check stopped the approach;
sender and feedback were on time; docs/evidence/20261205_plan_process).

- `batch_preplan_process: {mode: SEPARATE_PROCESS, nice, basis}` (absent = in-process,
  unchanged; PYTHON planning flow only): one resident planning process, started with
  `python -m` from the UI's own source tree, builds its own SinglePlanner (same
  configuration file, equal config digest required) with its own worker pool and runs the
  unchanged `plan_cycle_isolated` (deadline passed through). It imports no device, motion
  or valve code.
- The UI process re-issues every permit itself at promotion (same session as at dispatch,
  the unchanged register() evidence rule, permit list equal to the segments) and refuses
  the plan unless its recomputed binding equals every package's binding, no newer task
  started and the planner is open. A planning-process failure is reported
  (`PLAN_PROCESS_*`), never replaced by in-process planning. A full garbage collection runs
  at promotion (the previous cycle COMPLETE).
- `nice 5` in the field variant: user decision 2026-12-06 D10 "独立规划进程的优先级按 nice 5".

All thresholds, checks, clearances, pressure gates, stop semantics and motion limits are
unchanged. Physical acceptance stays NOT_RUN.

# December 5 software gap round 2 (current active override)

User decisions 2026-12-05 on the review of the 4 s software-gap task (task file
`eco65_software_gap_round2_20261205.md`); everything of the December 3 section
below stays in force unless named here.

- D1 "合成一段时清空门的位置，按你的意见来": with DETACH_TRANSFER_ONE_SEGMENT the
  receiver gate sits after the grip pressure confirmation and before the
  detach_transfer segment is committed (the arm waits at rest at the contact
  pose with the holding monitor on); approach and contact never wait. Already
  implemented that way on 2026-12-03 (Cycle._advance, GATED_MOVEMENTS); tests
  `test_software_gap_20261203.py::test_closed_gate_waits_at_rest_holding_then_opens`
  and `test_software_gap_round2_20261205.py::test_d1_gate_after_grip_confirmation`.
- D2 "用 CONTINUOUS_STANDING（常驻观测）": the new dated field variant observes
  with `observation_mode=CONTINUOUS_STANDING`.
- D3 "面朝方向，就是面朝 −X（不需正对）": `target_order.facing_base_xy=[-1, 0]`
  (facing base -X, left = base -Y). Middle/left/right sort only by the
  projection on base Y; a stack whose detected direction deviates from -X is
  neither rejected nor re-oriented, the deviation angle is only recorded in
  the job record.
- D4 "5.4 按你的意见来": unchanged - equal distance takes the left one first;
  both sides from the middle outwards; the space behind a taken carton is an
  obstacle.
- D5 "5.5–5.9 按你的意见来": 5.5 fast tier off for batch head and in-batch in the
  variant, in-batch preplans run the full chain with the plan validity as
  their deadline; 5.6 no joint-identical self-filter cache, no relaxed
  criterion; 5.7 the outward detach's added rise (1 cm, unchanged amount)
  goes along the near-vertical carton edge like the vertical exit profile
  (bit-identical for an untilted carton) - the only criterion change of this
  round; 5.8 wall-clock IK budget: report first, a deterministic attempt-count
  mode for tests only; 5.9 carton reconstruction + scene speed-up is in scope.
- D6 "其余我没提到的，都按你的 review 20261205 的意见来": the batch recheck counts
  "taken space" only inside a taken carton's nominal measured box shrunk by
  10 mm and outside every remaining carton's envelope (else unchanged); a plan
  re-made after expiry is rechecked on the same frame before promotion; a
  preplan whose previous drop envelope is unknown waits clearing_time_s or
  ends the batch (DROP_ENVELOPE_UNKNOWN); record-only audits never hold the
  planning pool; native kernel libraries are loaded and version-checked at
  worker start; 5c and the job cache stay off.
- D7 "要做到批首 3.8 s，还得靠把整段候选检查搬进 C++，这也要开始做":
  `candidate_loop_implementation: PYTHON | NATIVE_IN_PROCESS` (default
  PYTHON, Python kept as the reference; equivalence per the round-2 task
  section 4.1, compared under the deterministic IK mode).
- D8 (2026-12-05 evening, on the step 1 critical-path report
  `docs/evidence/20261205_round2/4_1_step1/README.md`) "一是三处直接做C++，二是
  箱体恢复并行，开关要打开": (1) the three independent serial pieces of the
  candidate lane - the release region point's transfer line / loaded endpoint
  / empty return line checks, the 5f detach end precheck against the first
  region points, and the LIN retime's per-point forward kinematics - are done
  directly in C++ as the first step 1 slices (no Python-level concurrency
  first); decisions identical to the sequential Python reference (4.1),
  explicit switches, default off. (2) `box_recovery_processes: 4` is on in the
  dated variant `single_carton.field_obsR_software_gap_20261206.json` (25 field
  frames byte-identical to serial, 2026-12-05); the active field configuration
  is not changed.

Unchanged: speed 0.10 rad/s and acceleration 0.20 rad/s^2, every threshold,
geometry rule and audit semantics except D5 5.7; every new mechanism is an
explicit switch, default off; the active field configuration is not changed;
native changes go only into new development prefixes (`install/moveit-dev15`
on), never `install/moveit`. Physical acceptance stays NOT_RUN.

# December 3 batch pick from one observation, software gap per carton (current active override)

User decisions 2026-12-03 with the task "ECO65 批量抓放——一次观测规划多箱、按视角表
换视角，软件时间压到每箱 4 s 以内（不含真机运动）" (task file
`eco65_software_gap_4s_prompt.md`, section 7). Scope is software time only:
robot motion, vacuum pressure judgements and arrival dwells keep every
threshold. The camera is on link_1: observation needs the arm at rest at the
observation pose.

Earlier items of this task:
- L "清空等待挪到'下一轮转运段开始前'": in USER_CONFIRMED_SELF_CLEARING the
  next carton's transfer is not committed before t_release(k) +
  clearing_time_s (release pressure confirmation, monotonic); observation,
  planning and the approach/contact/detach segments no longer wait. Those
  three segments are planned and audited with the previous carton's drop
  envelope as an obstacle. Supersedes, for this mode only, November 16
  section 6 "until the policy is satisfied the next cycle does not start".
  OPERATOR_CONFIRM_EACH is unchanged. A camera that can see the drop region
  is never masked by the implementer: stop and report.
- M (as proposed): the record-only audits (`mast_record`,
  `target_cup_record`) run after PLAN_READY, asynchronously, into a separate
  evidence file keyed by the package digest; they never enter a registered
  package. The plan evidence record is still written before PLAN_READY.
- N (as proposed): `fast_planning` FAST_THEN_FULL, 2.0 s per target, direct
  Pilz and the existing ordered screening only, no OMPL; a timeout is
  "not searched to completion" (never infeasible) and moves to the next
  target; a frame with no fast plan runs the existing full chain
  (FULL_CHAIN_FALLBACK). In-batch planning uses the fast tier only.
- P (as proposed): pure-function caches inside one job (release-region IK and
  end-state static checks, `derive_tool_down_release`, release -> observation
  return Pilz plans and their static-object audit), reused only for
  byte-identical inputs, verified bit for bit under
  `ECO65_VERIFY_JOB_CACHE=1`. Relaxes, within this scope, the literal
  November 16 section 6 "no path carried across rounds".
- Q (as proposed): FreezeGate may prove rest with joint samples received
  after the release pressure confirmation (including the return's arrival
  dwell); thresholds unchanged, the frame is still received after the
  release confirmation.
- R "检测推理部署位置还是放在GPU上": detection/segmentation stay on the remote
  GPU server; only transfer and scheduling change. Model input (resolution,
  crop, JPEG 95) is never changed to meet a number.

Batch pick (user's flow 2026-12-03: "在初始位置用相机拍摄，然后尽量把当前看到的箱子都规划
出来。当规划出的箱子都放完后，再去看当前层的其他箱子，但其他箱子可能看不全，得转动J1把箱子看全"):
- B1 "箱与箱之间要做本地深度复核"; B2 "后面的箱子边执行边规划"; B3 "帧在整批内有效，
  上限 300 s"; B4 "换视角用离线验证过的观测位表，我稍后提供"; B5 "每箱的计划在上一箱执行时
  才算，计划仍按 120 s 有效"; B6 "不做多视角融合"; B7 "看第一批时，就应该能知道下一批要
  朝哪里看，每一层的抓放顺序都是先中间，再左侧，最后右侧"; B8 left/right "以面向箱堆时的
  左右手为准".
- Rules changed by B1-B8: November 16 section 6 "a new frozen frame after each
  release, planned from it" becomes: inside a batch the batch-head frame is
  reused, gated by the local depth recheck; section 6 "no observation or plan
  across rounds" and "no N+1 lookahead planning" are lifted inside a batch;
  `continuous_job.target_order` TOP_LAYER_FIRST_CENTRE_OUT becomes
  TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT (old mode still selectable); observation
  poses after the job start come from the user's view table instead of the
  operator (until the table arrives, the job has one view: the operator's
  manual start, view switching off).
- User decision 2026-12-04 "可以，按建议裁" (0f: 14 of 25 second cartons
  rejected by the taken carton's resting support body, 1.64 m wide on that
  carton's own plane): in the batch predicted scene a support body bound to a
  taken carton is clipped along its own lateral axis to that carton's
  envelope footprint (envelope with its pad) and kept; depth, height, measured
  beside/interface pieces and every other object are unchanged. Batch mode
  only; the single-frame scene is unchanged.
- User decision 2026-12-05 "可以，按共用下层箱裁" (0f after that clip: 7/25
  second cartons still rejected by a 7 mm strip of the clipped body carrying
  the taken carton's support plane): inside a batch a taken carton stays an
  other upper of its lower for the November 26 shared-lower rule
  (`stack_support.shared_lower_world`, unchanged): its body is kept only on
  its side of the next target's adjacent contact plane facing it (else the
  target envelope's lateral side) and is that target's adjacent contact there
  (payload only, detach only, 0.4 mm). Batch mode only.
- User decision 2026-12-05 "这两条都做" (5c and 5e step 3):
  `multi_target_planning` SPECULATIVE_NEXT_TARGETS (implementer's design: the
  first target on the task pool, unchanged; the next k-1 on their own reset
  pools, used only in order after every earlier target failed; a target that
  issued OMPL requests may differ from the serial search, recorded); 5e step
  3 proceeds kernel by kernel into C++ (`native_kernels`, one switch per
  kernel, shared with the in-process loop), decisions compared with the
  Python reference on saved records before a switch is turned on in a
  variant.
- Every new mechanism is an explicit switch, compared on saved records before
  it is turned on in a dated `outputs/workbench/` variant; batch off is
  bit-identical to before. Still ask: drop region visible to the camera;
  detection speed needing a model-input change; planning load delaying the
  sender; left/right mapping disagreeing with the view table; a view failing
  offline validation; any threshold, criterion or geometry not named here.

All thresholds, checks, clearances, pressure gates, stop semantics and motion
limits are unchanged. Physical acceptance stays NOT_RUN.

# December 2 detach and loaded transfer as one segment (current active override)

User decision 2026-12-02 "合成一段", after two field cycles of 2dceba8 ("持箱转运
还是分了两段"; the arm stopped 1.5-2 s between the straight detach and the
transfer, docs/evidence/20261202_detach_transfer_one_segment).

- `cycle_structure.loaded_motion=DETACH_TRANSFER_ONE_SEGMENT` with
  `loaded_motion_basis` (OBSERVATION_RELEASE_SEPARATE only; field
  configuration, absent = SEPARATE_SEGMENTS): one loaded segment
  `detach_transfer` (movement DETACH_TRANSFER_LOADED). The detach stays the
  planned straight LIN until a turn 2 / 1 / 0.5 cm before its end (never
  before the carton's largest extent; implementer's values pending user
  review), then a tangent joint-space turn into the direct joint line to the
  screened region point, one time-optimal parametrisation (joint limits x0.95,
  the LIN's Cartesian limits on the straight part, acceleration fraction
  lowered until the sent interpolation stays inside the limits). The turn is
  screened under the transfer rules; none passing joins the two at rest
  inside the segment. The sent path is audited in two parts: up to the turn
  under the detach context, from the turn under the transfer context (failure
  there: next region point; before it: next detach profile). The profile's own
  detach LIN is still audited (not executed) and still decides the profile.
- The turn rounds only the junction of the straight pull and the direct line
  (no via point; the proposal the user accepted with "合成一段" said "不停车，
  平滑转进直连释放点的路线"); the December 2 `via_blend` off default is unchanged.

All thresholds, checks, clearances and motion limits are unchanged. Physical
acceptance stays NOT_RUN.

# December 2 observation start separate from a release region, direct segments (current active override)

User decisions 2026-12-02, after the diagnosis that every direct approach and
direct loaded return swept side panel layout_part_072 because the release was
the observation start (docs/evidence/20261202_direct_segments_root_cause):
"圆角过渡治标不治本，不可取"; "接近段和携箱返回段搞成两段式也不可取"; "要做到脱垛后直接到释放点";
then (1) "观测位和释放位分开 ... 让J1绕逆时针再转一点，也就是现在的'回观测位'",
(2) "释放点沿皮带前移", (3) "同意脱垛直线多拉出 6–10 cm", (4) "关掉圆角过渡",
(5) "释放位置可以不固定，在当前区域内就行".

- `cycle_structure.mode=OBSERVATION_RELEASE_SEPARATE` (field configuration,
  not a code default): approach from the observation start S, contact, detach,
  loaded transfer as one direct PTP to R, release, empty return to S
  (`withdraw: NONE` with its basis, user decision "去掉退离6cm": five segments;
  the released carton is modelled dropped straight down onto the highest scene
  surface below it, a field premise; absent `withdraw` keeps the 6 cm LIN).
  `return_to: OBSERVATION_START_KEEP_J1` (user "启动时的姿态以及J1的角度，都是我手动的，
  无法做到那么精准，算法要有适应性才行", "不止是J1,J2–J6我也搞不到那么准"): every round
  ends at the configured observation_start J2-J6 with that round's own J1; a
  rough manual start matters for the first approach only, which passes through
  that pose when its direct line is blocked (OBSERVATION_START_VIA). R is the release_pose tool-down pose (j1 FROM_RELEASE_POINT); with
  `release_pose.position_region` the first grid point (configured point
  first, then by distance) whose loaded endpoint, direct transfer line,
  layout clearance and empty-return line pass is used per candidate; an audit
  rejection moves to the next point. No via, no OMPL for the transfer. J1
  direction checks are optional (absent = none). This supersedes, for this
  mode, the December 1 "release J1 same as start".
- Code defaults: `via_blend` off unless configured; `approach_via_point`
  DISABLED; `detach_outward_clearance_m` 0.06 then 0.10 (two straight
  profiles). The four-segment loaded-return chain is unchanged.
- Payload layout clearance uses batched source-URDF FK (same values).
- Implementer's values pending field check: region x -0.16..-0.04, y
  -0.32..-0.28, 2 cm grid; observation start [92.4, 60, -110, 30, 90, -87.3]
  deg; the drop from 0.20 m onto the inclined belt grows about 6 cm.

All thresholds, checks, clearances and motion limits are unchanged. Physical
acceptance stays NOT_RUN.

# December 1 single entry, measured-contact seal record-only, release height (current active override)

User decision 2026-12-01 "按建议改": the continuous window is the one entry: "▶ 开始作业"
with a box count 1-20 (1 = one single-carton cycle) starts motion (the manual
"▶ 执行单箱" button was restored next to it on the user's later request "单箱执行的按钮
还是要恢复", same execute conditions), and "查看完整轨迹预览" is optional there (supersedes the
November 29 "stays the execute precondition" for that window only; the separate
single-carton entry keeps it). Field configuration only: `actual_contact_seal`
RECORD_ONLY (the measured contact FK seal check is recorded, the pressure gate and
`grip_failure_policy` RECORD_RELEASE_AND_CONTINUE_EMPTY follow), release_pose
start_height_m 0.20 m. The gripper pressure gate cannot prove a held carton when
every passive check valve closes (field bf0ab8b6). Physical acceptance stays NOT_RUN.

# November 29 plan playback and live synchronisation in the 3D simulation view (current active override)

User request of 2026-11-29: "仿真环境已经建好，我想实现，一是规划出的路径可以在仿真环境中查看，
二是真机运行时，仿真也同步运行".

- `single_carton/scene_motion.py` drives the existing 3D view (`scene_gpu.py`,
  Tk fallback `scene_view.py`): PLAYBACK replays the complete plan's exact sent
  points on the display robot (target carton on the tool from the contact end
  to the release, planned TCP traces, play/pause/slider/speed bar; the measured
  pose stays visible as a see-through robot); LIVE shows the measured joints
  (the running cycle's own feedback, no added device call), the carton on the
  tool while the cycle holds it, the measured TCP trail and the send progress.
  A playback ends by itself when a cycle or reset starts executing or the plan
  changes. `tools/view_plan_in_sim.py` replays a saved record offline.
- Implementer's display choices pending user review: vacuum and release dwells
  are fixed 1 s display pauses; the carried carton is drawn by the plan's
  attachment transform (not a measured carton pose) and stays at its release
  pose afterwards; no physics is simulated; refresh 10 Hz while executing.
- Display only: nothing here enters a scene, a plan, a check, an execute
  blocker, a device or a valve. "查看完整轨迹预览" stays the execute
  precondition; it also starts the 3D playback when the view is shown.

All thresholds, checks, gates, clearances and motion limits are unchanged.
Physical acceptance stays NOT_RUN.

# November 28 operator assistant: Qwen VLM brain with local ASR/TTS (in force where not superseded)

User request of 2026-11-28: "给当前工程加个QWEN的VLM作为大脑，一是要看懂周围的环境，
主要是判断是否可以开始抓放以及箱堆是否存在坍塌风险，二是可以和操作员实时沟通，要有ASR+VLM+TTS",
with the decisions: VLM on the remote GPU server; its verdict "只做提示"; ASR/TTS
"现场 PC 本地 CPU"; voice "问答 + 语音停止".

- `unloading_sim.workbench.brain` (panels in the continuous entry's "观测与检测"
  tab only, user request 2026-11-30; `configs/brain/eco65_brain.json`, docs
  `docs/eco65_brain.md`):
  Qwen3.5-9B (user choice 2026-11-28 "用Qwen3.5-9B", thinking off) on the GPU server through SSH (code and every model
  file SHA-256 verified, no listening port, host details only in the ignored
  `outputs/workbench/remote_vlm.local.json`, no password stored) assesses the
  live colour frame (can_start, collapse_risk, people, hazards) and answers the
  operator; sherpa-onnx SenseVoice/silero VAD/MeloTTS on the field PC CPU
  through `arecord`/`aplay` (no system package change).
- Authority ADVISORY_ONLY_NO_GATE: the verdict never enters an execute
  blocker, a job round condition, a plan or a check; an unparseable reply is
  INVALID_OUTPUT, never "safe". Voice can never start a job or move the robot.
- A transcript containing a stop word triggers the same software stop as the
  stop button (ContinuousJob.stop / TaskManager.stop), never releases a held
  load and does not replace the hardware emergency stop. The assistant's own
  speech never contains a stop word.
- Tests and `--ui-smoke` (auto_start False) never connect the VLM or open
  the microphone.

All thresholds, checks, gates, clearances and motion limits are unchanged.
Physical acceptance stays NOT_RUN.

# November 26 continuous multi-carton job entry and measured touching neighbours (current active override)

User decisions of 2026-11-26, with the request "当前的流程要改造成多箱连续抓放，
上位机界面也要适应" (field frame 296b0e51: two cartons side by side on a larger
one): (1) receiver clearing "落箱默认会被自动清空" -> USER_CONFIRMED_SELF_CLEARING;
(2) continuous plan validity "30 s" (frozen exposure receipt to motion start),
superseding the section 6 default of 5 s for this entry; (3) target order
"先高后低，同一层里先中间后两边"; (4) "按此扩展，现在实现": the November 24
adjacent contact plane rule also covers a touching neighbour that is itself a
measured box.

- `unloading_sim.workbench.continuous` (`eco65-workbench-continuous`)
  implements November 16 section 6 on the unchanged single-carton
  TaskManager: one click starts one job; each round observes a new frozen
  frame after the release and the clearing wait, plans with the recorded
  target order (`continuous_job.target_order=TOP_LAYER_FIRST_CENTRE_OUT`,
  layer tolerance 0.05 m, implementer's value; a measured box with another
  detected carton resting on it is not searched), and executes through
  `TaskManager.execute` after the execute-button device blockers (manual
  preview excepted). `continuous_job.receiver_clearing.clearing_time_s` is the
  implementer's 3 s pending the user's figure. The start-joint check must be
  ENABLED. Job records live under `<record_root>/jobs/<job_id>/`.
  `dry_run_no_vacuum` ends the job after one round (nothing is carried).
- Measured touching neighbour: while target A is searched, a measured carton B
  reaching one of A's contact planes is clipped to the neighbour side of that
  plane (B's own nearest returns) and becomes an `adjacent_contact` object
  bound to A (payload only, detach only, 0.4 mm guard; robot and tool keep the
  full clearance). A's envelope is unchanged. Each target gets its own
  registered scene when this applies; the other way round for B.

All thresholds, clearances, motion limits and pressure gates are unchanged.
Physical acceptance stays NOT_RUN.

# November 25 optimisation switches default ON in code; camera lowered (current active override)

User decisions of 2026-11-25: (1) the mast is rebuilt as the final collision
model (pitch mount -90 deg, bar +90 deg about J1, pole at the bar end) except
that the camera sits lower along link_1 -Z; the field extrinsics file
`configs/workbench/reference/active_extrinsics.json` stays unchanged ("就用现在的
标定文件"), and its heading/pitch difference to the model camera is ignored for
now ("先忽略"); (2) the single face-centre contact replaces the 32-candidate
search; (3) the observation start is the pose where the camera faces the stack
(J1 about 80-90 deg per the calibration), not a box position's start; the box-3
approach configuration is the good one; (4) "所有的优化在代码里都把开关打开，而不是
做到现场配置里".

- `single_carton/optimization_defaults.py` fills, at `config.load`, every
  planning, candidate-search, flexible-cup collision-criterion and vision switch
  added since 2026-11-16 that a configuration does not set. An explicit value in
  a file (including `mode: DISABLED` or `false`) still wins; a default never
  contradicts an explicit prerequisite; `planning_module=NATIVE` keeps the
  previous defaults. This supersedes, for these switches only, "default
  unchanged" and "an equivalence report ... before it may become a default"
  in the November 16/22 sections. Debug/dry-run premises, check disablements,
  gates, execution lock, cycle structure and site parameters are not defaults.
- `configs/workcells/eco65_camera_drop_v2.yaml` (supersedes v1): the camera
  and its pitch mount ("现场相机下移时，俯仰座是跟着一起下来") 0.21274 m down
  (model optical-centre height 0.50372 m to the calibrated 0.29098 m); pole,
  bar, clamp and seat unchanged. Collision model only.
- `target_cup_approach_contact` (code default ON; "吸盘是柔性的，所以只记录，
  不拒绝"): in the approach stage only, every connected cup lip and cup body
  may touch the target envelope (native capability
  `target_cup_approach_contact_v1`); connectors, plates, tool and robot keep
  every rule. Before registration the approach sent path is checked again
  without this permission and the first shortfall per chunk is recorded in
  the plan evidence; the record never changes a decision.
- The user authorised rebuilding the production `install/moveit` from the
  current source (backup `install/moveit-prod-backup-20261125`).
- `posture_preference.wrist_down_priority=SECONDARY` (code default; "降为次要"):
  IK branches are ordered by the arm score (upper arm, forearm, joint travel);
  the J4->J5 toward -Z term only orders branches whose arm scores lie within
  `wrist_down_secondary_band` (0.05, implementer's value) of their group's best.
- `posture_preference.arm_facing=FRONT_FIRST` (code default; "加上朝向偏好"):
  IK branches whose wrist centre lies more than 90 deg from the arm front (the
  horizontal direction from the J1 axis to the source joint_2 origin, link_1
  -X for ECO65), i.e. reaching over the arm's back, are ordered after every
  front-facing branch; nothing is removed and no state is rejected.

All checks, thresholds, clearances and motion limits are unchanged. Physical
acceptance stays NOT_RUN.

# November 22 start/release separated cycle and planning-latency options (current active override)

User decision of 2026-11-22: a round starts at the frozen q_start S, plans the
grasp (approach, contact/vacuum, detach), carries the carton CLOCKWISE to the
release pose R, releases it there and returns COUNTERCLOCKWISE from R to S for
the next round; the planning flow references
`feat/v0.6-eco65-moveit2-native-single-carton` (directed-J1 cycle policy V2,
Pilz-first stage chain) and the realtime plan (steps 0-14, reviews R1-R16);
target < 2 s.

- `cycle_structure={mode: START_RELEASE_SEPARATE, release_j1_offset_deg,
  transfer_j1: CLOCKWISE, return_j1: COUNTERCLOCKWISE, basis}`; absent keeps
  the four-segment cycle. R = S with the J1 offset (-180 deg, 2026-11-21 (4)),
  inside the official bounds. Segments: approach, contact, detach, transfer
  (loaded, to R), withdraw (empty LIN along the gripped face normal by the
  candidate's own precontact standoff), return_empty (to S). For this mode
  only, this supersedes the November 21 "the release pose is the observation
  pose and the frozen q_start ... the next box is planned directly from there"
  and the exclusion of J1 direction constraints, for transfer and return_empty.
- J1 direction is a raw-joint sign check (CLOCKWISE = J1 non-increasing) on the
  goal and on every probe and sent state, cumulative reverse <= 1e-6 rad; not a
  MoveIt constraint and no collision rule is relaxed. The withdraw is exempt
  and records its J1 change.
- The released carton keeps its full envelope at its release pose for withdraw
  and return_empty; the withdraw keeps the unchanged native contact-stage rules
  (target, face and measured box rigidly moved), return_empty has no contact
  permission. Its vacated stack volume is not an obstacle after the transfer
  (VACATED_BY_TRANSFER, implementer's modelling choice pending user review).
  Where the carton goes after release is not modelled; receiver
  qualification stays deferred.
- Cycle: TRANSFER_LOADED, RELEASE at q_release (pressure gate unchanged),
  WITHDRAW_EMPTY, RETURN_EMPTY, COMPLETE only back at q_start. Stop/fault never
  releases a held load.
- Implementer's reading pending user confirmation: observation stays at S; S
  keeps the capture J1, so the unrotated camera and active extrinsics apply
  (the November 21 rotated-camera variant serves observation at R). The active
  field file is unchanged; the new settings are in
  `outputs/workbench/single_carton.start_release_cycle.json`.
- Optional latency mechanisms, default unchanged, PYTHON flow only (NATIVE
  fails closed): `parallel_screening` (candidates screened concurrently with
  per-candidate IK seeds, so the outcome is independent of thread timing but
  can differ from sequential seed sharing), `lane_clients` 1-3 (independent
  chains of one candidate on fixed workers), `concurrent_audits` (all pending
  segment audits at once on disjoint worker subsets) and
  `sent_path_probe=GEOMETRIC` (probe states per knot interval from the local
  analytic speed bound, unchanged 1 mm pair-displacement rule, November 16
  3b; the send grid is unchanged).

No threshold, clearance, collision geometry, planner search density,
Pilz/OMPL budget, motion limit or pressure gate changes. Development stays
offline; physical acceptance stays NOT_RUN.

User decision of 2026-11-22 (later): request receipt and dispatch, robot model,
scene management, FK/IK, motion planning, collision and clearance checks,
pick-place process rules, trajectory preparation and validation, task
management and diagnostics may move to C++ where needed. This supersedes the
November 16 section 1 "move only measured hot paths" for these modules; UI,
configuration, device connection, network restore, model inference and
reports stay Python. Each migration still keeps an explicit switch (default
unchanged), an equivalence report on saved records before it may become a
default, and fails closed. Mechanisms added under it (PYTHON flow, optional):
- `solution_path_check=CLEARANCE_PREDICATE`: the worker checks the planner's
  returned waypoints with the request's clearance predicate only, instead of
  MoveIt's isPathValid (mesh intersection + the same predicate). For ECO65
  every clearance pair has a positive required gap on convex solids that
  contain the meshes, with the same ACM and touch-link exemptions, so the
  predicate implies the intersection test; the start-state exception and
  the failure statuses are those of the pipeline.
- `sent_path_audit=ADAPTIVE_CONTACT`: contact and support segments skip only
  pair distances proven from the last exact sample by the unchanged lever
  bound; every state-dependent single-carton rule (lip penetration and
  normal guards, seal coverage, payload-support penetration, workspace) is
  evaluated exactly at every sample; same samples as SAMPLED.
- `native_ik_batch` (one `sc_ik_batch` request runs the identical `ik`
  request per seed), `compact_requests` (requests carry only the face and
  measured-box fields the native policy reads; probe paths are persisted once
  per segment as float64 .npy with SHA-256 and referenced by each chunk
  record), `binary_transport` (protocol-2 frames in the PYTHON flow).
- Native builds for development go to `build/moveit-dev` and
  `install/moveit-dev` (`M710_MOVEIT_INSTALL_PREFIX`), never over the live
  install while it runs.

# November 21 rotated camera, start/release pose, J6 gate removal and wrist-down preference (in force where not superseded)

User decisions of 2026-11-21: (1) the start pose is the original start with the
tool rotated 180 deg clockwise about J6 (J6 - 180 deg, seen from the J6 positive
end); (2) the wrist rotation limits are removed: `wrist_branch_limits.
max_j6_travel_deg=null` (J5 sign/zero band and J4 travel were removed on
2026-11-18); official joint bounds stay; (3) J4->J5 (link_4 -> link_5 origins)
toward base -Z is a soft posture preference, `posture_preference.
wrist_down_weight` with a basis, never a state gate; (4) cartons are released on
the base +Y side, at the start pose with J1 rotated 180 deg clockwise, and the
camera is rotated 180 deg clockwise about Z on its existing mount (mounting pitch
and mast base unchanged) so that it observes the stack from the release pose;
the next box is planned directly from there.

- This supersedes the November 19 "camera mounting stays unchanged" and "do not
  modify wrist_branch_limits or posture_preference" only for the items above.
- The cycle structure is unchanged: the release pose is the observation pose and
  the frozen q_start (J1 - 180 deg, J6 - 180 deg from the original start, set by
  the operator); approach, contact, detach, loaded return to q_start, release.
- The rotated camera uses nominal extrinsics derived from the calibrated ones
  (180 deg about the link_1 Z axis through the optical centre), status
  NOMINAL_USER_CAMERA_ROTATION_2026_11_21_REQUIRES_RECALIBRATION; the original
  calibration bytes/status are preserved. Field use requires recalibration after
  the physical rotation. The mast/camera collision model is not changed.
- The active field configuration keeps the previous wrist/posture settings and
  extrinsics until the camera is physically rotated; the new settings live in a
  separate field variant. `max_j6_travel_deg=null` and `wrist_down_weight` are
  implemented in the PYTHON planning flow only; NATIVE fails closed.
- User decision 2026-11-21 ("降到 5 s"): optional `native_ompl_budget_s` with
  `native_ompl_budget_basis` sets the budget of the OMPL fallback only (the Pilz
  direct request keeps `native_solver_budget_s`); both field configurations use
  5 s (no saved real-site OMPL search succeeded within 25 s). It is a search
  setting, still capped by the unified deadline; PYTHON flow only, NATIVE fails
  closed.

All other rules below stay in force; development is offline and physical
acceptance stays NOT_RUN.

# November 20 seam-band ownership, stereo shadow, RGB colour boundary, own carton returns and front-face bound (in force where not superseded)

User decisions of 2026-11-20, given on the November 19 pending items:
(1) in a confirmed stack the upper carton's visible face decides the seam band;
(2) the D435 no-return band left of a carton is the background screen and the
depth difference separates them; (3) the 7-14 px continuation rule against
silhouette depth fattening is confirmed; (4) the detection-box-edge rule
follows the implementer's reading and may change; (5) the remaining right/back
returns at rest are the carton's own points; (6) where the envelope growth
in front of the contact face or the 2.4 mm requirement is unreasonable, fix it;
(7) RGB colour easily separates the carton from its surroundings. User
decision 2026-11-21: the field detection thresholds are box 0.25 / text 0.25
(were 0.35 / 0.30; field frame 7fc259a5 returned one whole-stack box), with
`detector.threshold_basis` recorded; the shared example is unchanged.

- Stack support plane: the upper measured bottom's direct bound (lowest
  observed face sample minus one pixel footprint plus the 3 mm depth-noise
  allowance), or the seam line minus its uncertainty where the seam bounded
  that edge, whichever is lower. The lower visible top is occlusion-limited; it
  only checks consistency (conflict above, >15 mm spread). This supersedes
  "lowest of the upper measured bottom, the lower visible top and the seam
  line". Returns inside the upper envelope between that plane and the upper
  measured bottom + 4 mm, within 15 px of the upper mask, labelled upper, lower
  or unlabelled, are the upper's; below the plane, the lower's. Other
  instances are never claimed. This supersedes "other instance masks remain"
  only inside this band of a confirmed stack.
- `geometry.stereo_shadow_boundary_policy={mode,basis}`: DISABLED (default;
  shared example) or INVALID_BAND_BEFORE_FARTHER_RETURN_IS_BACKGROUND with a
  basis. Only image-left in-plane edges of the measured front face, after the
  direct boundary failed: face, at most 6 px coplanar fattening, a no-return
  band, then a return farther by the 12 mm direct step. Same strip/coverage
  rule and pad as the direct boundary; used only when tighter than free rays.
  Recorded USER_POLICY_INVALID_BAND_IS_BACKGROUND_BEYOND_DEPTH_STEP; the band
  never becomes free space.
- Detection-box edge: a seam segment touching the box is excluded only when
  no other detected instance covers >= 50 % of the 1-6 px band beyond it.
- Own carton returns: own-mask returns, plus unlabelled returns within 15 px of
  the mask, 4-connected without a 12 mm depth jump to the accepted face
  samples, are the carton. The envelope grows (never shrinks) to contain them
  plus the pad, except in front of the measured front face (recorded only);
  inside the envelope they are claimed by the target.
- Stack support representation: besides lower-instance returns, upper-
  instance and unlabelled returns inside the support body, at most 15 mm
  under the plane and within 15 px of the upper mask, are represented by the
  support (below the upper visible face is the lower). Deeper unlabelled
  objects and other instances keep their own colliders.
- `geometry.rgb_color_boundary_policy={mode,uncertainty_m,basis}` (user
  decision: RGB colour easily separates the carton from its surroundings):
  DISABLED (default; shared example) or CARTON_COLOUR_DIFFERS_FROM_SURROUNDINGS,
  uncertainty 0.005-0.02 m. Only an in-plane front-face edge still MISSING
  after direct, free-ray, stereo-shadow and seam rules; face chroma (Lab a*b*)
  inside, none of it 3-14 px outside (<= 10 %), no foreground in that band, no
  coplanar continuation 7-14 px out, not at the image border. Bound = mask
  boundary + 3 px footprint + uncertainty; recorded
  USER_POLICY_RGB_COLOUR_DIFFERS_FROM_SURROUNDINGS_NOT_DEPTH_BOUNDARY.
- Stack support pieces (replacing a global front extension of the support
  body): stack returns directly under the upper envelope, <= 15 mm under the
  plane and not inside the body, become 10 mm support pieces aligned with the
  plane, top exactly on it, same category/plane/basis as the body. Observed
  boxes whose points are all under the plane keep their pad below it.
  Near-target refinement covers every run within NEAR_TARGET_M (60 mm).
- Holding capacity: tipping about the convex hull of the sealing CAD rings
  (suction at cup centres, load at the COM, sent-state FK acceleration)
  replaces the point-cup least-norm peel model; safety factor 2 and friction
  0.5 unchanged. Optional `holding_capacity.cup_suction_force_n` with a basis
  (bounded by CAD area x |grip threshold|); the field file uses the user's
  42 N per cup (2026-11-20).
- User decision 2026-11-21 ("try IK branch 4"), superseding the November
  16 3h limit of three branches: up to four distinct approach IK branches are
  checked in the unchanged order (Python screen and C++ composite stop at
  the first clear branch, equivalence kept); when that branch's approach path
  fails, the next unchecked branch is endpoint-checked and planned (PYTHON
  planning path).
  link_3 vs tool part_026 stays a checked pair (no exemption); OMPL validation
  density is unchanged (already 5e-05). A Cartesian LIN segment that still
  exceeds joint limits after the x2 uniform slowdown is planned again
  natively at 0.5/0.25/0.1/0.05 velocity/acceleration scale and fully
  rechecked; motion limits are unchanged. Position-identical native knots
  closer than 1 ms (Pilz LIN end duplicate) are merged before the send grid;
  the sent path is still densely checked.
- The stack lower is chosen (and corroborated) only from interface returns
  under the upper measured footprint plus the 3 mm measured-extent pad, not
  the 60 mm near-target neighbourhood (a representation constant).
- Another instance's pixels within 6 px of the target mask (stereo
  fattening) or of the target's own face chroma (not for neutral faces),
  depth-connected to its measured surface and inside its envelope, are the
  target's own; at depth jumps they are removed as flying.
- User decision 2026-11-21: a silhouette depth ramp IN FRONT of the measured
  face is a stereo artifact and is removed only when all hold: within 14 px
  of the target mask boundary, more than the 4 mm face band in front of the
  front face, depth-continuous with the measured face, not another
  instance's pixel, and outside the mask not of the carton's face colour.
- Optional `contact_search.precontact_m` (0.02-0.15 m, default 0.03); the
  field file uses 0.06 (2026-11-21) so the joint-space approach ends farther
  from the target and the remaining distance is a LIN.
- Front face (+Z) bound: fitted plane + 3 mm depth-noise allowance, never
  inside an accepted face sample. The pixel-footprint pad and extreme-sample
  double count no longer apply to the face along its normal. The 2.4 mm pair
  clearance is kept: it protects the rigid cup core against the real face and
  lip compression; only the envelope's double count was unreasonable.

All other November 19 items and the unchanged list below stay in force; the
true carton stays inside the envelope; development is offline and physical
acceptance stays NOT_RUN.

# November 19 carton geometry robustness and coplanar seam policy (in force where not superseded)

User decisions of 2026-11-19 20:41, given with the geometry-robustness task:
(1) a coplanar seam may be trusted where the SAM mask boundary coincides with a
strong straight RGB edge, only under the explicit policy
`geometry.coplanar_seam_policy={mode,uncertainty_m,basis}`; (2) the camera
mounting stays unchanged: do not implement or propose relocation, and views
that cannot measure an edge keep an explicit failure class; (3) all other
robustness fixes follow the implementer's proposal (tilted support clip,
corner-proof direct boundaries, absolute second-plane evidence, connected side
thickness, free rays on every visible face, +/-3 px RGB-edge band, nested masks
and stack-box NMS, interval-envelope stack support). The user then directed
that this session, not other sessions, carries out the work.

Seam policy: mode DISABLED (default; shared example) or MASK_RGB_EDGE_COINCIDENT
with uncertainty_m 0.005-0.02 m (field values may only enlarge it) and a
non-empty basis. It applies only to the four in-plane edges of the measured
front face that remain MISSING after direct and free-ray evidence; never to
thickness; a confirmed stack support decides the bottom. The interval records
USER_POLICY_RGB_SEAM_NOT_DEPTH_BOUNDARY; the measured box is unchanged. It is a
field premise, not depth evidence. No collision exemption is added: an at-rest
overlap lying entirely in the seam band is reported as
COPLANAR_SEAM_CONTACT_NOT_PERMITTED and any seam contact rule is the user's
decision. A stack support plane is the lowest of the upper measured bottom, the
lower visible top and the seam line minus its uncertainty.

Unchanged: 2.4 mm pair clearance, 5 mm tool/robot reserve, 1 mm rest depth,
0.4 mm support penetration, 0.40 m maximum extent, 6 mm free margin, 2 px guard,
3 mm depth noise, 2 mm plane residual, 715 solids, 12 cups, CAD seals and 3 mm
edge band, pressure gates, motion limits, 5 ms period, stop and lock
semantics, camera extrinsics and status, unknown_policy and the named
pointcloud list. The true carton must stay inside the envelope; changes only
replace unevidenced enlargement by evidenced bounds, and every new threshold
records its calibration basis. Development is offline (no device, no motion
or valve command); physical acceptance stays NOT_RUN.

# November 19 user-confirmed upper-carton pointcloud artefacts (in force where not superseded)

The user selects ONLY the current failed upper-carton pointcloud object list,
not a 60 mm exclusion neighbourhood. Apply USER_CONFIRMED_NAMED_LIST to
unclaimed RGB-D returns inside the original listed base_link volumes, with no
added margin or automatic list expansion. Bind the manifest SHA-256 and source
observation/failure record. Record per-object counts and the ignored-mask hash.
Other instance masks, returns below the measured bottom/support noise window,
observed supports, fixed geometry, neighbour hidden volumes, workspace bounds,
robot/tool solids and the full attached payload remain. This supersedes
observed-point retention only within that finite source-bound scope. It is a
field premise, not sensor-proven free space. KEEP remains selectable. A higher
unresolved instance or an upper measured centre outside the reference measured
box prevents applying the exception to another box. The original 60 mm scene
refinement neighbourhood keeps its previous representation-only purpose.

# November 19 user-requested 5 mm tool-to-robot clearance (in force where not superseded)

The latest user explicitly changes the existing 40 mm tool/robot collision
reserve to 5 mm. Set `tool_robot_clearance.clearance_m=0.005` in the current
field configuration and shared single-carton example, with the user-request
basis. This supersedes only the 40 mm requirement and the prohibition on
changing that field below. Preserve all solids, pair exemptions, the other
2.4 mm pair rules, complete carton uncertainty volumes and device/stop checks.
This change does not certify a path or authorize startup motion. Re-plan and
audit with the new source-bound configuration; historical 40 mm evidence stays
historical. Physical acceptance still needs an operator-started complete cycle.

# November 19 registered site layout and conservative payload safety (in force where not superseded)

Work from latest HEAD on `feat/v0.6-eco65-ubuntu-real-integration` (not before
ecca7896); preserve all commits and LFS resources. Development, commit and push
are authorized. Import only the user's actual site layout STEP as static CAD
design geometry, never measured geometry, after frozen RGB-D registration
passes RMS <= 5 mm and p95 <= 10 mm. This overrides the no-layout/conveyor/stack
import rule only for that registered layout. Explicit, justified part exclusions
remove duplicate hardware and movable objects; never guess exclusions.

Build the full scene once, then update it from confirmed pick/release results
and new frozen observations, with conservative retention and required rebuilds.
This supersedes only scene carry-over in November 16 section 6; plans, IK seeds
and paths never carry over. Each native task still resets with a fixed seed and
a new versioned scene handle. The continuous-job entry is not implemented here.

The user confirms execution-unlock prerequisites are fulfilled. Do not modify
execution_lock, wrist_branch_limits, posture_preference or tool_robot_clearance.
Add start tolerance and a non-waivable hard cap, exposure-bound plan validity,
measured-box versus conservative-envelope separation, holding-capacity checks,
and unresolved-neighbor extrusion along camera rays by the configured maximum
carton extent. Detections entirely outside the workspace do not block tasks.

User-approved values: start tolerance 0.02 deg (measured stationary encoder
jitter <= 0.006 deg; absent tolerance defaults to 0.01 deg, absolute schema cap
0.05 deg), hard cap 0.5 deg, single-carton plan validity 120 s from frozen-frame
receipt, maximum carton extent 0.40 m, scene maximum age 300 s. Holding capacity
uses vacuum.hold_below_kpa, friction 0.5, safety factor 2.0, effective area factor
0.8; basis: engineering estimate pending field pull-off calibration. Record each
basis in configuration; field values may only tighten the authorized bounds.

Keep all 715 collision solids, 12 cups, 2.4 mm pair clearance and pair rules,
40 mm tool/robot reserve, seals/contact/lip/attachment rules, 0.10 rad/s and
0.20 rad/s^2, 5 ms CANFD and monitor thresholds, -60/-30/-10 kPa pressure gates,
two fresh heartbeats spanning >= 1 s, 3 s timeouts, stop semantics and explicit
PYTHON/NATIVE equivalence rules. No other threshold changes. Development uses
fake IO or inert mode only: imports, startup, connection and preview never move
hardware or write valves. Physical acceptance stays NOT_RUN. Commit each step
separately, run directed checks and write dated evidence. If actual STEP is
absent, finish the converter and synthetic STEP tests, then stop at step 5 and
record "waiting for real STEP"; do not substitute simulation layouts.

# November 18 user-requested posture retry (in force where not superseded)

The user requests removal of the J5 wrist-flip restriction, a 180-degree
rotation about J6 relative to the displayed grasp orientation, and upward
contact shifts with partially sealing passive cups, followed by an offline
retry and 3D display. Disable the J5 same-sign/zero-band rule explicitly with
the user basis. The subsequent explicit reply also removes J4's relative
travel gate (max_j4_travel_deg=null); retain J6's travel limit, official joint bounds, 40 mm
tool/robot reserve, all collision geometry, seal contours, pressure gates and
the existing execution lock. No physical motion is authorized by this retry.

For this request only, the prior candidate and closest-q_start ordering may
include bounded rotated/raised contacts and a soft source-URDF link-direction
cost (upper arm toward base +Z, forearm toward the base XY plane, plus raw
joint continuity). These are preferences, not fixed joint commands or new
state rejection thresholds. Recheck actual CAD seals after each transform;
unsealed cups retain geometry and common-valve passive semantics. Keep TCP,
calibration, attachment transforms, frozen observations and q_start unchanged.
Python and native composite ordering must agree. Archived retries remain
NOT_EXECUTABLE / physical NOT_RUN, even if all four path audits pass.

# November 16 real-time refactor and continuous multi-carton job (in force where not superseded)

Work from the actual latest HEAD on `feat/v0.6-eco65-ubuntu-real-integration`;
preserve prior commits and LFS assets. The user authorizes development, commit
and push. Every rule in the sections below stays in force unless a numbered
item here names what it supersedes. Development tests use fake IO or inert
smoke mode. Physical acceptance of everything in this section is NOT_RUN until
a real operator-started run produces the evidence.

## 1. Scope and latency target

Refactor three modules of the ECO65 real-site chain for latency: vision
(frozen-frame carton geometry and site scene), motion planning, and online
scheduling (task, cycle and execution orchestration). Move only measured hot
paths from Python to C++. UI, configuration, device connection, network
restore, model inference, reports, offline tools and tests remain Python.
FANUC, M710, Isaac and offline-simulation entries are frozen: no refactor, and
their retained regressions keep passing.

Target: `prepare_plan` entry to `PLAN_READY`, p95 <= 2.0 s on the saved field
records, with a success rate no lower than the measured baseline. Vision and
scheduling latency are measured and reported separately. A missed target is
reported per stage; it is never met by weakening or skipping a check.

## 2. Invariants

Unchanged by this refactor: the 2.4 mm required pair clearance and every pair
rule; all 715 robot/tool collision solids and all 12 cups; contact,
seal-coverage, lip-penetration and attachment rules; full uncertainty
envelopes; unknown-space, target-envelope-point and receiver policies with
their recorded bases; contact-candidate generation and priority order (the
accepted candidate is still the highest-priority one whose plan and final
audit both pass); joint limits 0.10 rad/s and 0.20 rad/s^2; the 5 ms CANFD
period and every reviewed monitor threshold; the pressure gate (-60 / -30 /
-10 kPa, two fresh heartbeats spanning >= 1 s, 3 s timeouts); all stop
semantics.

Each migrated function keeps its Python implementation until an equivalence
report on saved records shows identical decisions. Selection is an explicit
`PYTHON | NATIVE` configuration value per module, default PYTHON until that
report exists. A NATIVE failure is reported; it never falls back silently.

## 3. Permitted performance mechanisms

a. Collision proxies. Conservative proxies (spheres or capsules that contain
   the source solids, conservatively rounded distance fields built from the
   current scene, boxes for payload envelopes) may prove a state clear when
   their distance lower bound exceeds the required clearance. Any state they
   cannot prove clear is decided by the existing exact FCL check on the
   original solids. Pairs with permitted contact never use proxies. Proxy
   generation is source-bound and hashed into the model identity.
b. Final audit. This supersedes "preserve ... search density and final
   sent-path audit" (November 11) only as follows: the final audit may advance
   along the geometric path of the exact quintic sent trajectory with steps
   bounded by a proven distance lower bound, provided the clearance guaranteed
   between checked states is never lower than under the present 1 mm
   pair-displacement rule. The audit stays mandatory for every segment before
   registration. Uniform time scaling of an audited segment needs no new
   audit; any change of geometry does. Planner search density is unchanged.
c. Resident native workers may serve consecutive tasks. No world object,
   attachment, collision permission or random-generator state of an earlier
   task may affect a later one: scenes are versioned handles, and each task
   starts from a reset with a fixed seed.
d. One absolute monotonic deadline per planning request, passed to every
   native call. Expiry is reported as budget exhaustion, distinct from IPC
   failure and from physical infeasibility, with searched and unsearched
   candidate counts. Unsearched candidates are never reported as infeasible.
e. Composite native requests. This supersedes the form, not the purpose, of
   "Persist each request before dispatch and retain each Pilz/OMPL attempt
   separately": the composite request is persisted before dispatch; the worker
   appends every internal IK, Pilz, OMPL and validation attempt to its own
   journal while it runs, so a timeout or crash still leaves them. Replies and
   human-readable evidence may be written asynchronously. `PLAN_READY`
   requires the plan evidence record to be written; execution still refuses to
   start when the record writer has failed.
f. File binding may reuse a stored content hash while the file's device,
   inode, size, mtime_ns and ctime_ns are all unchanged; any difference forces
   a full rehash. Evidence states REUSED or REHASHED per file.
g. Binary IPC and shared memory for scenes and trajectories. Digests are
   computed over a canonical binary form, identically at issue and at claim.
h. IK may be analytic or batched multi-seed inside the worker. It stays
   deterministic, uses seeds of the current task only, and every solution is
   verified by native FK within the existing 2e-5 m and 2e-4 rad tolerances.
   The branch order (closest to q_start first, at most three checked) is kept.

## 4. Execution process

The timed sender, feedback receiver and motion supervisor may move to one C++
process. It uses the same vendor SDK binary (1.1.7), the same model, controller
generation and firmware checks, the same `rm_movej_canfd` high-follow call, the
same independent stop channel and owned UDP feedback. No kernel or system
package change: use real-time scheduling where the existing system grants it
and report the scheduling class actually obtained. The Python path stays
selectable until a fake-IO equivalence report exists.

## 5. Pre-execution checks and motion-time behaviour

Once planning meets the target, field configurations return `start_joint_check`
to ENABLED (0.01 degree) and `pre_execute_visual_recheck` to TARGET_ONLY.
DISABLED_BY_USER stays expressible with its recorded basis. A threshold change
is proposed with measured evidence and decided by the user, never applied by
the implementer.

Still excluded: motion-time replanning, replacing a running trajectory,
starting a segment at nonzero velocity, and using moving-camera frames to
judge a running path.

## 6. Continuous multi-carton job

A new explicit entry, `unloading_sim.workbench.continuous`
(`eco65-workbench-continuous`), may run consecutive carton cycles. For this
entry only, this supersedes "ONE operator-started ... carton cycle", "Only the
operator's single-carton execute button starts the physical cycle" and "no
multi-box scheduling". The single-carton, controlled-empty and read-only
entries keep their scopes. Startup, import, connect, preview and tests never
move hardware or write valve commands.

- One operator click starts one job. Each cycle inside it is the unchanged
  single-carton cycle (approach, contact, detach, loaded return to that
  cycle's frozen q_start, release) with its own task record. A job record
  links the task ids in order and stores each round's target order and skip
  reasons.
- A cycle starts automatically only when all of these hold: the previous
  cycle reached COMPLETE with release confirmed by the pressure gate; no load
  is held; no STOP_UNCONFIRMED; the session generation is unchanged; device
  data is valid; a new stationary frozen RGB-D was taken after that release;
  a complete plan exists with every final audit PASS; the start-joint check is
  ENABLED and passes; and motion starts no later than `plan_validity_s` after
  the frozen exposure (default 5 s; a field file may only tighten it).
  Otherwise the job re-observes and replans; it never reuses.
- No observation, plan, IK seed or path is carried from one cycle to the
  next. No N+1 lookahead planning.
- Target order is deterministic and recorded. A target whose planning fails
  is recorded with its reason and searched/unsearched counts, and the next
  target is tried within the same deadline. A planning failure is not a fault.
- The job ends, with no automatic resume or retry, on: operator stop; any
  cycle state other than COMPLETE; pressure loss; a device or session
  transition; a record write failure; a frozen q_start further than the
  arrival tolerance from the job's first q_start; no target detected
  (recorded as NO_TARGET_DETECTED, never as proof of an empty site); no
  complete plan for any detected target; receiver not cleared in time; the
  configured carton count reached. A new job needs a new operator click. A
  stopped job that may hold a load requires local handling exactly as today.
- Released cartons are objects this system placed. USER_CONFIRMED_CLEAR for
  unobserved space never covers them. The job configuration must name
  `receiver_clearing` with a recorded field basis:
  SENSOR_OBSERVED_CLEAR (the release envelope is measured free in the new
  frozen frame; available only with a measured receiver whose region is in
  view), USER_CONFIRMED_SELF_CLEARING (the user confirms each released carton
  leaves within `clearing_time_s`; recorded as field confirmation, not sensor
  evidence), or OPERATOR_CONFIRM_EACH. A missing policy or basis is a
  configuration error. Until the policy is satisfied the next cycle does not
  start, and where the release pose is a measured support the released
  carton's full envelope stays a collision object.
- One carton type per job: carton mass and controller payload stay the
  configured values and are checked as today.
- Only real complete evidence yields PHYSICAL_CYCLE_COMPLETE per cycle, and
  PHYSICAL_JOB_COMPLETE only when every cycle of the job has it.
- Still excluded: conveyor or lift commands, valve commands outside the
  reviewed set, visual servo, J1 direction and top-height constraints, and
  simulated objects in real scenes.

## 7. Tests and evidence

Run directed checks only. `m710_clearance_test optimized` and `reference`,
`tools/check_eco65_single_carton_native.py` and the directed pytest set of
`docs/eco65_real_site.md` must pass after every step. Each step writes its
report under `docs/evidence/` and appends a dated section to
`docs/eco65_real_site.md`, stating what was not run or not verified.

# November 12 real-site continuous single-carton entry (in force where not superseded above)

Work from the actual latest HEAD on `feat/v0.6-eco65-ubuntu-real-integration`;
preserve prior commits and LFS assets. The user authorizes development, commit
and push. The explicit single-carton UI automatically connects the configured
D435i, robot and vacuum transports asynchronously after the UI appears. Default
capture is 640x480@30fps, with no silent fallback or ambiguous camera selection.
Connection, capture and inference never authorize motion or valve commands.
Only the operator's single-carton execute button starts the physical cycle.
Before robot TCP connection, its background worker restores the explicitly
saved NetworkManager wired profile and checks the actual route. Reuse an active
profile without restarting it; do not create profiles, guess IPs, change the
default route, or interrupt an unrelated network. Failures stay in the device UI.

Continuous detection and same-frame SAM segmentation use one model owner and
bounded latest-frame scheduling. Independent result windows may be hidden
without affecting inference or execution. Task observations, q_capture and
q_start remain immutable; every session transition revokes old observations.
The default read-only and controlled-empty entries retain their separate scopes.

For real tasks, configurable carton priors (default 150x100x100 mm) may constrain
partially observed geometry. Do not reject image/occlusion boundaries alone or
present inferred thickness as measured. Keep credible observed contact patches,
finite pose/size ambiguity and the full conservative payload envelope separate.
All active seals must fit depth-supported CAD contours with edge margin; retain
passive common-valve semantics, every rigid solid and the measured pressure gates.

Use the separate base_link real-site scene: frozen RGB-D, measured fixed boxes,
and explicit blind-clearance evidence. The latest user explicitly confirms all
unobserved regions have been cleared and requests no collision checks for those
regions. Use USER_CONFIRMED_CLEAR with the source of that field confirmation;
omit unknown-only voxel colliders, record that this is not sensor-observed free
space, and retain observed obstacles, fixed boxes, neighbors, workspace bounds,
all robot/tool solids and the complete attached carton collision geometry.
Retain OCCUPIED as an explicit alternative, never silently infer clearance.
No simulated trailer/conveyors/lift/box stack/base placement enters real scenes.
The source snapshot supplies robot/tool/camera hardware geometry only. Honor the
user's explicit current AGENTS instruction deferring q_start receiving-region
qualification for this round: record RECEIVER_QUALIFICATION_DEFERRED_BY_USER,
never support certification. Keep the deferral explicit in configuration with
its user-instruction basis; do not invent receiver bounds or support IDs. Every
uncertainty envelope must pass the complete loaded return and release collision
checks before motion. Deferred qualification grants no environment contact
exemption; unknown-region clearance above is a separate user confirmation.
Retain the explicitly selected
measured-receiver policy for future use without silently falling back.

Keep pure 5 ms CANFD, feedback-based transitions and independent stop/pressure
supervision. Closing a result window is display-only. Fault/stop/close never
releases a held load. Development tests use fake IO or inert smoke mode; only a
real operator-started complete cycle can satisfy physical acceptance. Preserve
original calibration bytes/status and bind field confirmation separately.
See `docs/eco65_real_site.md` for current startup, configuration and acceptance.

# November 11 physical single-carton cycle (historical where superseded above)

The latest user removes the 150x100x100 mm restriction for real observed cartons:
select by a credible visible face and actual CAD seal coverage, with dimensions
measured automatically from visible face and side boundaries. The user confirmed
that a side face can be shown. Never fabricate hidden thickness from one plane;
keep full payload/neighbor collision, loaded return, mass and pressure checks.
Deduplicate synonymous detections of the same carton. This supersedes the fixed
carton requirement only in the real single-carton entry; historical offline scenes
and existing assets stay unchanged. No automatic motion or valve writes in tests.

The current user authorizes incremental development, commit and push on
`feat/v0.6-eco65-ubuntu-real-integration`, including `f13cda3daa850fac97337f730f6717d697c86c7f`.
The explicit `unloading_sim.workbench.single_carton` entry may execute ONE
operator-started native-planned carton cycle and the verified vacuum protocol.
This supersedes older empty-only/no-valve restrictions for this entry and the
shared adapters needed by it. Default observation and replay remain read-only;
retain RobotObserver's whitelist and the separate controlled-empty entry.
Startup, import, connect, preparation, preview and development tests never move
hardware or send suction/release commands. No legacy enable_hardware activation.

User-confirmed field premises: connected functional devices and verified frames;
camera on link_1, world=base, tool 1.5 kg, carton 2 kg, robot rating 5 kg. All
12 cups share one valve and have passive self-closing check valves (explicitly
confirmed this round). Never treat them as separately commanded cups: retain all
geometry, require complete seal contours on the observed target for anticipated
sealing cups, and verify actual gripper pressure before extraction. Preserve the
original calibration file bytes/status; bind the user's field confirmation
separately. No historical acceptance-report gate and no training-example fallback.

For confirmed passive self-closing cups, distinguish sealing IDs from permitted
target-lip contact IDs. Nonsealing terminal lips may meet this same target face
only under the existing 0.4 mm plane-penetration and 0.01 rad normal guards;
they do not count as seals. Bind exact source CAD lip IDs, retain rigid inserts
and all other collision pairs, and recheck sealed coverage/gap in the fixed
loaded attachment. Approach stages have no target contact permission.
Actual measured contact FK must also check every permitted lip for penetration
before establishing vacuum and throughout the pressure-confirmation dwell.

Physical single-carton planning uses the existing bounded RRTConnect adapter,
with the same monotonic deadline inside search extensions and clearance loops.
Keep solver-budget exhaustion distinct from IPC timeout and physical infeasibility.
Persist each request before dispatch and retain each Pilz/OMPL attempt separately.
Conservative transformed local AABBs may prune far collision pairs; preserve
original FCL solids, pair rules, margins, search density and final sent-path audit.
This deadline adapter does not enable J1 direction constraints or simulation modes.

The user explicitly deferred receiving-region qualification at q_start for this
round. Still validate the complete loaded return and release collision envelope;
record RECEIVER_QUALIFICATION_DEFERRED_BY_USER, never support certification.
Freeze q_start once; never substitute HOME or redefine it during execution.
The user approved at least two fresh pressure heartbeats spanning >=1 second,
with 3-second grip and release timeouts. Reference thresholds are -60 kPa grip,
-30 kPa holding-loss and -10 kPa release, using only the gripper channel. Keep
pressure freshness explicit; do not interpolate fake high-rate measurements.

Pure 5 ms CANFD transmission and the existing stop/feedback supervisor remain
mandatory. Stop/fault/close must never automatically release a held load, return
home, resume, retry a task or claim a stop without feedback. A release already
explicitly initiated at the returned start is recorded separately. A stopped
held-load task requires local handling. Only real complete evidence can yield
PHYSICAL_CYCLE_COMPLETE; all fake/native-only/development evidence is NOT_RUN
for physical acceptance. No conveyors, lift, multi-box scheduling, N+1 plans,
visual servo, J1 direction or top-height constraints. Keep all Git LFS assets.
See docs/eco65_single_carton.md for the implemented entry and record format.

# November 11 ECO65-B controlled empty execution (active override)

The explicit current user request authorizes development on
`feat/v0.6-eco65-ubuntu-real-integration` from the actual latest HEAD. This scope
supersedes the old branch-only/no-SDK/stage-one prohibition below **only for**
`unloading_sim.workbench.controlled` and its explicit entry. Default
`eco65-workbench` remains read-only: preserve RobotObserver's three-call
whitelist, DisabledExecution, replay source isolation and passive shutdown.
Legacy enable_hardware and imported configuration never enable motion.

User-confirmed premises: devices connected; coordinates/calibration checked;
camera on link_1; world=robot base; ECO65-B rated payload 5 kg; suction tool
mass 1.5 kg. Preserve historical calibration statuses as evidence; missing old
acceptance reports are not a development gate. CAD-derived COM/inertia are
explicit estimates, never measured evidence. Keep full geometry and inertials.

The November 11 explicit user request sets the controller payload to 3 kg for
empty tests. This is controller_payload_kg, distinct from the 1.5 kg physical
tool model; do not relabel 3 kg as a measured tool mass. The authorized one-time
configuration created/selected Empty3kg after Arm_Tip modification was rejected,
preserving its pose and COM. Ordinary startup/connect/import/preview still never
write tool configuration. Submit checks the explicit controller setting again.

Only an explicit operator click may submit one newly generated, source-bound,
collision-checked, time-scaled native MoveIt empty trajectory from fresh real
joints. No carton grasp, vacuum/valve/conveyor action, online scheduler or
unplanned catch-up movement. No simulation flexible-contact, ideal-attachment,
robot/mast or robot/tool exemptions. Retain only exact fixed mating/assembly
interfaces and adjacent official links. Do not restore J1 direction or top-grasp
height constraints; keep the 150 x 100 x 100 mm cartons and layout.

Use rm_movej_canfd pure high-follow passthrough with SI internally, owned
connection/UDP feedback, independent software-stop channel and one active task.
Late sends, stale feedback, alarms, persistent errors or SDK errors stop sending.
Never infer arrival/stop from a successful API return or preview time. Keep
STOP_UNCONFIRMED latched without reconnect/resume. Constructors, imports,
planning, development checks and fake tests never move physical equipment.
User performs real low-speed arrival/stop trials; until then record NOT_RUN.
See docs/eco65_controlled_execution.md for the executable entry and thresholds.

# Active ECO65 native migration (2026-10-13)
The current user request supersedes branch-specific FANUC instructions below.
Work only on feat/v0.6-eco65-moveit2-native-single-carton, rooted at 3a84888.
Use ECO65-B assets and scene definitions pinned at c07fb73; no source branch writes.
Preserve resident native MoveIt/MTC/Pilz/OMPL generation and FANUC regressions.
Preserve all 12 physical cups, stable IDs and verified CAD contours. Current small-carton
tasks use SIMULATED_INDEPENDENT_CUPS: a nonempty selected subset must fully seal on
one target face at actual FK; unselected cups retain all collision geometry. Hardware
independent_control_verified remains evidence, never inferred from simulation authorization.
No FANUC wrist/neighbor exemptions for ECO65. The 2026-10-19 user authorizes 150x100x100 mm
cartons, narrower conveyors and finite robot/stack layout changes; regenerate all identities.
Keep private assets and generated snapshots/USD/images/videos ignored.
Use one combined compact/warehouse scene and a newly generated cold single-carton plan.
No hardware or SDK; offline replay stays PLANNING_ONLY_NOT_EXECUTABLE / KINEMATIC_REPLAY.
Run directed checks only. Reuse existing isolated remote environments, no upgrades.

# Historical FANUC instructions (apply only to retained FANUC entries)

# Codex development instructions

## Goal
Build a production-oriented first-layer geometric simulator for trailer unloading by a six-axis industrial robot. Keep it deterministic, testable, and independent from any heavyweight simulator.

For the current FANUC M-710iD/70 branch, the immediate goal is to close one physically executed, layout-bound pick-and-place cycle using the complete official FANUC model at `FANUC-CORPORATION/fanuc_description@fb40c9803a826ba68c7c8e28ba904a25efa7fcd2`, the supplied Wantai tool geometry, fail-closed collision acceptance, and Isaac rigid-body dynamics.  The confirmed layout and its frozen scene snapshot remain the single source for CPU planning, collision geometry, replay, and evidence.  The official public link inertials, joint limits, velocities, and effort limits are accepted engineering simulation inputs for this work; machine certification remains a separate evidence field and must not gate simulation.  The old V3 104-task and 129-carton populations remain historical algorithm regressions and are not engineering acceptance denominators for this new layout.

The active user-approved simulation policy exempts the official J5_link/J6_link versus owned tool colliders, consistently in CPU planning and Isaac, plus the persistent flexible-cup/non-target-stack acceptance exception specified below.  During attached stack separation, target/stack contacts may use planner_relaxed_physics_checked: real carton collision, gravity, friction, progress and disturbance monitoring remain active in Isaac.  Free transit restores normal object-pair rules.  These explicit assumptions permit engineering execution and are not machine certification.  Resolve tool representation coverage from the existing CAD, rather than waiting for a user certificate.  Historical strict initial-clearance failures remain evidence of the previous policy, not blockers for the active one.

This round uses `ideal_independent_cups`: all 72 cups have stable independent IDs and commands, every commanded cup must have a geometrically valid full seal ring on the selected target, and at least one valid cup is required.  No minimum load-bearing cup count, vacuum-force, shear, peel, leakage, or break-envelope check may reject a grasp in this explicit mode.  This holding-capacity assumption never permits remote attachment, wrong-carton attachment, rigid-tool penetration, collision bypass, payload mass reduction, infinite joint effort, or pose teleportation.

The September 17 step-one update selects the explicit `proof_of_concept`
profile for the ordinary planning and continuation entries. It uses
`ideal_independent_cups`, bounded ideal reception after actual attachment and
constraint removal on the same carton in a checked receiving region, and ideal
outfeed via -Y transverse / -X longitudinal routing until the entire envelope
crosses X=-3.2 m. Record `RECEPTION_ASSUMED` separately from measured physical
reception; never synthesize top-contact observations. Other colliders and all
pre-handoff physics retain the existing rules. Explicit historical configurations
retain physical-reception/strict-physics semantics. This is not machine or
physical-downstream qualification.

Planning in this profile has no business wall-clock deadline. Finite solver
iterations and the existing finite candidate definitions remain, with fair seeded
retries and visible unsearched counts. Preserve input resource limits and all
physical failure monitors. Deliver a checked complete baseline and execution
bundle before optional optimization. This round runs one representative new-world
single-carton cycle only, retaining any failure; no full row or repeated physical
trials without further instruction.

The user-selected default recording profile is 640x360 at 5 fps, normal time.
Keep the existing live world and its recording profile until that run finishes.
Lower rendering cadence must not lower physics or receiver-monitor cadence.

September 20 persistent video preference: place runtime parameter panels at the
bottom left and keep only target, phase/simulation time, attachment/cup state,
and reception/outfeed counts. Clearly distinguish ideal reception from physical
reception. Omit verbose planner, collision-policy, belt and waiting diagnostics
from video panels; retain them in evidence. Apply this to all future recordings.
Historical burned-in overlays remain part of original evidence. The requested
16x 720P montage is a presentation derivative, not a new recording default.

## November 9 ECO65-B stage-one integration scope

The explicit current user request supersedes earlier source-branch and no-SDK restrictions for
`feat/v0.6-eco65-ubuntu-real-integration`, based on `269ab67f8932771b6f1ad1f43ed73beaf6f90602`.
Target Ubuntu 22.04 with existing Humble/MoveIt. Keep all physical execution unavailable:
no robot motion/stop, valve/threshold/conveyor commands or automatic connection, including
legacy enable_hardware configuration, alarms and shutdown. Keep observation adapters isolated
from the old GUI/executor. Preserve original calibration status, missing-session evidence,
70 mm probe versus 140 mm tool, explicit world/base transforms and original observation clocks.
Do not change grasp candidates, IK search or placement internals. The prototype cartons remain
150 x 100 x 100 mm with all placements on the transverse conveyor and retained trailer/layout;
do not restore forced 40-box counts, the 100 mm top-suction threshold or J1 direction constraints.
Never describe replay/fake-device acceptance as hardware validation. See docs/eco65_ubuntu_workbench.md.

## Architecture constraints
The November 10 explicit asset-publication request overrides the older local-only asset
ignore rules: publish the current project's local/GPU assets and available model weights
on `feat/v0.6-eco65-ubuntu-real-integration`, using Git LFS for large files and an exact
SHA-256 inventory. Preserve distinct versions and original bytes; do not rewrite Git
history. Keep credentials, runtime installations, incomplete downloads, transfer caches
and run logs excluded. Asset publication does not authorize hardware control, new
simulation runs, model-weight execution or changes to calibration validation status.

- September 15 persistent user update, overriding the earlier flexible-cup neighbor rules: this round and future rounds do not reject flexible-cup contacts with named non-target stack cartons (`compliant_cup_neighbor_contact_mode=ignore`), in CPU and Isaac contact acceptance. Retain physical collider ownership, target identity, full target seal-ring and target compression checks. This does not exempt rigid inserts, the rigid tool, robot, floor, walls, conveyors, or unknown objects. Physical response is retained; this acceptance assumption does not claim neighbor-contact qualification.
- Keep `geometry.py`, `robot.py`, `scene.py`, `ik.py`, `planner.py`, and `grasp.py` independently testable.
- Do not introduce Isaac Sim, ROS 2, or GPU dependencies into the core package.
- Add heavyweight backends behind adapters and optional dependencies.
- Preserve the world convention: +X into trailer, +Y left, +Z up.
- SI units only: metres, radians, seconds, kilograms.
- Never silently accept an invalid home configuration or colliding goal.
- Every new planner or robot backend must expose deterministic RNG seeding.
- September 17 POC collision step 2: the explicit POC pair policy uses total uninflated surface gaps of 5 mm for robot/tool, robot/environment, tool/environment and free payload/environment; robot self pairs retain intersection/contact checks with no extra engineering gap. Legacy explicit configs retain their prior margins. POC side walls use the finite frozen scene geometry. Preserve all checks and existing owned J5/J6, named flexible-cup neighbor, assembly and stage-scoped target/stack permissions. PhysX offsets, response, dynamics and control rates remain unchanged; proxy overlap and unknown evidence fail closed and must not be called proven original-CAD penetration.
- Verify tool solid sources, units, transforms and outward coverage automatically from existing CAD assets; preserve uncertain rigid parts conservatively and distinguish flexible cup lips from rigid inserts.  Compute readiness from these checks and the effective policy, never from permanent false flags.
- Apply wrist/tool exemptions by physical link and collider ownership, not broad path substrings or whole-body filtering that could hide environment contacts.
- Do not let payload qualification failures short-circuit geometric search, and do not modify FANUC load curves to manufacture a pass.
- Keep official-model simulation readiness independent from machine certification; record both without combining their booleans.
- Preserve all official per-link inertials including non-diagonal tensor terms, the independent J3 joint, `flange`/`fanuc_flange` transforms, and official finite velocity/effort limits.
- In `ideal_independent_cups`, retain three distinct 72-bit masks: geometrically eligible, commanded active, and actual contact.  Recompute actual contact from actual robot and carton poses before attachment.
- Preserve the original 104-task grid denominator and the 40/27/32/30-carton continuous scenes.
- Do not reinterpret those legacy denominators as acceptance evidence for `m710id70_unloading_layout_v1`.

## Preferred next milestones
1. Load and hash-verify the fixed official FANUC xacro, visual meshes, collision meshes, license, joint/frame semantics, and exact per-link inertials as one model; retain the supplied raw CAD only as historical assembly evidence.
2. Recompute the fixed mounting transform from the official base mesh so its front extent remains at world X=-1.1 m without changing the confirmed assembly envelope.
3. Unify the user-approved wrist/tool and stage-scoped depalletizing contact policy, verify actual tool coverage, and derive a legal initial state without moving the fixed assembly.
4. Execute one complete dynamic pick, then continue in the same physical world using highest-row-first, stable row-center expansion, height-dependent soft face preferences and adaptive placement on either conveyor.  Derive task counts, rows and occupancy from actual remaining states; do not parse carton IDs or hard-code five candidates.
5. Execute through the optional Isaac adapter with official inertials and finite limits, a 20 kg tool and the unchanged 42.5 kg carton. Attach only after actual contact. SUPPORTED_RELEASE requires actual support; SHORT_DROP_RELEASE requires a bounded qualified release region and available predicted landing region, followed by separately measured actual reception. Preserve the same body's velocity, mass, inertia and collision on release.
6. Optimize bounded offline approach, SE(3) extraction, release and departure with one-step next-carton lookahead in the existing same-world executor. Pregrasp, support lift, normal withdrawal and vertical residence are optional motions, never mandatory 100/300 mm stations. Keep base scans, lift/extension changes, general online control and ROS/vision out of scope.
7. Placement working normals point into the carton: TOP_DOWN=[0,0,-1], RIGHT_WALL_FACING=[0,-1,0], TRANSVERSE_SIDE=[1,0,0]. Preserve historical plans separately and invalidate stale motion semantics.
8. The October 1 integration request supersedes the source-branch restriction: integrate only the reviewed feasibility core `4ceb9487e8e650a82243fa10b2c4e91ff3ec48cd` and MoveIt backend `c7e4b486b3bf50fc607cf1c826c441fc688dbdfe` in `feat/v0.5-moveit2-native-single-carton`. Run planning, checks and Isaac execution on the authorized GPU server in the existing isolated environments. Never modify or push the source branches, merge unrelated branches, reset, or force-push. Native-cold forbids historical solution input and legacy motion generation. Every nonzero edge needs current-run native provenance; Isaac may run once only after every planning/export/execution gate passes. Preserve any failure and report its exact scope.
9. The September 17 proof-of-concept step stops after the directed CPU checks and one representative single-carton Isaac cycle. Retain failures. Do not default to another full row, fifth-carton search, or the historical populations. Use 640x360 at 5 fps and 1x physical time, preserving physics/control/contact-monitor rates. The previous physical world ended; new-world trials must be identified separately without cross-world completion counts.

The detailed contracts, failure taxonomy, metrics, and acceptance gates are in `docs/development_priorities_m710id70_v3_recovery.md`.

## Testing
- Add unit tests for every geometry primitive.
- Add regression fixtures for known reachable and unreachable grasps.
- Add focused regressions for allowed initial payload proximity, motion toward/away from a neighbor, and restoration of normal collision margins in free space.
- Keep strict final FK, joint-limit, official robot mesh collision, qualified rigid-tool clearance, and full-ring suction-coverage checks on every task-set IK candidate.
- Keep the default demo under five seconds on a laptop CPU.
- Run focused regressions for this round's changed policy, row ordering, support-region placement and physical execution.  Do not default to the old 104/129 populations or all historical backends.
- Add literal numeric tests for every confirmed layout dimension; do not prove a constructor with formulas copied from that same constructor.
- Verify snapshot and replay fingerprints, all 40 carton identities, legal assembly contacts, illegal penetration, and deterministic initial-state evidence.
- During focused Isaac development rounds, do not make full `pytest`, the 104/129 task populations, a 40-carton clear, repeated qualification audits, or performance sweeps delivery prerequisites.  Run only changed-module import/numeric checks and the requested physical cycle unless a concrete failure needs a direct regression; all runtime collision, joint-limit, attachment, release, and state-feedback gates remain mandatory.
