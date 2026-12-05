# 2.10 新现场变体 `single_carton.field_obsR_software_gap_20261206.json`（2026-12-05）

在用的现场配置不改。新变体 = 12-02 现场配置 `single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json` + 下表各键。
需要原生前缀 `M710_MOVEIT_INSTALL_PREFIX=<repo>/install/moveit-dev14`（libm710_kernels ABI 3、libm710_prepare ABI 1），
不设时规划器拒绝启动（2.6，错误里写明前缀和路径）。

## 配置校验

`M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev14 python -m unloading_sim.workbench.continuous.ui --config <变体> --check-config`：
single_carton_issues = []，continuous_job_issues = []（`check-config.json`）。

## 与 12-02 现场配置的逐键差异（40 项）

| 键 | 12-02 现场配置 | 新变体 |
|---|---|---|
| `continuous_job.batch.basis` | （无） | User decision 2026-12-03 (task eco65_software_gap_4s_prompt.md section 7) - B1-B6; preplan deadline = plan val… |
| `continuous_job.batch.frame_validity_s` | （无） | 300 |
| `continuous_job.batch.mode` | （无） | SINGLE_VIEW_BATCH |
| `continuous_job.batch.preplan_deadline` | （无） | PLAN_VALIDITY |
| `continuous_job.receiver_clearing.wait_position` | （无） | BEFORE_TRANSFER |
| `continuous_job.receiver_clearing.wait_position_basis` | （无） | User decision 2026-12-03 (task eco65_software_gap_4s_prompt.md section 7) - L "清空等待挪到'下一轮转运段开始前'" |
| `continuous_job.target_order.basis` | User decision 2026-11-26 "先高后低，同一层里先中间后两边"; layer tolerance 0.05 m (half the 100… | User decision 2026-12-03 (task eco65_software_gap_4s_prompt.md section 7) - B7 "每一层的抓放顺序都是先中间，再左侧，最后右侧"; B8 "以… |
| `continuous_job.target_order.channel_basis` | （无） | STEP layout side panels "侧边1^外部挡板框架": layout_part_341 inner face y=+0.210 m (right hand facing -X) and layout_… |
| `continuous_job.target_order.channel_lateral_bounds_m` | （无） | [-0.21, 0.497] |
| `continuous_job.target_order.facing_base_xy` | （无） | [-1.0, 0.0] |
| `continuous_job.target_order.facing_basis` | （无） | User decision D3 2026-12-05 "面朝方向，就是面朝 −X（不需正对）": facing base -X, left = base -Y; deviation only recorded |
| `continuous_job.target_order.mode` | TOP_LAYER_FIRST_CENTRE_OUT | TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT |
| `detach_end_precheck.basis` | （无） | Task eco65_software_gap_4s_prompt.md step 5f (detach end judged before the release region screen; same rules a… |
| `detach_end_precheck.mode` | （无） | BEFORE_RELEASE_REGION |
| `detach_outward_rise.basis` | （无） | User decision D5 2026-12-05 "5.5–5.9 按你的意见来" (5.7) |
| `detach_outward_rise.mode` | （无） | ALONG_NEAR_VERTICAL_EDGE |
| `detector.reuse_encoded_frame` | （无） | true |
| `detector.single_round_trip` | （无） | true |
| `fast_planning.basis` | （无） | User decision D5 2026-12-05 (5.5): fast tier off for batch head and in-batch |
| `fast_planning.mode` | （无） | OFF |
| `field_variant_basis` | 2026-12-02 OBSERVATION_RELEASE_SEPARATE variant of single_carton.field_step_layo… | Task eco65_software_gap_round2_20261205.md section 2.10 (user decisions D1-D7 2026-12-05): the 12-02 field con… |
| `live_inference_during_cycle.basis` | （无） | User decision 2026-12-03 (task eco65_software_gap_4s_prompt.md section 7) - step 4a |
| `live_inference_during_cycle.mode` | （无） | PAUSED |
| `multi_target_planning.basis` | （无） | Round 2 task section 2.9: 5c measured slower (CPU contention), kept off |
| `multi_target_planning.mode` | （无） | OFF |
| `observation_mode` | （无） | CONTINUOUS_STANDING |
| `payload_layout_implementation` | （无） | NATIVE_LIBRARY |
| `prepare_implementation` | （无） | NATIVE_LIBRARY |
| `reach_over_implementation` | （无） | NATIVE_LIBRARY |
| `record_only_audits.basis` | （无） | User decision 2026-12-03 (task eco65_software_gap_4s_prompt.md section 7) - M (as proposed) |
| `record_only_audits.mode` | （无） | AFTER_PLAN_READY_ASYNC |
| `record_only_audits.worker.basis` | （无） | Round 2 task section 2.4 option (b), user decision D6 2026-12-05: record-only audits on one nice+10 process, n… |
| `record_only_audits.worker.mode` | （无） | DEDICATED_PROCESS |
| `rejected_contact_evidence.basis` | （无） | User decision 2026-12-03 (task eco65_software_gap_4s_prompt.md section 7) - step 4e |
| `rejected_contact_evidence.mode` | （无） | AFTER_PLAN_READY_FILE |
| `standing_observation.after_cycle.basis` | （无） | User decision 2026-12-03 (task eco65_software_gap_4s_prompt.md section 7) - Q (as proposed) |
| `standing_observation.after_cycle.mode` | （无） | RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE |
| `standing_observation.basis` | （无） | User decision 2026-11-25 standing observation (refresh 30 s as the 2026-11-25 field variant); the task 2026-12… |
| `standing_observation.refresh_s` | （无） | 30 |
| `topp_implementation` | （无） | NATIVE_LIBRARY |
