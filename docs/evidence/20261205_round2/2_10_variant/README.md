# 2.10 新现场变体 `single_carton.field_obsR_software_gap_20261206.json`（2026-12-05）

在用的现场配置不改。新变体 = 12-02 现场配置 `single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json` + 下表各键。
需要原生前缀 `M710_MOVEIT_INSTALL_PREFIX=<repo>/install/moveit-dev14`（libm710_kernels ABI 3、libm710_prepare ABI 1），
不设时规划器拒绝启动（2.6，错误里写明前缀和路径）。

## 配置校验

`M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev14 python -m unloading_sim.workbench.continuous.ui --config <变体> --check-config`：
single_carton_issues = []，continuous_job_issues = []（`check-config.json`）。

## 与 12-02 现场配置的逐键差异（47 项）

| 键 | 12-02 现场配置 | 新变体 |
|---|---|---|
| `box_recovery_processes` | （无） | 4（用户决定 D8，2026-12-05 晚） |
| `box_recovery_processes_basis` | （无） | User decision D8 2026-12-05 "二是箱体恢复并行，开关要打开"; 25 field frames byte-identical … |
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
| `plan_digest_implementation` | （无） | OPTIMIZED |
| `prepare_implementation` | （无） | NATIVE_LIBRARY |
| `reach_over_implementation` | （无） | NATIVE_LIBRARY |
| `preplan_pool_handback.mode` | （无） | WAIT_FOR_RETURN |
| `preplan_pool_handback.timeout_s` | （无） | 30 |
| `record_only_audits.basis` | （无） | User decision 2026-12-03 (task eco65_software_gap_4s_prompt.md section 7) - M (as proposed) |
| `record_only_audits.mode` | （无） | AFTER_PLAN_READY_ASYNC |
| `record_only_audits.worker.basis` | （无） | Round 2 task section 2.4 option (b), user decision D6 2026-12-05: record-only audits on one nice+10 process, n… |
| `record_only_audits.worker.mode` | （无） | DEDICATED_PROCESS |
| `rejected_contact_evidence.basis` | （无） | User decision 2026-12-03 (task eco65_software_gap_4s_prompt.md section 7) - step 4e |
| `rejected_contact_evidence.mode` | （无） | AFTER_PLAN_READY_FILE |
| `release_region_screen_order.basis` | （无） | Round 2 task section 3.3: result-identical earlier rejection of release region points |
| `release_region_screen_order.mode` | （无） | LINE_FIRST |
| `standing_observation.after_cycle.basis` | （无） | User decision 2026-12-03 (task eco65_software_gap_4s_prompt.md section 7) - Q (as proposed) |
| `standing_observation.after_cycle.mode` | （无） | RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE |
| `standing_observation.basis` | （无） | User decision 2026-11-25 standing observation (refresh 30 s as the 2026-11-25 field variant); the task 2026-12… |
| `standing_observation.refresh_s` | （无） | 30 |
| `topp_implementation` | （无） | NATIVE_LIBRARY |

## 测量（队列 q20261205r2，ec84e1d；`../measurements/`）

ec84e1d 早于 917351e（预规划归还事件）和 99cb6c2（只记录审计在落盘后启动）；这两项只改调度，不改计划。

**0a（25 条，批首规划）：** 25/25 PLAN_READY。与 kernels3 的计划差异全部来自 2.7 的补抬方向（`../2_7_rise/README.md`）。

| 环节（中位 / p95 / 平均，s） | kernels3（e7a7e38） | 结果不变开关 r2same | 变体 20261206 |
|---|---|---|---|
| 入口到 PLAN_READY | 6.62 / 12.12 / 7.98 | 5.65 / 11.35 / 6.93 | **5.53 / 9.49 / 6.16** |
| 搜索前 | 0.50 / 0.54 / 0.50 | 0.50 / 0.53 / 0.50 | 0.51 / 0.58 / 0.51 |
| 候选搜索（`search_box`） | 4.85 / 10.19 / 6.26 | 4.90 / 10.56 / 6.15 | 4.76 / 8.63 / 5.37 |
| 其中释放网格逐点 | 2.18 / 9.76 / 3.27 | 1.85 / 7.80 / 2.80 | 1.92 / 7.74 / 2.71 |
| 等审计 | 0.53 / 1.08 / 0.60 | 0.47 / 0.87 / 0.54 | 0.46 / 0.82 / 0.51 |
| 注册 | 0.14 / 0.17 / 0.14 | 0.08 / 0.13 / 0.09 | 0.08 / 0.09 / 0.08 |
| 证据落盘 | 0.44 / 0.54 / 0.46 | 0.14 / 0.22 / 0.14 | 0.14 / 0.23 / 0.14 |
| 就绪摘要 | 0.58 / 0.72 / 0.57 | 0.01 / 0.02 / 0.01 | 0.01 / 0.02 / 0.01 |

（证据落盘从 0.44 降到 0.14 s 有一部分是 0a 单记录进程里只记录审计没和写盘重叠，见 `../3_1_digest/README.md`；
99cb6c2 之后连续作业里也不重叠。）

**0f（25 帧，成批 2 箱）：** `../measurements/0f-variant-ec84e1d-summary.json`

| 项 | d427299 | 变体 20261206 |
|---|---|---|
| 成批 2 箱 | 18 / 25 | **22 / 25**（其余 3 帧 3d6ec7b8、4503c9b9、ee697260：顺序里第 1 个目标规划不出，首箱取了第 2 个，本层没有剩下的箱子；25 帧都是 QUEUE_DONE） |
| 首箱规划（中位 / p95 / 平均） | 9.59 / 15.00 / — | **5.48 / 9.30 / 6.21** |
| 第 2 箱规划（中位 / p95 / 平均） | 10.09 / 11.03 / — | **6.70 / 7.22 / 6.70** |
| 5f 预检 通过 / 拒收 | 46 / 14 | 49 / 6 |
| 失败 | 1（f11ee239 第 2 箱支撑面穿透） | 0 |

0f 里第 2 箱是顺序规划（不与执行重叠），时长就是预规划本身的耗时。
