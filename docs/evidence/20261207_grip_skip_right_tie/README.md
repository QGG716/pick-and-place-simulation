# 2026-12-07 吸附失败的箱子跳过、同一帧接着抓下一箱、两箱并排先右后左

## 起因：现场作业 11d94875（现场树 20261207-a96a611，变体 `_default_size`）

两箱并排在最上层，"一次看、成批规划"（B1–B6）在生效。

| 轮 | 观测 | 层中线距离（右 / 左） | 选中 | 结果 |
|---|---|---|---|---|
| 1 | 批首 | 65.4 / 66.1 mm | 右（近 0.7 mm） | 吸附超时：四个通道一直在 −2 到 −4 kPa（阈值 −60）。按"只记录不停下"空载走完；本批以 CYCLE_GRIP_FAILED 结束，执行中已算好的左箱预规划被丢掉 |
| 2 | 重新看 | 65.1 / 66.3 mm | 右（近 1.2 mm），右箱还在原处 | 同样吸附超时 |
| 3 | 重新看 | 65.0 / 67.0 mm | 右在前 | 两箱外拉一开始都被 SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION 拒绝（12-07 开关 B 那一类，原生 C++ 未做） |

两层原因：

1. 两箱并排时，层中线正好落在两箱之间，哪箱算"中间"由不到 1 mm 的测量差决定。D4 的"等距先左"只在 0.1 mm 内算等距，实际用不上。
2. 吸附失败后，旧流程结束本批、重新观测、从头排序。作业不记得哪箱吸附失败过，所以真空起不来时会一直抓同一箱。

## 用户决定（2026-12-07）

- "吸附失败的箱子下一轮就跳过，继续下一箱"
- "先右后左"
- "应该是看一次，把视场中能看全的箱子都规划出来，这条我记得是已经实现了的"

第三条已经实现（B1–B6）。上面第 1 轮之后，左箱其实已经用第一帧规划好了，是吸附失败把这一批中途切断、把左箱的计划丢掉了。

## 实现（两个显式开关，缺省 = 不变）

### `continuous_job.grip_failed_target {mode: SKIP_REST_OF_JOB, match_tolerance_m: 0.05, basis}`

- **箱子仍在场景里：** 吸附失败那一轮的箱子还在箱堆上，在每个场景里照旧是障碍物、支撑体、邻箱，"上面压着箱子不能先抓"的规则不变。
- **只退出搜索：** 本次作业不再搜索它。在之后的帧里，按实测中心找离它最近、且在 0.05 m 以内的实测箱，该箱从搜索顺序中去掉；一层里没有可搜的箱子了，就去掉这一层。
- **批内不再结束本批：**
  1. 执行中算的下一箱预规划是按"这一箱已被拿走"做的，所以丢掉（`GRIP_FAILED_TARGET_STILL_ON_STACK`）。
  2. 用同一个批首帧、把失败的箱子留在原处（不算已取），重新规划队列里的下一箱。机械臂停在观测位等这次规划完成。
  3. 箱间本地深度复核不变。它的 cycle 一项只有在"该箱被留在场景里"时，才放行吸附失败的那一轮；仍要求 COMPLETE 且释放经压力确认。
  4. 之后照常提升、执行，`plan_source` 记为 `BATCH_PREPLAN_AFTER_GRIP_FAILURE`。
- **作业结束条件：**
  - 连续 3 轮吸附失败仍结束作业（GRIP_FAILED_REPEATEDLY），批内也算；
  - 只剩吸附失败过的箱子时，结束原因是 `ONLY_GRIP_FAILED_TARGETS_LEFT`。
- **逐轮模式（不开批）：** 下一次观测时同样跳过。
- **记录：**
  - 事件：`grip_failed_target_skipped_for_job`、`batch_after_grip_failure`；
  - 轮次记录：`grip_failed_target`；
  - 状态：`grip_failed_targets`；
  - 排序记录：`grip_failed_skipped`。
- **"跳过"的读法：** 读成"本次作业内不再抓"，不是"排到最后再试一次"。

### `target_order.middle_tie {prefer: RIGHT, tolerance_m: 0.02, basis}`（只用于 TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT）

- **等距的判法：** 离层中线的距离与最近者相差不超过 `tolerance_m` 的箱子都算等距，取 `prefer` 一侧里最近的那箱作"中间"。
- **之后的顺序不变：** 先左侧由近到远，再右侧由近到远。所以两箱并排时是先右后左；三箱及以上、中间那箱明显居中时不受影响。
- **替代 D4：** 在这个开关下，替代 D4 的"等距先左"。
- **记录：** 每层的排序记录里有 `middle_rule`（规则、容差、最近距离、等距的箱子、选中的箱子）。
- **0.02 m 怎么定的：** 实施者取的值，待用户确认。同型号、同朝向的两箱并排时，差值来自测量噪声（现场 0.7–1.2 mm）；一宽一窄（175 / 133 mm）时差值是宽度差的一半，即 21 mm，按最近的算。

## 新的带日期变体

`outputs/workbench/single_carton.field_obsR_20261207_default_size_skip_right.json`（不进 git，与其他变体相同）：

- 内容：`_default_size` 加上面两个开关，其他不变；
- SHA-256：`fb4bad422aff3c29f25ac5374f5804644cde7087708bed8307f90d5c05604162`；
- `config_issues` 为空。

现用的现场配置和正在运行的现场树都没动。

## 验证

- **单元和流程测试：** `tests/test_grip_failed_skip_right_tie_20261207.py`，28 项全过。
  - 开关校验；
  - 11d94875 的距离；
  - 左箱近 1 mm 仍先右；
  - 超出容差按最近；
  - 中间箱居中时不变；
  - 按中心匹配、空层去掉；
  - 脚本化批流程：失败后用同帧接着抓左箱，失败箱不算已取、复核放行、下一批首跳过后以 ONLY_GRIP_FAILED_TARGETS_LEFT 结束；
  - 不开开关时行为不变；
  - 批内连续 3 次失败结束作业；
  - `_recheck` 的 cycle 一项；
  - 逐轮模式；
  - 真 TaskManager/Job/Cycle 加假 IO 的两次端到端。
- **相关老测试：**
  - `test_continuous_job`、`test_continuous_ui_status`、`test_grip_failure_record_and_continue_20261201`、`test_software_gap_round4_20261206`、`test_ui_process_work_round3_20261206`，以及 `test_software_gap_20261203` 里的排序和批流程用例：全过；
  - 3 个失败在未改的 df5478b 上同样失败：round2 的两个复核桩缺 `sweep` 参数、`_SyncPool.submit` 参数个数；
  - 其余报错是本工作树没取 LFS 文件（`configs/local/eco65_desktop/tool.json` 是指针）。
- **假 IO 端到端**（`tools/software_gap_fake_job.py`，新参数 `--grip-fail-at N` 和 `--grip-failed-target`；第 N 次吸附不建真空，用真实的 Cycle 吸附失败路径）：
  - 3 箱、一批、第 1 次吸附失败：carton-1 失败，同一帧接着抓 carton-2、0、3，作业 CARTON_COUNT_REACHED，完成 3 箱。复核的 cycle 项为 PASS，记 `grip_failed_target_kept: carton-1`。
  - `--per-frame 2`：第 2、3 批批首都把失败的 carton-0 认出来（距离 0）并跳过。
- **真实作业 11d94875 的排序重放**（`replay_job_11d94875.py` → `replay_job_11d94875.json`，只读现场记录，不规划）：
  - 第 1 轮：按新规则仍是 [右, 左]（等距，选右）。
  - 第 2 轮和第 3 轮那两帧：失败的右箱分别在离第 1 轮中心 3.7 mm、5.4 mm 处被认出并跳过，只剩左箱。
  - 新流程里第 2 轮根本不会重新看：左箱用第 1 轮那一帧重新规划。

## 没做 / 没验证

- 真机没跑，物理验收 NOT_RUN。
- 失败后重新规划下一箱时机械臂停着等（约等于一次批内规划，现场 15–25 s）。也可以在吸附失败那一刻就重启规划，和空载走完的那段重叠起来，但没做。
- 主目录里另一个会话留下的"已取箱仍在"复核（taken_gone）还没提交。它改的是同一个 `job.py`，合并时要一起处理。
- 两次吸附失败的根本原因是真空（全程只有 −2 到 −4 kPa），要现场查气路。
