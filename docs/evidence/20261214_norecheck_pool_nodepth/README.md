# 2026-12-14 夜：取消箱间复核、"规划不出"后保留常驻进程池、无深度检测按工作空间外、放宽取帧停稳判据；第三层右箱规划慢的根因

用户 2026-12-14（看完现场树 20261214-fbe072a 的作业 89ae9ad9 / d47746a3 / 38a94eaa 后）：

> "一是取消箱间复核，我记得之前说过取消，但一直没取消掉，二是第三层右箱规划慢，你应该要提前告诉我，毕竟做过那么多次仿真，该箱的摆放该朝哪个方向调整，你应该都知道，而不是去做选项B（只是表象，不是根因），三是一次正常的"规划不出"之后保留常驻进程池，四是D按你的意见改"

随后补充：

> "我补充一点，"关节在 0.55 s 内的变化不超过 0.02°"，这个阈值太严格了，要放宽"

范围：
- 分支 `feat/eco65-eight-carton-20261213`。
- 每项都是显式开关，缺省 = 不变。
- 不改原生代码（dev21）。物理验收 NOT_RUN。
- 新变体 `single_carton.field_obsR_20261214_eight_norecheck.json` = `_eight_nostop` 加下面 4 个开关，由 `docs/evidence/20261213_eight_carton/make_variants.py` 的 `norecheck()` 生成。

## 一、取消箱间复核

**为什么之前没取消掉**（我的问题）：
- 12-07 的"已取箱不再做复核"，我只理解成去掉 taken_gone 这一项。
- 12-09 的"前箱释放完直接去下一箱"，只对直接去下一箱的情况跳过复核。
- 所以吸附失败后回观测起点的那一箱，仍然要拍复核帧。作业 89ae9ad9 就停在这里：
  - 回程"到达"时关节离目标还差 0.196°，并且仍以约 0.5°/s 的速度在收敛；
  - 复核帧等"0.4 s 内变化不超过 0.02°"等了 4 s 超时，作业以 OBSERVATION_TIMEOUT 结束。

**改法**：开关 `continuous_job.batch.between_carton_recheck {mode: OFF_START_FROM_LIVE_JOINTS, basis}`。
- 批内下一箱不再拍复核帧，也不做深度项（目标未变、空间无新物、取走空间、taken_gone）。
- 保留：
  - 上一轮的完成、释放确认、吸附失败箱保留在计划里；
  - 帧的有效期、计划的有效期；
  - 起点项，改按实时关节判断。
- 起点项的判断（`ContinuousJob._live_start`）：
  - 离计划起点不超过 0.02°：照原计划走；
  - 停稳、在硬上限 0.5° 内、接近段没有过渡点：从实时关节重规划接近段（同 6d 第 6 项）；
  - 超过硬上限：这一批结束，START_OFFSET_HARD_CAP；
  - 接近段带过渡点：这一批结束，START_OFFSET_APPROACH_HAS_VIA；
  - 到计划有效期还没停稳：这一批结束，START_NOT_SETTLED。
- 这里"停稳"指 0.4 s 内变化不超过起点容差 0.02°。执行时的起点检查也用 0.02°，臂没停稳就重规划，执行时还会被拒。
- 事件 `box_start_without_recheck`；轮次记录 `recheck: NOT_RUN_USER_DECISION_2026_12_14`。
- 与 taken_presence REQUIRE_GONE 同时打开会被拒（那一项需要复核帧）。

## 二、第三层右箱为什么慢：根因不在摆放

现场（作业 38a94eaa）的经过：
- 左箱吸附失败后，在同一帧（观测 bf8a51ea）上为右箱做预规划。
- 预规划跑了约 119 s，没有规划出来。
- 重新观测一次（b7f6a343），9.4 s 就规划出来了。

我用离线回放把这一帧的右箱往机械臂方向（+X）推近 3 / 5 / 7 cm（`--stack-closer-m`，从观测起点规划；脚本 `push_sweep.sh`，结果 `push_sweep.json`）：

| 帧 | 推近 | 结果 | 规划 s | 28 个候选的失败 |
|---|---|---|---|---|
| bf8a51ea（c6da7e59 记录） | 0 | 规划不出 | 71.8 | 6 个接触终态 1.25 mm，22 个接近段够不着、耗尽预算 |
| bf8a51ea | 3 cm | 规划不出 | 70.3 | 16 个接触终态 1.25 mm，12 个耗尽预算 |
| bf8a51ea | 5 cm | 规划不出 | 38.5 | 接触终态 1.25 mm 为主 |
| bf8a51ea | 7 cm | 规划不出 | 16.6 | 26 个接触终态 1.25 mm，2 个耗尽预算 |
| b7f6a343 | 0 | PLAN_READY | 6.4 | — |
| b7f6a343 | 3 / 5 / 7 cm | PLAN_READY | 10.0 / 12.3 / 16.5 | — |

**结论**：推近只是让更多候选"够得着"，然后它们照样卡在接触终态，而且间隙都是 1.25 mm（要求 1.5 mm），和箱子放在哪里无关。

卡住的原因：
- 碰撞对：吸盘刚性芯 part_002_rigid / part_014_rigid 对目标箱包络（`endpoint-precheck.json`：required_pair_clearance_m 0.0015，surface_distance_m 0.00125）。
- 被吸的顶面，包络外边界的规则是"测得的顶面平面 + 3 mm 噪声余量，且不低于任何一个被接受的顶面点"（MEASURED_TOP_PLANE_PLUS_DEPTH_NOISE_ALLOWANCE_NEVER_INSIDE_AN_ACCEPTED_TOP_SAMPLE）。
  - bf8a51ea：外边界在拟合平面上方 5.45 mm，对应刚性芯间隙 1.25 mm。顶面靠后边缘有约 20 个点高出平面约 4 mm，再加 1.4 mm 像素足迹。
  - b7f6a343：外边界在拟合平面上方 5.07 mm，对应刚性芯间隙 1.63 mm。
- 顶面只有一个外边界：顶面任何位置（哪怕离吸盘很远的后边缘）冒出一小撮点，整个顶面的包络都跟着抬高。
- 余量只有约 0.25 mm（拟合平面上方约 5.2 mm 是分界线），所以同一个箱子换一帧就可能从"能吸"变成"全部不能吸"。

**我该提前说而没说的**：
- 这只箱子近边离 J1 轴 0.507 m，而这个高度顶吸最远只够到约 0.53 m。
- 只有吸具压在近边、一半伸出箱外的那几个位置（6 个吸盘以下）够得着，余量本来就很小。
- 其余候选每个都要耗掉 5 s 接近预算后才失败，这就是"慢"的来源。
- 但这次规划不出不是摆放造成的。

**摆放建议**：
- 第三层右箱现在的位置就能规划（b7f6a343，6.4 s），不需要为它调整摆放。
- 往机械臂方向推近只会让失败来得快一点（72 s 降到 17 s），推 7 cm 也规划不出来。

**真正能解决的办法**：都要改判据，我没有做，等你定。
- (a) 被吸顶面的外边界改用高分位数（例如 99.5 %）而不是最高点，或者只看吸盘下方那一块。
- (b) 刚性芯对目标箱的 1.5 mm 要求放小一点。

## 三、一次正常的"规划不出"之后保留常驻进程池

现场：
- 作业 d47746a3 最后一次规划"没有箱子能规划"，那个任务关掉了常驻进程池。
- 下一个作业的第一次规划重新启动 13 个原生进程，22.6 s 里有 13.3 s 花在冷启动上。

改法：开关 `resident_pool_after_no_plan {mode: KEPT_FOR_THE_NEXT_TASK, basis}`（配置顶层）。
- 主路径（非预规划）任务如果以"没有计划"的结果结束，进程池按预规划任务的方式还给规划器。"没有计划"指 ValueError（例如 NO_COMPLETE_PLAN、UNBOUNDED_INSTANCE_GEOMETRY）或预算用完。
  - 每个进程照常由 end_task 复位；
  - 只关本任务自己的记录写入、客户端和本任务的检查进程。
- 以下情况仍然关闭进程池：取消、规划器已关闭、主进程已退出、其它异常。
- 记录在 `planning-task-lifecycle.json` 的 `resident_pool_after_no_plan` 中。

## 四、D：没有深度的检测按"工作空间外"忽略

现场：作业 38a94eaa 第四层那一帧（观测 182f91af，任务 930c593e）的 det 4：
- 掩码 1538 像素，没有一个有效深度点；
- 被记成"未建模的检测"，规划在搜索前就以 UNBOUNDED_INSTANCE_GEOMETRY 停止，作业以 NO_COMPLETE_PLAN 结束。

改法：开关 `geometry.no_depth_detection_policy {mode: RING_DEPTH_OUTSIDE_WORKSPACE_IS_OUTSIDE, ring_px 8, min_ring_points 20, basis}`。
- 对掩码里没有有效深度的检测，看它外面一圈 8 像素；
- 有效点至少 20 个且全部在工作空间外：按 REJECTED_OUTSIDE / OUTSIDE_WORKSPACE_IGNORED 处理，场景记在 outside_workspace_ignored，不再算未建模；
- 否则不变。
- 8 px、20 个点是我选的值。所有现场树 133 帧里只有这一个无深度检测：外圈 4 px 只有 7 个有效点，8 px 有 48 个（最近 1.77 m，都在工作空间外），12 px 就碰到箱堆了（16 个点在工作空间内）。

用 930c593e 离线回放（`--config` 两个变体，同一帧同一掩码）：

| 变体 | det 4 | 未建模 | 规划 |
|---|---|---|---|
| `_eight_nostop`（现场） | HIDDEN_EXTENT_NOT_BOUNDED | [4] | UNBOUNDED_INSTANCE_GEOMETRY，未搜索 |
| `_eight_norecheck` | OUTSIDE_WORKSPACE_IGNORED | [] | 第四层第一箱 PLAN_READY，23.5 s（含回放的进程冷启动） |

## 五、放宽取帧的停稳判据

改法：开关 `stationary_rule {mode: RELAXED_POSITION_RANGE, range_deg, basis}`（配置顶层；0.02 < range_deg ≤ 0.2；现场值 0.1，是我选的值）。
- 界面进程启动时（TaskManager）生效：所有取帧（冻结帧、常驻观测、复核帧）的"0.4 s 内关节位置变化"从 0.02° 放宽到 0.1°。
- 其余不变：窗口 0.4 s、历史 0.55 s、最大间隔 0.1 s、速度 0.5°/s、帧龄和帧-关节配对 30 ms。速度上限下，帧和配对样本之间关节最多差 0.015°。
- 执行起点容差 0.02° 和硬上限 0.5° 不变（这是另一个阈值，要改需要你定）。
- 开了这个开关后，每次执行前连续作业都先按实时关节判断起点（同上面"一、"的规则，事件 `start_before_execute`）：
  - 臂还在收敛：先等它停稳；
  - 停在离起点 0.02°-0.5° 之间：从实时关节重规划接近段，再执行。
- 风险：如果现场臂在目标附近长时间来回小幅摆动超过 0.02°，执行起点检查仍会拒绝，作业停在 START_NOT_SETTLED。这时要你决定是否把起点容差也放宽。

## 测试

- 新增 `tests/test_recheck_off_pool_nodepth_stationary_20261214.py`：19 个，全部通过。
  - 开关校验；
  - 实时起点的 5 种情况（容差内、停稳重规划、超硬上限、带过渡点、0.196° 收敛中等待、放宽判据下来回摆动不重规划）；
  - 吸附失败后不拍复核帧继续下一箱；
  - 进程池：无开关关闭、有开关保留、取消仍关闭；
  - 外圈深度规则；
  - 停稳判据只在配置时放宽；
  - 变体生成写的是代码里的模式名。
- 相关旧测试 14 个文件：319 个通过，3 个失败，都和本次改动无关。
  - `test_software_gap_round2_20261205.py::test_parallel_box_recovery_returns_the_serial_boxes_in_order`：测试里的假池 `submit` 少 `options` 参数，HEAD 上也必失败。
  - `::test_dedicated_record_audits_do_not_block_the_next_plan` 和 `::test_without_the_wait_the_next_preplan_starts_without_the_pool`：时序测试，受负载影响。当时另一个会话的三维查看器在跑，负载约 7.7。在 HEAD 源码上同样时过时不过：交替各跑 6 次，HEAD 过 2 次，改后过 4 次。
