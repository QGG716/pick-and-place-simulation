# 2026-12-09 释放后直接去下一箱、释放时箱边平行 x/y 轴

## 起因

现场作业 86949658（现场树 20261208-bf91403，13:59–14:02）：

- 两轮都是负压超时（`GRIP_PRESSURE_TIMEOUT`）：吸盘通道只有 −1.5～−2.4 kPa，要求 −60 kPa。机械臂按“吸附失败只记录、走完流程”空跑了全程。
- 第 2、3 轮拍的帧里，顶层两箱都还在原处，各被推后 1–2 cm。
- 每轮之间机械臂都回到观测起点：
  - 第 1 批后面那箱（同帧预规划，失败箱留在原处）在箱间复核没过：目标区域变了，深度丢失 3.6%，上限 1%。这一批因此结束，重新观测。
  - 就算吸附成功，按原设计每箱也是“释放 → 空载回观测起点（停下拍复核帧）→ 接近下一箱”。

## 用户决定

- “先解决问题一，前箱释放完，直接去下一箱”。此前已说明代价：批内每箱之间不再有复核。
- “我补充一点，释放时要求箱子的边要平行于x轴或y轴，这样才能被纵带很好的运走”。

## 实现（两个显式开关，缺省不变，没有原生改动）

### `continuous_job.batch.next_carton_start {mode: RELEASE_POSE_DIRECT, basis}`

规划：
- 本箱开始执行后，批内下一箱从本箱**计划的释放位**（`q_release`）开始预规划。
- 预规划的观测对象带 `return_j1_rad` = 本箱 `q_return` 的 J1，也就是批首观测位的 J1。规划器的空载回程因此仍回到相机能看到箱堆的观测位，不会回到释放位那个 J1。
- 计划里记 `observation_return.j1_rule = OBSERVATION_START_ARM_WITH_BATCH_HEAD_J1` 和 `j1_rad`，`Cycle.ready()` 按它重算回程终点并核对。

周期（`cycle.py`）：
- 有 `after_release` 决策函数时，释放压力确认后进入 `WAIT_NEXT_CARTON_AT_RELEASE`：空载，阀已释放并确认，静止停在释放位，离开超过到位容差即停。
- 每个监视周期问一次作业的决策：
  - `DIRECT`：本轮在释放位 COMPLETE（`ended_at = RELEASE_POSE_DIRECT_TO_NEXT_CARTON`），不发空载回程。
  - `RETURN`：照原计划发空载回程。
  - `WAIT`：继续等。
- 吸附失败的轮次一律 RETURN；决策函数异常或返回非法值也按 RETURN 处理。

作业（`job.py`）的决策逻辑：
- 回程（RETURN）的情况：
  - 本轮吸附失败；
  - 本批没有下一箱；
  - 下一箱没规划出来；
  - 批首帧过期（300 s）；
  - 计划过期（120 s）；
  - 等规划超过 120 s；
  - 实测关节偏离计划起点超过硬上限 0.5°，或需要重规划接近段、但接近段带过渡点。
- 规划还在跑：WAIT。
- 其余情况：DIRECT。偏离在 0.02° 以内直接用；0.02–0.5° 之间按 6d 第 6 项只重规划接近段。
- DIRECT 之后：提升预规划为当前计划（`plan_source = BATCH_PREPLAN_DIRECT_FROM_RELEASE`），记录 `next_carton_direct`（`recheck = NOT_RUN_CAMERA_NOT_AT_BATCH_HEAD_VIEW_USER_DECISION_2026_12_09`），然后执行。
- 吸附失败回到观测位后，走原来的“同帧重规划 + 箱间复核”流程；之后的箱子又恢复从释放位直接开始。
- 本批最后一箱照旧回观测位，下一批重新观测。
- 如果本轮已在释放位结束、下一箱却没能开始（提升被拒、接近段重规划失败），作业以 `ARM_AT_RELEASE_POSE` 结束。作业不会自己挪动机械臂，请用“移到观测起点”。

配置前提（`config_issues` → `direct_next_issues`）：
- `OBSERVATION_RELEASE_SEPARATE`；
- `return_to OBSERVATION_START_KEEP_J1`；
- `withdraw NONE`；
- `pre_execute_visual_recheck` 关闭（释放位看不到箱堆）。

### `release_pose.edge_alignment {mode: CARTON_EDGES_PARALLEL_TO_BASE_XY, basis}`

只在 `OBSERVATION_RELEASE_SEPARATE` 下有效（`region_release_option`）：

- 工具仍朝 −Z，区域点和高度规则不变。
- 在原规则算出的释放姿态上，再绕过 TCP 的竖直轴转一个角度，让带着的箱子两条水平边平行于基座 X/Y：
  - 先取最小转角（|转角| ≤ 45°）；
  - 这个转角没有有效逆解时，再依次试 +90°、−90°、180°。
- 正运动学核对在原来“位置 1 mm、工具轴 0.5°”之外，再加一项：箱边与最近基座轴的夹角在 0.5° 以内（实施者取值）。
- 箱子朝向是接触时测得的朝向，刚性带过去；测量误差仍在，例如 12-08 记录的系统性约 2.25° 横滚。
- 开关不开时调用方式不变：不传 `box` 参数。

## 验证

- `tests/test_direct_next_edge_align_20261209.py`：28 项全过，内容如下。
  - 开关校验、配置前提；
  - 决策函数 10 种情况；
  - 周期在释放位：DIRECT、WAIT 转 RETURN、吸附失败和决策函数异常都按 RETURN、等待中被挪动即停；
  - 回程 J1；
  - 箱边对齐：8 个初始偏角下 4 个转角都对齐，位置和工具轴不变；`region_release_option` 用正运动学核对，开关不开时行为不变；
  - 两个假 IO 端到端（真实 TaskManager / ContinuousJob / Cycle）。
- 假 IO 结果（`fake_io/`）：
  - `fake-direct.json`：3 箱一帧。下发顺序为“接近、接触、脱垛转运”×3，最后才有一次空载回程；2 次 `next_carton_direct`，没有箱间复核。软件间隔（释放 COMPLETE → 下一箱接近段提交）0.004–0.007 s。
  - `fake-direct-gf.json`：第 1 箱吸附失败 → 空载回观测位 → 箱间复核通过 → 同帧下一箱。之后两箱又从释放位直接开始；共 2 次空载回程。
- 现有定向测试：
  - 连续作业、批量、观测/释放分开、脱垛+转运一段、第二轮软件间隙等 8 个文件加新文件：270 passed。
  - 3 个失败（`test_eco65_batch_task.py`）和 1 个失败（`test_parallel_box_recovery...` 的假进程池签名）在改动前的 80cbcbf 上原样存在。
- 变体配置检查：`config_issues` 为空；连续界面 `--check-config`（dev20 前缀）无问题。

## 未运行 / 未验证

- **用真实帧、真实规划器的离线重放还没跑**：从释放位直接规划下一箱的接近段，以及箱边对齐后的释放逆解和转运直线。现场界面开着时跑重载重放会影响真机（11-30 的教训），要等用户同意。
- 真机未运行，物理验收 NOT_RUN。
- 吸附不上（−2 kPa）是气路/真空问题，要现场查。
- 底排被当成可抓（“上方压着”判断只用测量盒，单面箱厚度只有 3–4 mm）还没修，用户说先解决问题一。
