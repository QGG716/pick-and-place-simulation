# 第 0 步：每箱规划用时的基线 · 2026-12-18

任务文件 `eco65_plan_overhead_20261218_prompt.md` 第 0 步（用户 2026-12-18 "按md开干"）。只测量，判定不变。分支
`feat/eco65-plan-overhead-20261218`，从 `feat/v0.6-eco65-ubuntu-real-integration` 的 5c8b63bd 起。

## 结论先说

1. **§2.4 第 2 条"每个请求的固定开销比碰撞计算大一到两个数量级"不成立。** 只对单状态的端点请求大约成立（固定开销约是碰撞计算的
   10 倍）；路径检查（接近线、中间点、各段审计）以碰撞计算为主。按箱算，固定开销和碰撞计算在同一个量级（见下表）。A1 仍然值得做：
   释放区筛选（405 个请求）、三类端点筛选（600 多个请求）这几类每次固定开销都远大于碰撞计算，但不能指望靠它把每箱时间砍掉一个量级。
2. **§2.4 第 3 条前半句成立，后半句不成立。** 中间点阶梯确实串行、全分辨率、没有粗查：`screen.approach_via` 是请求类别里最大的一类，
   a3d790dc 第 2 箱的预检 42 s 里大部分是它（A2 的对象）。"自碰撞到审计才发现"不成立，见 `../20261218_plan_overhead_a3/README.md`：
   自身折叠类否决已经在脱垛计划返回后 0.2–1.1 s 内由 5f 终点预检或流水线审计否掉。
3. **§2.4 第 4 条成立。** 失败箱的时间主要花在把搜索面走完：06e49d08 第 2 箱释放区 291 个点 × 6 次、另一面正吸 36.9 s。
4. **§2.4 第 1 条是结构事实**（继承库只给种子和排序），这里不另测；量化放在 B6a。
5. **§2.4 第 5 条离线复现见下文"只记录审计与预规划的争用"。**
6. **另外发现一个已有的并发竞争（不是本任务引入的，现场 dev24 也有）**，见下文"顺带发现的竞争"。

据此调整后面的顺序：A1 照做，但预期收益按实测的固定开销占比估计；A2 提前到和 A1 一起测；A3 只做诊断，不实现
`detach_self_precheck`；A4 看争用测量的结果再定。

## 测量环境

- 机器：12th Gen Intel Core i5-12500H（4P + 8E，16 线程），内核 6.8.0-149-generic `PREEMPT_DYNAMIC`，Ubuntu 22.04。
- 原生：`install/moveit-dev25` = dev24 源码 + 本步骤的计时段（只加计时，不改判定），colcon 构建，`--install-base`。
- 配置：合并主干的 Gemini 现场配置 `single_carton.field_obsR_20261218_merged_gemini335l.calib-20261216-144109-5bf5f7.json`
  （原样）；确定性核对用它加 `deterministic_search TEST_ONLY_ATTEMPT_COUNTS` 的孪生配置（`make_variant.py`）。
- 帧集：合并主干的 10 帧 + 3 个失败任务 5f4f17a7 / 7b4c0b09 / 420b3d54，共 13 帧；`tools/batch_feasibility.py --max-cartons 3`，
  `ECO65_TIMING=1`，`ROS_DOMAIN_ID=61`，场景先用 `--scene-only` 重建一次，各轮共用（`run_replays.sh`）。
- 轮次（`run_baseline.sh`）：`base-det` 确定性一轮；`base-n1` 正常模式正序；`base-n2` 正常模式倒序。每帧开始和结束时记录
  `/proc/loadavg`（`queue.log`），负载来自重放自己的 14 个原生进程，机器上没有别的重任务；现场界面没有运行。

## 工具

- `tools/planning_breakdown.py`（只读，新）：一箱的环节表、每候选/每段/每回退分支的请求数、每类请求的
  `elapsed_s` / `request_wall_s` / `transport_and_worker_s` 和原生工作区字段、原生计时段合计、墙钟占比、写盘字节数。
  墙钟占比的算法：规划窗口内每一时刻平均分给当时在飞的原生请求，各请求再按自己的"固定 / 碰撞 / 求解"比例拆；没有请求在飞的时刻
  记为 Python 调度。**2026-12-18 修正**：同一候选的第二个 IK 分支（alt1）会用同名文件覆盖 alt0 的请求记录，修正前这些 alt0 请求
  对不上记录，时间被算成了 Python 调度（06e49d08 第 2 箱报 41 s，实际没有请求在飞的时间只有 11 s）。现在没有记录的请求直接用
  计时事件里的原生计时补上；下表都是修正后的数字。
- `aggregate.py`：对一组标签跑上面的工具，按正吸 / 顶吸 / 失败分组给 p50 / p95，并保存每类请求的 `request_wall_s` 列表。
- `field_rounds.py`：现场口径，`round_observed` → `round_plan_ready`；批内预规划用 `batch_preplan_finished.preplan_s`。
  **修正**：`plan_source` 为 `BATCH_PREPLAN*` 的轮次是提升已有的预规划，本轮没有规划（0.0 s），不计入批首各组。
- `compare_plans.py`（计划级等价）、`compare_timing.py`（开关前后计时对照，按请求类别给分布）。
- 原生计时段（dev25）：请求解析与拷贝、场景句柄展开、场景 diff / ACM / 附着、`allowed_pairs` 推导、`SingleCartonContact` 构造、
  `Clearance` 构造与 `ClearanceWorkspace`（逐对过滤、物体、层次树、`prepareTwoLevel`、`prepareAdaptive`）、MoveIt legacy
  `checkCollision`、路径检查、Pilz / OMPL 求解、轨迹转换、回复。只计时。

<!-- TABLES -->
### 离线基线：按组

| 轮 | 组 | n | p50 s | p95 s | 最大 s | 固定 | 碰撞 | 求解 | 传输 | Python |
|---|---|---|---|---|---|---|---|---|---|---|
| base-n1 | FRONT | 3 | 8.0 | 8.7 | 8.8 | 36 % | 28 % | 2 % | 13 % | 22 % |
| base-n1 | TOP | 12 | 11.7 | 35.2 | 55.7 | 37 % | 27 % | 2 % | 18 % | 17 % |
| base-n1 | FAILED | 2 | 75.2 | 125.0 | 130.5 | 43 % | 24 % | 15 % | 9 % | 9 % |
| base-n2 | FRONT | 3 | 8.0 | 8.8 | 8.9 | 36 % | 29 % | 2 % | 13 % | 22 % |
| base-n2 | TOP | 9 | 14.8 | 39.6 | 54.5 | 38 % | 27 % | 2 % | 18 % | 16 % |
| base-n2 | FAILED | 2 | 73.8 | 122.1 | 127.5 | 43 % | 24 % | 15 % | 9 % | 10 % |
| ALL | FRONT | 6 | 8.0 | 8.8 | 8.9 | 36 % | 29 % | 2 % | 13 % | 22 % |
| ALL | TOP | 21 | 12.0 | 54.5 | 55.7 | 37 % | 27 % | 2 % | 18 % | 16 % |
| ALL | FAILED | 4 | 73.8 | 130.1 | 130.5 | 43 % | 24 % | 15 % | 9 % | 10 % |

"固定"= 请求入口的拷贝、场景 diff / ACM / 附着、许可推导、Clearance 与工作区构造、轨迹转换、回复；"碰撞"= 状态与路径的碰撞检查（含 legacy）；"求解"= Pilz / OMPL / IK；"传输"= 请求在 Python 与 worker 之间的往返和排队；"Python"= 没有原生请求在飞的时间。

### 离线基线：每箱

| 轮 | 帧 | 箱 | 组 | 结果 | 用时 s | 准备 | 候选生成 | 预检 | 候选链 | 就绪登记 | 固定 | 碰撞 | 求解 | 传输 | Python | 请求数 | 写盘 MB |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base-n1 | 06e49d08 | 1 | TOP | PLAN_READY | 18.4 | 0.9 | 1.6 | 2.9 | 12.6 | 0.3 | 7.9 | 5.4 | 0.3 | 1.3 | 2.9 | 246 | 31.8 |
| base-n2 | 06e49d08 | 1 | TOP | PLAN_READY | 17.2 | 0.9 | 1.4 | 2.5 | 12.1 | 0.3 | 7.5 | 4.9 | 0.3 | 1.2 | 2.8 | 246 | 31.8 |
| base-n1 | 06e49d08 | 2 | FAILED | NO_PLAN | 130.5 | 0.8 | 2.1 | 42.0 | 85.5 | 0.0 | 61.9 | 34.2 | 11.0 | 11.4 | 11.1 | 701 | 117.7 |
| base-n2 | 06e49d08 | 2 | FAILED | NO_PLAN | 127.5 | 0.9 | 2.0 | 41.1 | 83.5 | 0.0 | 60.1 | 33.1 | 11.1 | 10.9 | 11.3 | 702 | 121.4 |
| base-n1 | 1d1bddc7 | 1 | TOP | PLAN_READY | 11.5 | 0.7 | 1.4 | 5.1 | 4.1 | 0.2 | 4.5 | 2.7 | 0.4 | 0.9 | 2.5 | 251 | 27.2 |
| base-n2 | 1d1bddc7 | 1 | TOP | PLAN_READY | 11.8 | 0.7 | 1.4 | 5.2 | 4.2 | 0.2 | 4.6 | 2.8 | 0.5 | 1.0 | 2.5 | 252 | 27.2 |
| base-n1 | 420b3d54 | 1 | TOP | PLAN_READY | 11.3 | 0.7 | 1.5 | 4.8 | 4.2 | 0.2 | 4.4 | 2.7 | 0.5 | 0.9 | 2.4 | 234 | 26.8 |
| base-n2 | 420b3d54 | 1 | TOP | PLAN_READY | 11.2 | 0.7 | 1.4 | 4.8 | 4.1 | 0.2 | 4.2 | 2.6 | 0.5 | 1.0 | 2.3 | 224 | 26.4 |
| base-n1 | 470c5790 | 1 | TOP | PLAN_READY | 14.3 | 1.0 | 2.0 | 2.6 | 8.4 | 0.3 | 5.4 | 3.2 | 0.2 | 1.4 | 3.6 | 165 | 30.6 |
| base-n2 | 470c5790 | 1 | TOP | PLAN_READY | 14.8 | 1.0 | 2.0 | 2.8 | 8.6 | 0.3 | 5.6 | 3.2 | 0.2 | 1.5 | 3.7 | 165 | 30.6 |
| base-n1 | 5f4f17a7 | 1 | TOP | PLAN_READY | 8.3 | 0.4 | 1.2 | 3.0 | 3.4 | 0.2 | 2.6 | 2.6 | 0.3 | 0.7 | 2.0 | 230 | 25.5 |
| base-n1 | 5f4f17a7 | 2 | TOP | PLAN_READY | 10.1 | 0.6 | 1.2 | 3.1 | 5.0 | 0.3 | 2.7 | 2.4 | 0.1 | 1.9 | 2.7 | 207 | 38.7 |
| base-n1 | 5f4f17a7 | 3 | TOP | PLAN_READY | 7.4 | 0.4 | 1.3 | 2.5 | 3.0 | 0.3 | 2.0 | 1.0 | 0.5 | 1.6 | 2.1 | 162 | 32.6 |
| base-n1 | 6264ddda | 1 | FRONT | PLAN_READY | 8.8 | 1.2 | 0.6 | 1.0 | 5.6 | 0.3 | 2.8 | 3.1 | 0.1 | 0.9 | 1.9 | 71 | 20.6 |
| base-n2 | 6264ddda | 1 | FRONT | PLAN_READY | 8.9 | 1.1 | 0.7 | 1.1 | 5.8 | 0.3 | 2.7 | 3.1 | 0.1 | 1.0 | 1.9 | 71 | 20.6 |
| base-n1 | 6264ddda | 2 | FAILED | NO_PLAN | 19.9 | 0.9 | 2.0 | 2.2 | 14.9 | 0.0 | 2.6 | 1.5 | 11.0 | 1.7 | 2.9 | 112 | 21.2 |
| base-n2 | 6264ddda | 2 | FAILED | NO_PLAN | 20.1 | 1.0 | 2.0 | 2.1 | 15.1 | 0.0 | 2.6 | 1.5 | 11.0 | 1.9 | 2.9 | 112 | 21.2 |
| base-n1 | 7b4c0b09 | 1 | TOP | PLAN_READY | 11.1 | 0.8 | 1.3 | 4.1 | 4.8 | 0.2 | 4.4 | 2.8 | 0.3 | 1.1 | 2.2 | 188 | 27.2 |
| base-n2 | 7b4c0b09 | 1 | TOP | PLAN_READY | 11.8 | 0.8 | 1.3 | 4.7 | 4.8 | 0.2 | 4.5 | 3.2 | 0.3 | 1.0 | 2.5 | 207 | 28.0 |
| base-n1 | a3d790dc | 1 | TOP | PLAN_READY | 16.9 | 1.0 | 1.4 | 4.1 | 10.1 | 0.2 | 6.6 | 5.8 | 0.2 | 1.2 | 2.7 | 255 | 32.4 |
| base-n2 | a3d790dc | 1 | TOP | PLAN_READY | 16.6 | 1.0 | 1.3 | 3.9 | 10.1 | 0.2 | 6.6 | 5.6 | 0.2 | 1.1 | 2.7 | 270 | 32.8 |
| base-n1 | a3d790dc | 2 | TOP | PLAN_READY | 55.7 | 0.9 | 1.6 | 42.3 | 10.7 | 0.3 | 18.1 | 12.5 | 0.6 | 20.0 | 3.3 | 520 | 147.4 |
| base-n2 | a3d790dc | 2 | TOP | PLAN_READY | 54.5 | 0.9 | 1.5 | 41.2 | 10.6 | 0.3 | 17.8 | 12.4 | 0.6 | 19.2 | 3.2 | 510 | 144.3 |
| base-n1 | aa9afe8c | 1 | FRONT | PLAN_READY | 8.0 | 0.6 | 0.4 | 0.8 | 5.9 | 0.2 | 3.0 | 1.6 | 0.3 | 1.2 | 1.9 | 78 | 23.6 |
| base-n2 | aa9afe8c | 1 | FRONT | PLAN_READY | 8.0 | 0.6 | 0.5 | 0.8 | 5.8 | 0.3 | 3.0 | 1.7 | 0.2 | 1.1 | 1.9 | 78 | 23.6 |
| base-n1 | b94860c7 | 1 | FRONT | PLAN_READY | 7.8 | 0.8 | 0.7 | 1.1 | 4.9 | 0.2 | 2.9 | 2.2 | 0.1 | 1.0 | 1.5 | 61 | 19.8 |
| base-n2 | b94860c7 | 1 | FRONT | PLAN_READY | 7.8 | 0.8 | 0.7 | 1.1 | 4.9 | 0.3 | 3.0 | 2.2 | 0.1 | 1.0 | 1.5 | 61 | 19.8 |
| base-n1 | cf821db5 | 1 | TOP | PLAN_READY | 18.0 | 1.0 | 2.0 | 5.8 | 8.9 | 0.2 | 6.3 | 5.9 | 0.3 | 1.5 | 3.3 | 230 | 33.6 |
| base-n2 | cf821db5 | 1 | TOP | PLAN_READY | 17.0 | 1.0 | 2.0 | 4.9 | 8.9 | 0.3 | 6.0 | 5.6 | 0.2 | 1.4 | 3.4 | 212 | 33.0 |
| base-n1 | d480b523 | 1 | TOP | PLAN_READY | 12.0 | 0.8 | 1.3 | 4.8 | 4.9 | 0.2 | 4.6 | 3.3 | 0.3 | 1.0 | 2.3 | 233 | 29.0 |
| base-n2 | d480b523 | 1 | TOP | PLAN_READY | 12.0 | 0.7 | 1.3 | 4.8 | 5.0 | 0.2 | 4.7 | 3.3 | 0.3 | 1.0 | 2.4 | 235 | 29.1 |

### 请求类别（每轮平均）

| 类别 | 次数 | elapsed 合计 s | request_wall 合计 s | 固定+传输 s | 碰撞 s | 求解 s | 固定/碰撞 |
|---|---|---|---|---|---|---|---|
| screen.approach_via | 381 | 243.6 | 158.5 | 137.5 | 106.1 | 0.0 | 1.3 |
| chain.release_region | 574 | 184.7 | 168.5 | 158.8 | 19.0 | 2.3 | 8.4 |
| screen.approach_line | 153 | 151.9 | 110.8 | 54.3 | 97.6 | 0.0 | 0.6 |
| chain.detach [sent audit] | 177 | 99.4 | 76.6 | 47.4 | 52.0 | 0.0 | 0.9 |
| screen.approach_endpoint | 202 | 83.6 | 56.0 | 78.3 | 5.3 | 0.0 | 14.7 |
| chain.detach_transfer [sent audit] | 98 | 83.2 | 67.6 | 31.5 | 51.7 | 0.0 | 0.6 |
| screen.contact_endpoint | 174 | 68.8 | 45.5 | 63.8 | 5.0 | 0.0 | 12.8 |
| screen.detach_endpoint | 160 | 67.1 | 44.9 | 62.3 | 4.8 | 0.0 | 13.1 |
| chain.approach [sent audit] | 86 | 46.5 | 29.2 | 33.0 | 13.6 | 0.0 | 2.4 |
| screen.approach_endpoint_ik | 605 | 44.6 | 10.5 | 8.4 | 0.0 | 9.1 |  |
| prep.scene | 234 | 44.5 | 10.3 | 44.5 | 0.0 | 0.0 |  |
| chain.detach | 126 | 35.0 | 46.7 | 19.2 | 1.5 | 19.0 | 13.1 |
| chain.approach | 66 | 27.6 | 40.2 | 12.6 | 5.4 | 22.1 | 2.3 |
| chain.return_empty [sent audit] | 42 | 21.8 | 12.2 | 18.5 | 3.3 | 0.0 | 5.6 |
| chain.contact [sent audit] | 38 | 16.6 | 12.5 | 9.4 | 7.2 | 0.0 | 1.3 |
| chain.return_empty | 27 | 7.0 | 11.9 | 8.0 | 0.5 | 0.9 | 16.0 |
| chain.contact | 46 | 6.5 | 10.2 | 6.4 | 0.4 | 1.0 | 15.5 |
| screen.contact_endpoint_ik | 348 | 4.8 | 0.1 | 1.2 | 0.0 | 0.0 |  |
| prep.layout | 16 | 3.0 | 2.6 | 2.7 | 0.2 | 0.0 | 11.7 |
| chain.detach_transfer | 14 | 2.3 | 1.9 | 1.5 | 0.8 | 0.0 | 2.0 |
| prep.release | 70 | 1.7 | 0.7 | 0.1 | 0.0 | 0.7 |  |
| other | 10 | 0.0 | 5.2 | 0.5 | 0.0 | 0.8 | 18.0 |
| 合计 | 3644 | 1244.3 | | 800.0 | 374.3 | 55.8 | 2.1 |

### 原生计时段合计（基线 dev25，嵌套段与上层段重叠，不能相加）

| 原生计时段 | 合计 s（每轮） |
|---|---|
| `validate.check_path` | 329.6 |
| `clearance.construct_and_workspace` | 199.2 |
| `clearance.workspace_allocation` | 118.3 |
| `scene.diff_acm_attachment` | 75.8 |
| `workspace.pair_filter` | 67.7 |
| `allowed_pairs.derive` | 46.5 |
| `clearance.single_carton_contact_construct` | 37.9 |
| `validate.legacy_collision` | 37.5 |
| `workspace.hierarchy` | 34.2 |
| `plan.solve_pilz` | 18.2 |
| `plan.solution_to_points` | 13.6 |
| `ik` | 12.1 |
| `plan.solve_ompl` | 10.5 |
| `workspace.two_level_prepare` | 7.9 |
| `world.import_new_scene` | 5.5 |
| `workspace.bodies` | 5.2 |
| `validate.endpoint_state` | 4.3 |
| `clearance.single_carton_contact` | 2.4 |
| `plan.start_legacy_collision` | 2.3 |
| `dispatch.scene_handle_expand` | 2.2 |
| `dispatch.request_copy` | 0.9 |
| `workspace.adaptive_prepare` | 0.8 |
| `dispatch.geometry_ref_expand` | 0.8 |
| `workspace.robot_fcl_objects` | 0.5 |
| `plan.start_goal_checks` | 0.4 |
| `world.compare_same_fingerprint` | 0.3 |
| `validate.reply_evidence` | 0.1 |

### 原生细分计时段（off-n1：带 `sub.*` 细分段的构建、模板关）

| 原生计时段 | 合计 s（每轮） |
|---|---|
| `validate.check_path` | 310.2 |
| `clearance.construct_and_workspace` | 184.5 |
| `clearance.workspace_allocation` | 115.4 |
| `scene.diff_acm_attachment` | 69.7 |
| `workspace.pair_filter` | 67.0 |
| `validate.legacy_collision` | 37.4 |
| `allowed_pairs.derive` | 36.9 |
| `sub.contact.neighbor_lip` | 35.5 |
| `workspace.hierarchy` | 35.2 |
| `sub.scene.mast_absent_fixed` | 29.5 |
| `clearance.single_carton_contact_construct` | 28.7 |
| `sub.clearance.member_init` | 28.1 |
| `sub.scene.decouple` | 25.4 |
| `sub.contact.final` | 14.6 |
| `sub.scene.acm_allowed_pairs` | 11.4 |
| `ik` | 11.4 |
| `plan.solution_to_points` | 10.7 |
| `plan.solve_ompl` | 10.5 |
| `workspace.two_level_prepare` | 7.1 |
| `plan.solve_pilz` | 6.9 |
| `world.import_new_scene` | 5.5 |
| `validate.endpoint_state` | 4.0 |
| `sub.scene.diff` | 3.3 |
| `sub.contact.layout_lip` | 3.3 |
| `workspace.bodies` | 3.1 |
| `clearance.single_carton_contact` | 2.2 |
| `sub.contact.spec_copy` | 2.1 |
| `dispatch.scene_handle_expand` | 1.9 |
| `plan.start_legacy_collision` | 1.7 |
| `sub.contact.cups_contours` | 1.6 |
| `workspace.adaptive_prepare` | 0.7 |
| `dispatch.geometry_ref_expand` | 0.7 |
| `dispatch.request_copy` | 0.7 |
| `workspace.robot_fcl_objects` | 0.5 |
| `sub.contact.payload_record_only_lists` | 0.4 |
| `sub.contact.target_world_lookup` | 0.3 |
| `plan.start_goal_checks` | 0.3 |
| `world.compare_same_fingerprint` | 0.2 |
| `validate.reply_evidence` | 0.1 |
| `sub.scene.attach` | 0.1 |
| `sub.clearance.policy_checks` | 0.1 |
| `sub.contact.loaded_supports` | 0.1 |
| `sub.contact.face_checks` | 0.1 |
| `sub.scene.set_state` | 0.1 |
<!-- /TABLES -->

### 原生剖析要点（第 0 步第 2 条）

- 每个请求的固定开销里，最大的是 `ClearanceWorkspace` 的构造（`clearance.workspace_allocation`）：逐对过滤 `workspace.pair_filter` 和
  层次树 `workspace.hierarchy` 两项占了它的大半。这正是 A1 要按场景句柄复用的部分。
- 其次是任务场景本身：`scene.diff_acm_attachment` 里，mast / 缺件 / 固定安装的 ACM 条目（`sub.scene.mast_absent_fixed`）和
  `decoupleParent`（`sub.scene.decouple`）各占约 25–30 s；`Clearance` 构造时拷贝 ACM（`sub.clearance.member_init`）约 28 s；
  `allowed_pairs.derive` 约 37 s。
- `SingleCartonContact` 构造里最贵的是逐个按 id 在整个世界（约 1000 个物体）里找物体（`sub.contact.neighbor_lip`、`final`）；
  这些 lap 也计入了审计等别处构造的 `SingleCartonContact`，所以合计可以大于 `clearance.single_carton_contact_construct`。
- 真正的碰撞检查（`validate.check_path`、`validate.legacy_collision`、`validate.endpoint_state`）合计约 350 s / 轮，
  Pilz / OMPL / IK 求解约 30 s / 轮。

## 没跑、没验证的

- 现场口径只能用现场记录里已有的事件，现场没有原生计时段，所以现场轮次没有环节拆分。
- 第 0 步第 4 条的离线复现只在 6264ddda 一帧上做（任务文件指定）；GIL 占用用"1 ms 睡眠线程的迟到"间接测，不是直接读 GIL。
- 物理验收 NOT_RUN。
