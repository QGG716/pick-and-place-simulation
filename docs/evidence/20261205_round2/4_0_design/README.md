# 第 4 节第 0 步：C++ 进程内候选循环——清单与设计（2026-12-05，先交，不等批准）

数据：0a kernels3（e7a7e38，25 条，`inventory-0a-kernels3.json`，`scripts/inventory_4_0.py`）；释放网格尾部见 `../3_3_tails`。
循环结构按新现场变体：观测位与释放位分离、脱垛与转运合成一段（`detach_transfer`）、5f 开、批内全链。

## 1. 清单：从接触候选生成到 PLAN_READY

"请求次数"是每条记录的原生请求数（中位 / 最大）；"请求耗时"是这些请求 `elapsed_s` 之和的中位（多进程并行，非墙钟）；
"span"是计时中位（各线程之和）。C++ 现状：W = worker 已有的单个请求（`ik`/`sc_ik_batch`/`validate`/`plan`）；
K = `libm710_kernels`（payload 布局余隙、TOPP、前向姿态）；P = `libm710_prepare`；C = `sc_composite`（只覆盖四段流程）；
Py = 只有 Python。

| # | 环节 | Python 函数 | 原生请求（次数中位/最大，耗时） | span 中位 | C++ 现状 |
|---|---|---|---|---|---|
| 0 | 搜索前：场景登记、布局起点检查、任务服务 | `_plan_cycle` 前段、`check_layout_start`、`start_task_services` | 布局起点 1/1（0.10 s）；场景上传按 worker 一次 | 0.497 s（其中原生 0.135） | W；其余 Py |
| 1 | 目标世界（邻箱、共用下层、重叠体）+ 载荷静置检查 | `target_world`、`payload_rest_check` | — | 0.036 s | Py |
| 2 | 接触候选生成（含 GEOMETRIC 探测网格） | `geometry.contact_candidates`、`candidate_strategy` | — | 0.221 s | Py（C 里有四段流程的版本） |
| 3 | 端点筛查：端点逆解、端点状态、接近直线 | `screen_candidate`、`endpoint_precheck`、`endpoint_ik`、`approach_line_check` | 端点逆解 4/7 次（种子 206/276）0.08 s；端点状态 1/2 0.10 s；接近直线 1/3 0.15 s | 0.580 s | W；分支排序、腕部规则、逆解分支回退 Py |
| 4a | 接近段 Pilz PTP（OMPL 回退） | `plan_segment` | 段规划合计 4/8 次 1.14 s | — | W；OMPL 回退 W（0a 中 0 次） |
| 4b | 接触 LIN、脱垛 LIN（速度阶梯） | `plan_segment`、`retime_line` | 同上 | `plan.lin_retime` 0.223 s | W + K（TOPP）；LIN 重定时其余 Py |
| 4c | 5f 脱垛终点预检 | `detach_end_check` | 1/2 次 0.13 s | 0.157 s | W；编排 Py |
| 4d | 释放网格筛查：逆解、带载终点、带载直线、回程直线 | `region_transfer.screen`、`region_release_option` | 逆解 4/25（种子 28/150）0.07 s；带载终点 4/25 0.54 s；带载直线 4/24 1.20 s；回程直线 1/2 0.15 s | 2.181 s（尾部 10.6 s） | W；J1 方向、前向姿态（K）、布局余隙（K）、释放后场景 Py |
| 4e | 合成段：转弯筛查、TOPP 与重定时（loaded_merge） | `plan_detach_transfer` | 转弯 1/1 0.10 s | 0.119 + 0.105 s | K（TOPP 核心）；其余 Py |
| 4f | 空载返回 Pilz | `plan_empty_return` | 含在 4a | — | W |
| 4g | 发送网格准备 | `prepare_send` | — | `plan.prepare_send_search` 0.252 s | P |
| 5 | 发送轨迹审计（流水，分块） | `sent_check_chunks`、`pipeline` | 审计块 27/61 次，合计 13.6 s（12 个 worker 并行；主线程等待 `pipeline.wait_audits` 0.534 s） | — | W（每块一个请求） |
| 6 | 持力后检 | `holding_postcheck` | — | 含在 verify | Py |
| 7 | 终审：腕部、J1、注册许可、计划记录、证据落盘 | `_plan_cycle` 后段、`authority.register`、`plan_record.write` | — | 注册 0.141 s，计划记录 0.440 s，`cycle_ready` 0.577 s（3.1 已修到约 0.03） | Py |
| — | PLAN_READY 后：只记录审计 | `start_record_audits` | 58/59 次，17.5 s（2.4 起可放独立进程） | — | W |

每条记录的原生请求（不含 PLAN_READY 后）中位约 50 个、每个约 2.4 ms 的 Python/IPC 固定开销，审计块与逐点筛查最多。
任务书列出的"只有 Python 或 C++ 不全"各项都在上表：GEOMETRIC 探测网格（2）、持力后检（6）、J1 方向规则（4d/7）、
腕部规则（3/7）、释放后场景（4d）、逆解分支回退（3）、合成段 TOPP 与重定时（4e，只有核心在 K）、5f 预检编排（4c）、
`sc_composite` 只覆盖四段流程。

## 2. 设计

**在哪里跑。** 在常驻 worker 进程里，分两步：

1. 第 1 步：每个 worker 跑一整条车道（一个请求 = 一个候选在一条车道上的全部规划、筛查与审计）。每个 worker 已经各有一份
   规划场景、Pilz、KDL 和碰撞检测实例，单线程，不引入线程安全问题；Python 每条车道只发一个请求。进程数沿用现状（主进程 +
   12 个检查进程，`execution_cpus` 给发送线程留的核不变）。
2. 第 2 步：一个目标一个请求，在一个 worker 进程里用 N 个线程跑全部车道与审计。

**MoveIt 组件的线程安全（第 2 步）。** 每线程：规划场景用同一父场景的 `diff()` 只读副本（父场景在请求开始时冻结，任务内
不再修改）；Pilz 每线程一个 `PlanningContext`；KDL 插件不是线程安全的，每线程一个求解器实例（每线程各自 `RobotModelLoader`
或复制插件实例）；FCL 碰撞/距离查询在各自的场景副本上是只读的，`CollisionRequest/Result` 每次查询各自一份；`Clearance`
策略对象只读共享。共享可变状态只有结果队列和截止时间原子量。

**OMPL 随机状态可复现。** `ompl::RNG` 的全局种子每进程只能设一次，线程间取用顺序会让结果依赖调度。方案：进程内线程只跑
Pilz；OMPL 回退（0a 中 0 次）交给一个空闲的常驻进程，用现有的每任务 `sc_task_reset` 固定种子。

**截止时间和取消。** 一个任务一个 `NativeDeadline`，所有线程共享；在每个状态/边的碰撞循环（审计已有）、每个种子之间、
每个候选与释放点之间检查。取消沿用按请求号的带外取消，到达后整个目标请求的所有线程在下一个检查点停下——比现在"原生
请求不能中途取消、只能等当前请求返回"细得多；取消后的请求返回已完成部分的证据，状态为预算耗尽/取消，从不算不可行。

**证据回传。** Python 仍负责落盘、摘要、许可登记。进程内循环为每个内部步骤生成与现在同名、同内容的"请求 + 回复"条目
（请求在内部执行前追加到 worker 的 append-only 日志，超时或崩溃也留下），随回复一起返回；Python 按原文件名写出，所以
记录树与现在逐文件相同（另加一个 `native-candidate-loop.json` 说明这些条目来自进程内）。计划包（`prepared`、`evidence`）
由 Python 用同样的代码组装、注册、摘要。

**审计与规划重叠。** 可以：段一旦准备好就在另一线程审计（与现在的流水审计相同），验收仍严格按优先级顺序，审计失败的
处理（下一个脱垛档/下一个释放点）不变。

**等价核对。** 按 4.1：确定性模式（3.4）下逐条比较选中目标、候选序号、段结构、释放点、失败原因标签；发送点 |dq| ≤ 1e-12 rad，
段时长差 ≤ 1e-9 s，审计结论逐项相同；生产模式另跑一遍只比判定。`ECO65_VERIFY_CANDIDATE_LOOP=1` 两边都跑。

## 3. 预计

| 部分 | 现在（中位） | 第 1 步后 | 第 2 步后 |
|---|---|---|---|
| 搜索前 | 0.50 s | 0.40 s（3.1 打点后再削） | 0.35 s |
| 候选搜索（车道 + 逐点筛查 + 等审计） | 4.85 s | 3.2–3.5 s（去掉约 50 次请求 × 2.4 ms 的固定开销、准备/重定时进进程） | 1.8–2.2 s（车道并行 + 审计重叠在同一进程） |
| 注册、计划记录、落盘、就绪摘要 | 0.14 + 0.44 + 0.58 | 0.14 + 0.44 + 0.03（3.1） | 同左 |
| **合计** | **6.62 s** | **约 4.3–4.6 s** | **约 2.9–3.3 s** |

到不了 2.4 s 的部分约 0.5–0.9 s：计划记录落盘 0.44 s（"PLAN_READY 前证据先落盘"规则，见 3.1 的问题）、搜索前的固定部分、
以及尾部记录（释放网格逐点筛查，3.3：脱垛拉出不够远的档在整张网格上试完）。11-23 报告的 B 项"规划内判据并入审计"
属于改判据，只列为选项，不做。本设计没有必须改判据才能做的部分。

## 4. 下一步（第 1 步，直接开始）

1. worker 新请求 `sc_candidate_lane`（开关 `candidate_loop_implementation: NATIVE_IN_PROCESS`，缺省 PYTHON），先覆盖：
   端点筛查结果 → 接近/接触/脱垛档规划与准备 → 5f → 释放网格逐点筛查 → 合成段（TOPP 用 K 的同一头文件）→ 空载返回，
   审计仍走现有分块请求（第 2 步再并入）。
2. 补齐 C++：J1 方向、腕部规则、逆解分支回退、释放后场景、合成段重定时；每项先对 Python 参考做逐位/到舍入核对。
3. 只编进 `install/moveit-dev15`；每个原生提交前跑 `m710_clearance_test` optimized/reference 与 `check_eco65_single_carton_native.py`。
