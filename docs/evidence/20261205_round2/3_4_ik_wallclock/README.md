# 3.4 原生逆解的墙钟预算（2026-12-05，只出报告 + 测试用确定性模式）

## 1. 逆解链路上所有用墙钟的地方

| 位置 | 墙钟用法 | 会不会改变逆解结果 |
|---|---|---|
| MoveIt 2.5.10 KDL `getPositionIK`（`ros-humble-moveit-kinematics 2.5.10`，`worker.cpp` `op=="ik"` 调用） | 内部以 **timeout 0** 调 `searchPositionIK`：do–while 只做一次尝试，迭代上限 `max_solver_iterations`（500）；循环条件 `timedOut(start, 0)` 用 ROS 系统时钟 | 不会：单次尝试、按迭代计数。理论例外：求解中系统时钟往回跳，循环会多做随机重启 |
| `kinematics_solver_timeout: 0.1`（`moveit2_backend.py:500`） | KDL 的缺省超时 | 不参与：`getPositionIK` 不用它（只有 `searchPositionIK(timeout)` 才用） |
| `worker.cpp` `sc_ik_batch`：每个种子前 `native_deadline->expired()` | 统一截止时间（steady clock） | 只在截止时间到了才截断，回复 `NATIVE_ABSOLUTE_DEADLINE_EXPIRED`，Python 报预算耗尽，不会给出"另一个解" |
| `planner.endpoint_ik`：`deadline_fields` / `bounded_request` | 请求预算与 IPC 等待由统一截止时间推出 | 同上：只会变成预算耗尽 |
| `CancellableWorkerClient.request` 超时（120 s 或剩余预算 + 宽限） | IPC 超时后发取消 | 只会失败，不会换解 |
| `worker.cpp` `ik_batch`（静态先验模式）按 `allowed_planning_time_s` 截断 | 墙钟预算 | 单箱流程不用 |

**结论：** 原生逆解本身没有按墙钟计的预算会改变解；上一轮"同请求同种子两遍不同解（释放点逆解回复数 68 对 69）"
出现在 5c 投机多目标那一遍（`2afa5cc`），`043688e` 重跑后没再出现，回复数不同说明种子集合或调用次数不同，更像投机
副本之间的共享状态，而不是 KDL 的超时。没有在本轮复现，原因未定，记为问题。

规划里真正按墙钟截断、会改变结果的地方（不在逆解里）：

| 位置 | 用法 |
|---|---|
| OMPL 求解 `motion->setTimeout(allowed_planning_time_s)`（`worker.cpp:1885`，预算 `native_ompl_budget_s` 5 s） | 时间到仍无解则失败 |
| MoveIt OMPL 求解后的路径简化 | 用剩余时间做 shortcut，负载不同则路径不同 |
| 统一截止时间 `planning_deadline_s`（现场 90 s）、`NativeDeadline`（审计循环 `worker.cpp:1170/2062`） | 到时报预算耗尽 |
| 流水审计的提前拒档（`pipeline.audit_rejection`，"已经失败才拒，从不等待"） | 拒档发生在释放网格筛到第几批取决于审计何时完成——**释放点筛查次数（逆解回复数）随负载变化**，选中的计划不变 |
| 车道等待、快速档时间盒（现场变体关） | 截止时间/时间盒 |

0a kernels3 的 25 条里没有任何 OMPL 请求。

## 2. 只供测试的确定性模式

`deterministic_search: {mode: TEST_ONLY_ATTEMPT_COUNTS, basis}`（缺省关；配置校验拒绝出现在现场变体里）：

- 不设统一规划截止时间（`lifecycle.run_task` 与 `_plan_cycle` 入口都去掉 deadline）；
- 流水审计的提前拒档改为**等该段审计结束**再判（拒档点在顺序中固定）；
- 逆解不变（已是按尝试次数：每种子 1 次、500 次迭代）；任务书说的"次数取 0a 实测中位"对逆解没有可调的墙钟预算；
- OMPL 请求在记录里标注 `OMPL_SOLVE_AND_SIMPLIFICATION_ARE_WALL_CLOCK_BOUNDED_NOT_DETERMINISTIC`（0a 未用到；
  第 4 节若要逐位比较带 OMPL 的计划，需要 worker 支持按迭代终止和固定次数的简化，改原生代码，进 `install/moveit-dev15`）。

单测：设置校验、现场变体拒收、已过期的截止时间在确定性模式下不再生效。

## 3. 确定性模式下 0a 25 条

待跑（第二条队列 `scripts/queue_round2b.sh`，在第一条队列结束后）：确定性模式连跑两遍逐条比较（应完全相同），
再与生产模式比较规划时长、成功率和计划差异。生产语义改不改，等用户看报告再定。
