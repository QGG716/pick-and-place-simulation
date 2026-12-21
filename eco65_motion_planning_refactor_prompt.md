# 任务：ECO65 运动规划架构专项重构（会话化原生规划）

## 目标和口径

分支 `feat/v0.6-eco65-ubuntu-real-integration`，HEAD `8be19a6c`。最近几轮做了候选生成、抓取姿态筛选、升降准备、审计复用和滚动规划，运动规划总耗时却基本没动：第六轮 20 个成功目标的"运动规划"合计，r5 / r6-fast / r6-strict / r6 分别是 135.7 / 134.4 / 139.0 / 136.6 s（`docs/evidence/20261220_layered_r6/report.md`"原帧独立规划"表）。

本任务不再收窄搜索宽度，只改运动规划本身的执行架构：在判定不变的前提下，降低一个候选"完整规划 + 审计"的墙钟时间。

主口径沿用第六轮：`motion_plan`（运动规划墙钟）和 `full_plan`（含准备），22 个目标，另报失败目标。达不到时按环节如实报告差多少，不靠削弱或跳过任何检查达标。

## 为什么之前的优化没有让总耗时下降（来自已提交证据）

数据来自 `docs/evidence/20261220_layered_r6/profile.json`（插桩轮，20 个成功目标）和 `timing.json`（r6 第 1 轮，8 个重点目标）。各项是所有 worker 的时间之和，不是关键路径墙钟。

1. **搜索宽度已经收到底了。** 8 个重点目标里有 7 个只做了一次完整规划，其余候选都是延后后不再需要（`DEFERRED_NOT_NEEDED`）。只有 ff7f0319-0 的首个候选完整规划后失败、再规划第二个。所以候选、姿态、释放点再怎么少，剩下的也是"一个候选的整条链"。第三轮已经记过："姿态少了，完整规划不一定更快"。
2. **墙钟去向**（20 个目标，插桩，合计 145.8 s，平均 7.29 s）：

   | 环节 | 合计 | 占比 |
   |---|---:|---:|
   | 主线程等车道规划完一个候选（`main.wait_planned_candidate`） | 89.5 s | 61 % |
   | 预检 | 18.5 s | 13 % |
   | 等审计 | 11.8 s | 8 % |
   | 其余（候选、场景上传、持力等） | 26.0 s | 18 % |

3. **原生 CPU 去向**（合计 353.9 s）：

   | 项 | 合计 | 占比 |
   |---|---:|---:|
   | 发送路径检查 `validate.check_path` | 176.3 s | 50 % |
   | **每请求重建**：`clearance.construct_and_workspace` 62.6、`scene.diff_acm_attachment` 23.1、`validate.legacy_collision` + `plan.start_legacy_collision` 17.0、`allowed_pairs.derive` 9.0、`world.import_new_scene` 3.9 | 115.6 s | 33 % |
   | **真正的运动求解**：`plan.solve_pilz` 4.1、`plan.solution_to_points` 9.2、`ik` 1.1 | 14.4 s | 4 % |

   审计 250.4 s，非审计 103.5 s。
4. **Python 侧**：请求墙钟减去原生处理时间（`transport_residual_s`）合计 65.6 s；记录序列化与写盘 24.3 s（`json.dumps` 5.3 + `disk.write` 19.0）；`scene.early_upload` 48.1 s；`plan.prepare_send_search` 8.9 s。

结论：前几轮优化减少的是"试多少东西"，没有动"试一次要多少钱"。一次试探里，求解只占 4 %，三分之一花在每个请求重新搭碰撞上下文上，另外一半是审计。审计和车道还在抢同一批进程和核。

## 结构性原因（代码确认）

### 1. 无状态、细粒度的原生请求

每个 plan / validate / 审计分块请求都从 JSON 重建一遍完整的碰撞上下文（`worker.cpp`）：

- `dispatch` → `expandSceneHandle`：整份请求拷贝一次，再把句柄里存的整份 world JSON 拷回请求（`J expanded=input; expanded["world"]=...`）；
- `expandAllowedPairs`：每个请求都重新跑一次 `SingleCartonContact(r).allowedPairs()`。12-17 的"许可对只推导一次"是"只在原生端推导"，实际上仍是每个请求一次；
- `taskScene`：`base->diff(); scene->decoupleParent();` 复制整个场景，逐条写 ACM，挂载附着物；
- `taskChecks`：每个请求 `make_shared<Clearance>`，其中 `ClearanceWorkspace` 继承 `CollisionEnvFCL`，构造时 `constructFCLObjectRobot`，再做逐对过滤、层次树、两级与自适应准备；
- 每次 validate 还要做一次 MoveIt 网格检查（`legacy_intersection_valid` 参与判定，这项检查本身不能去掉）。

现有缓存都是在"每请求重建"这个框架里补洞：凸体有进程级缓存；物体对列表是进程级 LRU，只有 8 条（`kPairCacheEntries=8`），11-23 实测命中率只有 31 % / 55 %，因为每个 worker 对每种阶段上下文只见一两次。

### 2. C++ 车道切片没有绕开重建

`sc_lane.h` 头部注释写明，`sc_plan_segment` / `sc_detach_transfer` / `sc_validate_chain` 的子调用"go through the worker's dispatch() as if Python had sent them"。也就是说，12 月把车道搬进 C++ 省掉的只是 Python 往返，每个子调用照样付一次完整重建。这是"整条车道进 C++"之后收益有限的直接原因。

### 3. 关键链由 Python 串行编排

`SinglePlanner._plan_candidate_chain` 是一条深依赖链：接触 → 逐档脱垛 → 脱垛末边预检 → 逐个释放点（转运线 / 带载终态 / 空返线）→ 转运；退离加空返和接近在旁边并行。每一步至少一次原生往返，每次往返都要：

- `native_dispatch` 发送前同步写一份 PENDING 记录（调用线程里 `json.dumps` + `write_text`），返回后再写一次最终记录；
- 在 GIL 下编码请求、解析回复、做 `prepare_send`；
- 12 个车道线程加证据线程共用一个 GIL。

### 4. 审计和车道抢同一批资源

审计的原生 CPU 是非审计部分的 2.4 倍（250.4 对 103.5 s）。r6 第 1 轮 8 个重点目标一共有 186 个发送审计分块和 98 个辅助审计分块，每个分块都是独立请求，都要重付一次重建。在 i5-12500H（4P+8E）上，它们和关键链争 P 核。

11-23 的历史结论说明，靠 Python 调度已经到头了：审计流水化单独占进程会拖慢失败帧，借空闲进程推测执行又和 GIL 打架，按实体约束让精确点少了 16.6 %，墙钟却持平。

## 推断，未经验证（第 0 步核实）

- 关键链上的请求数：按 11-23 的数据，每请求固定开销约 50–90 ms（端点校验 0.088 s，其中工作区 0.044 s），Python 每请求开销约 40 ms。关键链上有多少个请求不知道，`spans.json` 在 Ubuntu 机器的 `outputs/` 里，没有入库。
- `scene.early_upload` 的 48 s 现在是否落在关键路径上：分层直接选姿只要 0.05 s，提前上传已经藏不到候选生成后面去了。
- 审计与车道的 CPU 争用对关键链的拖累有多大。
- 慢目标（b94860c7-0 13.5 s、ff7f0319-0 14.3 s，都是纵带正吸）的时间主要在逐释放点的转运线（原生 5.3 / 4.9 s）和逐档脱垛。

## 目标架构

一句话：**一个任务一个原生规划会话；一个候选一个请求；审计在同一进程内流式执行；Python 只负责决策记录和证据。**

| 层 | 内容 | 生命周期 / 失效键 |
|---|---|---|
| L0 进程常量 | 机器人与吸具实体、凸体、自碰撞对、包围球、力臂 | 进程；模型与代理来源哈希 |
| L1 任务会话 `TaskSession` | 冻结的基础场景（只读父场景，不再每请求 `decoupleParent`），静态世界实体、层次树、机器人 × 世界的候选对表，场景的 FCL 世界环境 | 场景句柄指纹；任务重置清空 |
| L2 阶段上下文 `StageContext` | 允许对（每个阶段 + 附着推导一次）、作为候选对表位掩码的 ACM、附着物及其对、间隙与检查模式，以及由它们得到的 `Clearance` | 会话 + 阶段 + 附着 id/位姿/touch links + 允许对集合 + 间隙策略 + 检查模式的规范摘要 |
| L3 候选链执行器 `sc_plan_chain` | 在会话上用线程跑一个候选的段图：接触 → 脱垛各档 → 末边预检 → 释放点有序窗口 → 转运；退离 + 空返、接近作为并行支路；含 LIN 阶梯、OMPL 回退规则、`native_prepare`（GEOMETRIC 网格已在 `native_prepare.h`）、J1 / 腕部 / 姿态门、布局间隙判定、持力后检 | 单个请求 |
| L4 会话内流式审计 | 某段的 `prepared` 一出来就交给本进程的审计线程，分块边界与锚点规则照旧，不再有分块 JSON 和逐块重建；审计线程放 E 核，关键链放 P 核（沿用 `cpu_affinity` 配置） | 随候选 |
| L5 Python | 每个候选发一个请求，收二进制结果和 worker 的 attempt journal；按 journal 写出与现在同名同内容的子调用记录；Python 流程保留为参考实现 | — |

OMPL 可复现性：每个 worker 的请求历史决定它的 OMPL 结果。L3 里 OMPL 调用固定在按候选指定的 worker 上，按固定顺序发出，与现在的车道分配规则一致。

## 步骤

每一步一个显式开关，缺省关闭，单独提交、单独测量。顺序可以按第 0 步的数据调整，调整了就写明原因。

0. **测量（不改代码）。**
   - 用 r6 插桩轮的 `spans.json` 给每个目标重建关键路径时间线：哪些请求在链上，每个请求拆成 Python 前处理 / 传输 / 重建 / 求解或检查 / Python 后处理。
   - 每个目标的请求总数、链上请求数、审计分块数。
   - 证实或否定上面"推断"四条。
1. **任务会话与阶段上下文缓存（C++，`native_session {mode: TASK_SESSION, basis}`，worker 能力 `task_session_v1`）。** 实现 L0–L2，`dispatch` 和 `sc_*` 子调用都改为从会话取上下文，这样已有的车道切片自动受益。
   - 物体对的顺序必须与现在逐对构造时的顺序完全相同，首个失败对的报告才不变。
   - 核对模式 `ECO65_VERIFY_SESSION=1`：每次命中都再从头构造一遍，逐项比较对表、ACM、附着物、`Clearance::evidence` 和判定，不一致就报错。
   - 等价标准：选中候选、各段规划器、速度比例、发送点数、失败统计相同，发送轨迹逐点差 0，审计判定相同。求解和检查本身没改，只是构造方式变了，所以应当逐位相同。
2. **PENDING 记录离开关键路径（Python + worker journal）。** worker 已有 `attempt_journal`（发送前、返回后各记一次）。用它承担"超时也能留下请求"的作用，Python 改为在回复后经 `EvidenceWriter` 异步写出同名记录。是否接受见待决定项 G。
3. **候选链一次请求（C++，`candidate_loop_implementation {mode: NATIVE_IN_PROCESS, parts: [CHAIN]}`）。** 实现 L3。把 `sc_plan_segment`、`sc_detach_transfer`、`sc_validate_chain`、`sc_validate_group` 和释放点有序窗口收拢到同一个执行器里，不再新增平行的一套。
   - 前置条件：C 项（`prepare` 等价验收方式）有结论；持力后检、J1 方向、姿态门、布局间隙判定有 C++ 实现或明确的回调边界。
   - `ECO65_VERIFY_CANDIDATE_LOOP=1` 按 D9 舍入容差对照 Python 参考。
4. **会话内流式审计（C++，`sent_path_audit_execution {mode: IN_SESSION_STREAM, basis}`）。** 实现 L4。分块边界与锚点照旧，精确点数和证据才能与现在一致；分别测 CPU 绑定开和关两种情况。
5. **进程与线程模型收敛（只在数据支持时做）。** 前几步做完后，12 个进程各自上传场景、各建一份会话，可能不如少几个进程、每个进程多几个线程。只报告测量结果，不改缺省。

## 待用户决定，不要自行实施

走到这些地方时，先用离线诊断量出"做了能省多少、等价核对结果如何"，带着数据停下来问。诊断不得进入任何配置。

- **G. PENDING 记录改由 worker journal 承担。** 现在的规则是"发送前落盘，worker 超时也留得下请求"（`native_dispatch` 注释）。改为 journal 之后，worker 侧仍然在执行前落盘；Python 侧同名记录改为事后写。崩溃取证能力是否等价，要用户确认。
- **C、B、D、E**：沿用 `eco65_planning_2s_prompt.md` 与 11-23 节的定义和已有数据，本任务不重新讨论，只在第 3 步走到 C 时停下。

## 约束

`AGENTS.md` 全部规则照旧，尤其是 11-16 §2 的不变项，以及每轮重复的"不变项"：

- 速度、加速度、所有阈值、几何规则、审计语义不变；新机制都是显式开关，缺省关闭；失败就报错，不静默回退。
- 不改在用现场配置。开关只开在 `outputs/workbench/layered-*.json` 这类离线变体里，改前备份，变体用 `docs/evidence/<日期>/make_variant.py` 生成。
- 原生改动只编进新的开发版前缀（接着 dev24 往后编号），不覆盖 `install/moveit`。每个原生提交前，`m710_clearance_test optimized/reference` 和 `check_eco65_single_carton_native.py` 都要通过。
- 不连接设备，不运动，不写阀门，执行许可为 0，物理验收保持 NOT_RUN。

## 测量与验收

- 口径：r6 的 22 个目标，`motion_plan`、`full_plan`、等审计三个数分开报。按轮次交错，每个配置至少 3 轮（与 r6 相同），热身轮另记；报中位数和最大值。失败目标（17d0fe97-3、02c15f23-0）和 11-23 的失败帧另报入口到返回的时间。
- 等价核对：见第 1 步的标准，另加释放点行、逐目标的 `attempts` 序列。
- 每一步交回：各环节前后耗时；等价核对结果；哪些是实测、哪些是推断；上面"推断"四条各自被证实还是否定；没做的和没验证的。证据写入 `docs/evidence/`，并在 `docs/eco65_real_site.md` 和 `AGENTS.md` 追加带日期的一节。

需要停下来问的只有三种情况：走到 G 或 C；要覆盖正式 worker 或改在用现场配置；第 0 步的数据说明这份顺序整体不对。其余自行推进。
