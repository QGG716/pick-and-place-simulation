# 3.2 运动期间界面进程里的 Python 工作（2026-12-06）

## 1. eb2f57f6 当时的配置

现场树 `20261205-78ac99f`，配置 `single_carton.field_obsR_batch_20261205.json`：

- `record_only_audits: AFTER_PLAN_READY_ASYNC`，**开着**（无 `worker` 键，即审计跑在规划池上，界面进程的线程里构造请求、解析回复、写证据）；
- `rejected_contact_evidence: AFTER_PLAN_READY_FILE`。

时间线（记录 978aac04 / 作业 eb2f57f6，主机时间）：PLAN_READY 17:24:32.7；只记录审计 2.65 s，**17:24:34.09 写完**；接近段 17:24:35.0 开始；批内预规划 17:24:35.0 开始（界面进程内）；拒收接触证据在 PLAN_READY 后持续 14.3 s，17:24:47.0 才写完；周期检查最长间隔 **17:24:44.707 → 45.100（393 ms）**，随后报 `LIVE_ROBOT_STALE_DISCONNECTED_OR_FAULT`。

所以那次停车时，只记录审计已经结束；同时在界面进程里的是**批内预规划**（主因，独立进程分支已移走）和拒收接触证据的等待线程。

## 2. 周期活动时（接近开始到释放确认）界面进程里的 Python 工作

| 来源 | 合并变体 20261207 中 | 量级 | 处理 |
|---|---|---|---|
| 批内预规划 | 独立规划进程（`batch_preplan_process`） | 界面进程只等套接字；提升在上一箱 COMPLETE 之后（不监督时）做：反序列化、许可重签、binding、整轮回收 | 已移出（3.1） |
| 批首计划的只记录审计（`AFTER_PLAN_READY_ASYNC`，`DEDICATED_PROCESS`） | 界面进程的线程：每段分块构造请求（含整份上下文的 JSON）、探测路径 `.npy` 落盘、经 IPC 发给 nice+10 的审计进程、解析回复、写每块的 `*-native.json` 和 `*-mast-contact.json` 等 | 0a 每条约 58 个请求、17.5 s 原生时间，正好与第 1 箱接近段重叠；大块 `json.dumps/loads` 每次整段占住 GIL | 本节：`record_only_audits.runner: PLAN_PROCESS` |
| PLAN_READY 后的拒收接触证据 | 界面进程的线程：逐面提交给拒收接触子进程并等待，最后写文件 | 计算在子进程；线程等待 + 小 JSON；等待期间不占 GIL，但仍是界面进程的线程 | 本节：`rejected_contact_evidence.writer: CHILD_PROCESS` |
| 垃圾回收 | 批首规划在界面进程里产生大量长期对象，之后的完整回收可能落在运动中 | 单次 0.08–0.17 s（假 IO 冒烟实测；run5 测到 0.10–0.12 s） | 本节：`ui_gc` |
| 周期监督（50 Hz `Cycle.tick`）、任务日志写线程（每次 tick 一条 `robot_status`）、证据写线程 | 都在界面进程 | 每次 tick 小于 1 ms | 必须留在界面进程 |
| 常驻观测 | 批内挂起（`standing_hold='批量抓放进行中'`），不检测、不恢复箱体、不建场景（5.1 测试锁住） | 0 | — |
| 实时显示推理 | `live_inference_during_cycle: PAUSED`（4a），周期中暂停 | 0 | — |
| Tk 界面、3D 视图刷新（运行中 10 Hz） | 界面主线程 | 未测（假 IO 工具里没有窗口） | 未处理，写入未验证 |

## 3. 改动（全部显式开关，缺省关闭；`..._20261207_ui.json` 里打开）

- **`record_only_audits.runner: PLAN_PROCESS`**：批首计划（界面进程做的计划）的只记录审计交给独立规划进程。界面进程在 PLAN_READY 时（机械臂静止）把审计任务、该任务的场景世界和指纹、分块数 pickle 一次发过去，之后只在套接字上等。规划进程用同一份配置、同一个规划器副本、它自己的专用审计进程跑同样的请求、写同样的记录（记录多 `runner`、`transfer` 字段）。规划进程不可用时只写一条"未执行"记录，**不退回界面进程执行**。只记录、从不参与判定不变。要求 `worker: DEDICATED_PROCESS` 和 `batch_preplan_process`。
- **`rejected_contact_evidence.writer: CHILD_PROCESS`**：PLAN_READY 后把所有被拒面交给一个拒收接触子进程，由它逐面计算并写文件；界面进程不等待、不组装记录。记录内容相同（多 `writer` 字段）。
- **`ui_gc: RECORD | COLLECT_FREEZE_BEFORE_CYCLE`**：`gc.callbacks` 记录每次回收（代数、用时、线程、周期状态），每轮写进作业记录（`ui_gc` 事件，另列"周期活动中 > 20 ms"）；`COLLECT_FREEZE_BEFORE_CYCLE` 在 `TaskManager.execute` 里、PLAN_READY 后机械臂静止时做一次 `gc.collect()` 再 `gc.freeze()`，作业结束时 `gc.unfreeze()`。
- 单测 `tests/test_ui_process_work_round3_20261206.py`（8 项）：开关、审计交接在门打开后发出且从不在本进程执行、失败只写记录、套接字协议（场景世界对象身份在 pickle 里保留，所以与界面进程里一样走场景句柄）、子进程写文件内容。

## 4. 验收（`tools/e2e_fake_io_job.py`，队列 `scripts/queue_3_2.sh`）

工具：本进程就是"界面进程"——真实 TaskManager（50 Hz 监督、常驻观测）、真实 ContinuousJob（批量）、真实规划器（及其规划进程、审计进程、箱体恢复和拒收接触子进程），在现场记录 978aac04（eb2f57f6）的帧上；相机每 33 ms 重盖时间戳，取走的箱子从下一帧起去掉深度，批结束时恢复（模拟补货，下一批同样两箱）；机械臂按发送点、按发送时长 × 1 运动；真空按阀门指令。界面进程里一个 20 ms 采样线程，并直接记录每次 `Cycle.tick` 的实际间隔；`gc.callbacks` 记录回收。不覆盖：Tk 窗口和 3D 视图、远程 GPU、真实设备驱动。

冒烟（2 箱，运动 0.05 倍，变体 `_ui`）：`CARTON_COUNT_REACHED`，0 次过期；活动期间 `Cycle.tick` 最大间隔 37.8 ms，20 ms 线程最大 23.8 ms，活动期间无 > 20 ms 的回收；批内检测（常驻观测）、箱体恢复、场景构建 0 次。

队列 `scripts/queue_3_4_e2e.sh`（`q20261206r3e-03edafa`，第一次 `queue_3_2` 两个作业都只做完第 1 批：补货模拟时机错了，下一批批首帧里第 2 箱的深度还被抹掉，`UNBOUNDED_INSTANCE_GEOMETRY`；改为最后一箱释放确认时补货后重跑）。记录 978aac04，6 箱，运动 1 倍。

| | 改前（合并变体 20261207） | 改后（20261207_ui） |
|---|---|---|
| 结束 / 完成 | **第 1 箱接近段停车**：`LIVE_ROBOT_STALE_DISCONNECTED_OR_FAULT`，0 箱 | `CARTON_COUNT_REACHED`，**6 箱，3 批 × 2 箱** |
| 活动期间 `Cycle.tick` 最大间隔 | **124.7 ms**（接近段开始后 4.1 s） | **26.8 ms**（p99 24.4，6 个活动窗口各 25.7–26.8 ms） |
| 活动期间 20 ms 线程最大间隔 | 38.3 ms（这次回收落在它睡眠中间，只看到一部分；tick 那次看到完整的 124.8 ms） | 23.3 ms |
| 活动期间 > 20 ms 的回收 | **1 次：第 2 代 124 ms，线程 `ThreadPoolExecutor-3_0`（只记录审计线程的分块请求池）** | 0 次（36 次回收，最长 0.33 ms） |
| `LIVE_ROBOT_STALE` | 2 条记录（停车、停止未确认——假机械臂不回停止确认） | 0 |
| 非活动期间 | tick 最大 31 ms；启动阶段（规划器建模、常驻进程预热）回收最长 318 ms、20 ms 线程最长 664 ms，机械臂静止 | 启动阶段回收最长 785 ms、20 ms 线程最长 807 ms，机械臂静止；周期之间无 tick |
| 批内检测（常驻观测）/ 箱体恢复 / 建场景 / 场景预计算（5.1） | — | 0 / 0 / 0 / 0；3 个批首各 1 次（实时显示推理在批内有 1 次，它在周期中暂停，不属于常驻观测） |
| 批首只记录审计、拒收接触记录、批首目标 | 本次停车，文件没写出 | 与第一次完整跑完的改前作业（`q20261206r3b-7dd64dc/before`）**逐项相同**（帧号归一化后；`measurements/after-vs-first-before-records.json`） |
| 箱间间隙（COMPLETE → 下一箱接近段开始） | — | 批内 2.98 s（3 次）；批首 6.72 s（2 次，含新观测和批首规划）。批内的 2.5 s 是箱间复核现算扫掠体素，见下 |

第一次（`q20261206r3b-7dd64dc`，各只做完 1 批）：改前活动期间 tick 最大 35.3 ms，改后 26.6 ms，都没有 > 20 ms 的回收（`measurements/first-run-one-batch-compare.json`）。改前那次没碰上回收；重跑这次碰上了。

**结论**：
- 改后满足验收（≤ 50 ms、活动期间无 > 20 ms 回收、0 次过期）。
- 改前（合并变体）有真实风险：界面进程里的只记录审计线程在运动中触发完整回收，124 ms，足以让 0.1 s 的实时状态检查停车。按第 6 步，在现场树 `20261205-1cf8fed` 里做了临时变体 `single_carton.field_obsR_batch_plan_process_inline_20261206.json`（只记录审计改回 INLINE，其余不变）和 `start-field-inline.sh`，副本在 `variants/`。现场在用的配置和 `start-field.sh` 未改。
- 建议：现场下一次用合并变体时用 `..._20261207_ui.json` 这组开关（需要新现场树和 dev18 前缀，待用户决定）。

## 5. 另一个发现：批内箱间约 3 s

批内两箱之间（上一箱 COMPLETE 到下一箱接近段开始）约 3 s：复核取帧立即完成，预规划早已算完，其中约 2.5 s 是箱间复核里的 `batch.plan_sweep`（下一箱计划约 120–160 个状态 × 715 个机器人实体的包围盒，纯 Python），之后复核本身 0.29 s、晋升 0.5 s。

- 新开关 `batch_recheck_sweep: PLAN_PROCESS`（`d8746ab`，缺省关）：独立规划进程在预规划完成后用同一个函数、同一份计划和机器人模型算扫掠，随计划带回；复核直接用。`ECO65_VERIFY_RECHECK_SWEEP=1` 时作业自己再算一遍逐位比较。

假 IO 作业实测（`../scripts/queue_5_box.sh`，`q20261206r3d-273b140`，测量树 `273b140`，记录 978aac04，运动 1 倍，
变体 `single_carton.field_obsR_software_gap_20261207_ui_sweep.json` = `_ui` + 这一项；副本在 `variants/`，结果在
`measurements/sweep-*.json`）：

| | `_ui`（作业现算扫掠） | `_ui_sweep`（规划进程带回） |
|---|---|---|
| 结束 / 完成 | 6 箱，3 批 × 2 | 6 箱，3 批 × 2 |
| **批内箱间（COMPLETE → 下一箱接近段开始）** | 2.971 / 2.984 / 2.988 s，中位 **2.98 s** | 0.639 / 0.658 / 0.654 s，中位 **0.65 s** |
| 批首箱间（含新观测和批首规划） | 6.79 / 6.65 s | 6.84 / 7.03 s |
| 活动期间 `Cycle.tick` 最大 / p99 | 26.8 / 24.4 ms | 28.4 / 24.4 ms |
| 活动期间 > 20 ms 回收、`LIVE_ROBOT_STALE` | 0、0 | 0、0 |
| 只记录审计、拒收接触记录、批首目标 | — | 与 `_ui` 逐项相同 |

- 核对：4 箱作业开 `ECO65_VERIFY_RECHECK_SWEEP=1`，2 次批内复核，作业自己算的扫掠与规划进程带回的逐位相同，没有
  `RECHECK_SWEEP_MISMATCH`，作业正常到 `CARTON_COUNT_REACHED`。
- 6 箱作业 3 次批内复核都用了规划进程的扫掠（`sweep_source: PLAN_PROCESS`）。
- 批首箱间两边相当（各 2 次，差在噪声内）。批首的时间在观测、检测（假模型固定 0.6 s）、箱体恢复、场景和批首规划上，扫掠只影响批内。
- 建议：现场下一次用合并变体时用 `_ui_sweep`，它是 `_ui` 的超集，多出的这一项已核对。
