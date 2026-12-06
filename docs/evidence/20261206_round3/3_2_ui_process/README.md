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

| 6 箱（3 批 × 2）、运动 1 倍 | 改前（20261207） | 改后（20261207_ui） |
|---|---|---|
| 结束原因 / 完成箱数 | 待队列 | 待队列 |
| 活动期间 `Cycle.tick` 最大间隔 | | |
| 活动期间 20 ms 线程最大间隔 | | |
| 活动期间 > 20 ms 的回收 | | |
| `LIVE_ROBOT_STALE` 次数 | | |
| 非活动期间 tick / 20 ms 线程最大间隔 | | |
| 批首只记录审计结果与改前相同 | — | |
