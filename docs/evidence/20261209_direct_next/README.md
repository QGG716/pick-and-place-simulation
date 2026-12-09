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

## 真实帧离线重放（`replay-summary.json`）

范围和方法：
- 8 帧：今天 86949658 第 1 轮的 3c51a1f4（顶层两箱），加上 12-08 的 7 帧（按 multi_type 代码重建的场景）。
- `tools/batch_feasibility.py`，dev20 原生库。
- 新变体 `direct_next` 与对照 `multi_type` 各跑一遍。
- 运行时现场界面没开。每帧开跑前检查可用内存 > 10 GB；运行中一旦有人启动界面，或可用内存 < 6 GB，就立即杀掉重放。实际全程可用内存 16–19 GB。

批内能否规划：
- 两个变体一致：今天这帧 2/2，18:23 2/2，18:18 32f0ed77 3/3；18:22 第一层 1 箱，之后是另一视角的箱子。
- 混放三帧的第 2 箱两边都没有计划（静止重叠 6.9 mm / 脱垛全否，12-08 已知问题）。
- 18:18 2984519a：直接模式 3/3，对照 2/3（对照的第 2 箱选了 2 号，3 号被跳过）。
- 所有直接模式的接近段都没有经过观测位（无过渡点），回程 J1 都是批首的 J1。

释放时箱边：
- 直接模式变体每箱都是 0.00°（与 x/y 轴平行）。
- 对照变体在 −33.9° 到 +43.1° 之间。
- 脱垛转运段时长两边相差不超过 1 s，规划时间相当。

省多少时间（这是实测计划时长，和我先前按 J1 粗算的 15–20 s 不同）：
- 直接模式下，从释放位到下一箱接近结束要 27.8–30.0 s。
- 对照是“空载回程 8.8–11.1 s + 箱间复核停顿约 1.9 s（现场 1.49 s 取帧 + 0.36 s 复核）+ 从观测位接近 20.4–25.8 s”。
- 每个批内箱省约 2.6–2.8 s；回程长的那箱（32f0ed77 第 3 箱）省约 11 s。
- 原因：释放时工具朝下（J4 约 −7°），抓取时工具水平（J4 约 125°）。直接走时 J4 一段要转约 130°，按 0.10 rad/s 成了最慢的关节。原流程把这段转角分摊在回程和接近两段里，J1 的节省因此大多被 J4 抵掉。

另外：e095ad87 两个变体都在结果写完后、进程退出时中止，是工具退出阶段原有的问题，不影响结果。

## 现场树 20261209-a1fb97b（用户 2026-12-09 "先建现场树"）

代码：
- 本分支合入 `fix/eco65-standing-force-after-stop-20261209`（另一会话的 d1a4f28），合并提交 19a2cd3：停止后"立即重新观测"不再被作废、内存防护、接近段多压 5 mm。
- 代码自动合并，只有 AGENTS.md 和 docs/eco65_real_site.md 冲突，两边内容都保留。
- 底排"被压"判断（问题二）不在这棵树里。

建树（`make_field_tree.sh a1fb97b`）：
- 以 20261209-ecfa1c1 为参考：链接、连接文件、标定都相同。
- 新变体 `single_carton.field_obsR_20261209_direct_edge_press15.json` = memory_press15 + 两个开关。只多 `continuous_job`、`release_pose`、`variant_basis_20261209_direct_next` 三个键（脚本里逐键核对），sha256 `784cd87a4ca58219…`。
- 原生 dev20 不变。

检查：
- 合并后定向 pytest 293 passed，覆盖内存防护、常驻观测、本次新测试、连续作业、批量、观测/释放分开、脱垛转运一段、软件间隙两轮。
- 树内只读配置检查 exit 0，`single_carton_issues` 和 `continuous_job_issues` 都为空。
- `--ui-smoke`（xvfb，不连设备）exit 0。
- `worker_lock_check.py`：执行进程锁定成功，假提交被接受，余量 2.43 GB（`worker_lock_check-20261209-a1fb97b.json`）。
- `/home/jd/eco65-field/start.sh` 已改指新树和新变体（备份 `start.sh.bak-20261209-ecfa1c1`），`start.sh --check` 通过：GPU 服务器、检测环境、配置都正常，没有打开界面。

## 现场 15:32–15:37：机械臂没动，取消 4 GiB 门限并关掉执行进程锁内存

经过（现场树 20261209-a1fb97b，配置 `_direct_edge_press15`）：
- 作业 53cb7c36、c0b78a6c：启动循环前可用内存 2.1 / 1.9 GiB < 4 GiB，`MEMORY_AVAILABLE_LOW`，没发任何运动指令。
- 内存占用：两个规划池 28 个 MoveIt 进程约 13 GB；Edge 5.6 GB；`/dev/shm` 里 12-01 以来残留的约 11,400 个 Fast DDS 共享内存段 5.9 GB（当前界面只用约 50 个）；16 GB 交换区已满。
- 作业 1ccf5507：门限通过（7.07 GiB），但执行进程在接收轨迹（`pipe.recv`）时报 `MemoryError` 退出，它的机器人 UDP 反馈线程 `realman-udp` 也报 `MemoryError`。
  - 原因判断：执行进程用 `mlockall(MCL_CURRENT|MCL_FUTURE|MCL_ONFAULT)` 锁内存，之后每段新映射都按整段计入 `RLIMIT_MEMLOCK`（3.87 GB）。真机连接后 SDK 和线程又申请新的映射段，超过上限后分配失败。
  - 假设备检查（`worker_lock_check`）走不到这一步，所以没发现。
- 用户决定："防护要求的 4 GiB，这个先取消"。问到锁内存时选"一起关掉"。

改动：
- 新变体 `single_carton.field_obsR_20261209_direct_edge_nolock.json`（`make_variant_nolock.py`）= `_direct_edge_press15`，只改 `memory_guard`：
  - `start_min_available_gib: null`：不设门限，只记录；
  - `lock_execution_memory: false`。
- 保留：运动中可用内存 < 2 GiB 时取消预规划；规划进程 oom_score_adj 500。
- 树内配置检查通过，执行配置里不再有 `memory_lock`。
- `start.sh` 和树内 `start-field.sh` 已改用新变体，备份为 `start.sh.bak-20261209-a1fb97b-press15` 和 `start-field.sh.bak-press15`。

待办：
- 已清理 `/dev/shm`（用户 15:45 "清理"）：用 `/opt/ros/humble/bin/fastdds shm clean`，它只删没有活进程持锁的段。
  - 结果：11,389 个残留段已删；当前界面在用的 28 个段保留，29 个规划进程都在。
  - `/dev/shm` 5.9 GB → 17 MB；交换区空闲 2.4 → 8.3 GB；可用内存仍是 7.3 GiB（残留段大多已在交换区）。
  - 这些段是 MoveIt 规划进程（Fast DDS）在进程被关掉或崩溃后留下的，12-01 起累积；以后还会再积。
- 用户提到相机连接也出了问题，内核日志里没有 USB 断开记录。重开界面后再看。

## 未运行 / 未验证

- 真机未运行，物理验收 NOT_RUN。
- 吸附不上（−2 kPa）是气路/真空问题，要现场查。
- 底排被当成可抓（“上方压着”判断只用测量盒，单面箱厚度只有 3–4 mm）还没修，用户说先解决问题一。
