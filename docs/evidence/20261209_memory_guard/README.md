# 2026-12-09 晚：内存防护；接近段吸盘再多压 5 mm

用户决定（2026-12-09，看完 14:24 停机分析后）："一是内存耗尽导致停机这一点，要从软件上加防护，二是接近段需要吸盘再多压向箱体5mm，
你改一下标定文件"。

背景（`docs/evidence/20261209_standing_force/README.md`）：14:24 任务 b767173e 接近段一次 5 ms 下发调用 2.83 ms > 2 ms
（SDK_SEND_OVERRUN）；当时电脑内存耗尽（4 s 后全局 OOM，32 GB 全满、交换 14/16 GB、页缓存约 20 MB），批量预规划正好随接近段启动；
反馈和压力准时。2 ms 停机阈值不变。

没有连接设备，没有动机械臂、没有写阀门；物理验收 NOT_RUN。分支 `fix/eco65-standing-force-after-stop-20261209`。

## 一、内存防护：开关 `memory_guard`（不写或 DISABLED = 与以前相同）

```json
"memory_guard": {"mode": "ENABLED", "basis": "...", "lock_execution_memory": true,
                 "start_min_available_gib": 4.0, "preplan_min_available_gib": 2.0, "planning_oom_score_adj": 500}
```

| 项 | 做什么 | 在哪 |
|---|---|---|
| `lock_execution_memory` | 执行进程（5 ms 发送所在的独立进程）`mlockall(MCL_CURRENT\|MCL_FUTURE\|MCL_ONFAULT)`，并把所有可读文件映射（解释器、各库含厂商 SDK）整段锁入内存；每次提交前补锁新加载的库（SDK 在连接时加载）。锁不住、或锁定余量 < 512 MiB（内核按整段映射计入 memlock 上限）→ 拒绝提交，不发运动 | `controlled/memory_lock.py`、`controlled/service.py` worker |
| `start_min_available_gib` 4 | 循环启动前（`TaskManager.execute`）读 `/proc/meminfo` 的 MemAvailable，低于 4 GiB 拒绝启动；什么都没开始，计划保持有效（关掉别的程序后可直接再点执行）；连续作业以 `EXECUTION_REFUSED`（原因 `MEMORY_AVAILABLE_LOW`）结束。读不到 `/proc/meminfo` 也拒绝 | `single_carton/memory_guard.py`、`runtime.py` |
| `preplan_min_available_gib` 2 | 批量预规划（独立规划进程或本进程）每 0.2 s 查一次；低于 2 GiB 取消这次预规划（`MEMORY_GUARD_PREPLAN_CANCELLED`），本批以 `NEXT_NOT_PLANNED` 结束，下一箱留到下一次观测（机械臂停着时）再规划 | 同上（`TaskManager.preplan` 的 cancelled） |
| `planning_oom_score_adj` 500 | 每次循环启动时（后台线程，约 9 ms 不占启动路径）把本界面下的独立规划进程和所有 `m710_moveit_worker` 的 oom_score_adj 调到 500（只调高）：万一全局 OOM，内核先杀规划，不杀界面和执行进程 | 同上 |

每次循环启动在任务记录里写 `memory_guard` 事件（可用内存、交换、PSI），执行进程的锁定结果写进 `controller.json` 的 `memory_lock`。
4 GiB、2 GiB、500、512 MiB 都是实施者取值，待用户确认。

实测（现场 PC，加载执行进程同样的模块后）：锁定 0.05 s，常驻 169 MB，文件映射 636 段 132 MB，VmLck 1.4 GB（多数是 numpy/OpenBLAS、
malloc 预留但从未用到的地址空间，按整段计入），memlock 上限 3.9 GB；补锁 1.4 ms；`/proc` 扫描 8.9 ms（放在后台），读内存 0.08 ms。

没有做（可选，待用户决定）：减少独立规划进程的 worker 数（现在界面池 13 + 规划进程池 13，约 0.5 GB 一个）；执行进程预留 CPU。

## 二、接近段再多压 5 mm

现场修正 `camera_extrinsics_field_correction.distance_m` 0.010 → 0.015 m（12-01 用户把 6 mm 提到 10 mm 时用的同一个量；外参文件
`extrinsics.user_accepted_20261130.json` 本身不改，上限 0.02 m）；`vertical_m` 0.042 不变。效果：所有测得的点沿相机水平朝向远 15 mm，
规划的接触位进到真实箱面里 15 mm。注意这也包括邻箱、下层箱和支撑：碰撞检查用的场景比真实位置远 15 mm（10 mm 时就是这样）。
接触位密封检查本来就是只记录（12-01），压力门限不变。

## 变体和现场树

`make_variant.py`：`single_carton.field_obsR_20261209_memory_press15.json` = multi_type 变体 + 上面两项，只有
`camera_extrinsics_field_correction`、`memory_guard`、`variant_basis_20261209_memory_press15` 三个键不同（脚本里核对）。
`make_field_tree.sh <提交>`：以 20261209-5f64ab1 为参考建树。`worker_lock_check.py`：在现场树里用现场配置 spawn 执行进程
（假传输层，不连设备），读回连接后和一次假提交后的锁定记录。

建成 `/home/jd/eco65-field/20261209-ecfa1c1`（代码提交 ecfa1c1）：链接、连接文件、标定与 20261209-5f64ab1 相同；新变体与 multi_type
只差上面三个键（外参路径各树自带），sha256 `c1b282e9eba21344…`。树内只读配置检查 exit 0（`single_carton_issues: []`），`--ui-smoke`
（xvfb，不连设备）exit 0。`worker_lock_check.py`（`worker_lock_check-20261209-ecfa1c1.json`）：执行进程用现场配置锁定成功，
文件映射 651 段 132 MB、常驻 168 MB、VmLck 1.47 GB → 假提交后 1.63 GB，memlock 上限 3.87 GB，余量 2.43 GB；假提交被接受，
`controller.json` 里有 `memory_lock`。`/home/jd/eco65-field/start.sh` 改指新树和新变体（备份 `start.sh.bak-20261209-5f64ab1`），
`start.sh --check` 通过。

## 测试

`tests/test_memory_guard_20261209.py` 10 项：配置检查、`/proc/meminfo` 和 PSI 读取、启动门限（含读不到时拒绝）、预规划让路（限频、
一旦触发保持取消）、OOM 排序（假 `/proc`：只调本进程下的规划进程和 worker，不降低、不碰执行进程和别人的进程）、`_memory_gate` 拒绝时
不动计划、`TaskManager.preplan` 在内存低时取消并写记录、子进程里真实锁定、执行 worker 锁不住时拒绝提交且不发运动 / 锁住时正常提交、
配置把锁传给执行进程。相关已有测试：controlled_execution 45（1 个失败需要 `install/moveit` 原生 worker，worktree 里没有，改动前同样失败）、
execution_scheduling 4、review_fixes 31、continuous_job 23、standing 13、field_support_standing 6、software_gap_20261203 68 / 4 skipped、
software_gap_round2 49–50 / 7 skipped（箱体恢复并行 1 项每次失败、预规划池 1 项时有时无，改动前 edd9c79 上相同）、plan_process 7、
batch_unseen 6、taken_presence 20、identity_and_config 11。原生代码未改，原生检查未跑。

未运行 / 未验证：真机，物理验收 NOT_RUN；内存门限和预规划让路没有在真实内存紧张时触发过；多压 15 mm 的实际压缩量和吸附效果要现场看。
