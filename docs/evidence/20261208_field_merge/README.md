# 2026-12-08 合并主干、建一棵现场树

用户决定（2026-12-08，看完各会话改动梳理后）："除了'放箱改到横带'和'双相机视觉重叠区融合'这俩外，其余都合并并建树，K=1不打开，
你提到的可清理的东西都可以清掉"。没有连接设备，没有动机械臂、没有写阀门；物理验收 NOT_RUN。

## 合进主干 `feat/v0.6-eco65-ubuntu-real-integration` 的内容

| 提交 | 内容 | 来源 |
|---|---|---|
| 1815692 | support_front_pull 三维对比查看器；scene_gpu 任务池方块旋转修复（只影响显示） | 会话「改仿真箱型和支撑体」自己提交 |
| 829dd4e | 外拉 k=1 测试证据和查看器（结论：不打开） | 会话「外拉距离决策逻辑测试」自己提交 |
| ef06a58 | taken_gone（已取箱仍在复核）做成显式开关 `continuous_job.batch.taken_presence`，**缺省关闭** | 主目录原有未提交改动，本次接手 |
| c9ada39 | 合并 `feat/eco65-field-20261207b`：支撑体碰撞只记录（原生 dev20）、吸附失败跳过、先右后左、观测起点放宽 | 会话「连续作业 4」等 |
| baaff8e | 合并 `claude/fervent-robinson-850f6c`：远程检测 / VLM 帧按长度读满 | 会话「远程检测短读修复合入主干」 |
| 51b93e5 | 合并 `feat/eco65-batch-unseen-behind-20261206`：`hidden_behind_taken`（已取箱背后没看到的空间） | 会话「连续作业 2」 |

没有合并：`feat/eco65-transverse-sync-20261207`（放箱改到横带）、`feat/eco65-dual-gemini335l`（双相机）。

合并冲突的处理：

- `continuous/job.py`：状态里两边新加的键都保留；批内复核失败用 taken_gone 的 `_recheck_failed`（开关关着时结果就是原来的
  `RECHECK_FAILED`）；`source` 按现场分支在吸附失败分支之前赋一次；`_done()` / `_grip_failed_streak()` 改用 `_carried` /
  `_not_carried`——"仍在原处"的一轮和吸附失败一样算，开关关着时没有这种轮次，结果和现场分支相同；批设置同时带
  `taken_presence` 和 `hidden_behind_taken`（都是写了才有）。
- `tools/software_gap_fake_job.py`：两边的参数都保留；吸附失败的箱子在假相机里也留在原处。
- `AGENTS.md`、`docs/eco65_real_site.md`：两边的段落都保留，过时的"taken_gone 未提交"两处改成现状。

taken_gone 的缺省：任务书原来是"不写 = REQUIRE_GONE"。用户 12-07 15:2x 已决定"已取箱不再做复核"，按"新机制都是显式开关、缺省关"
改成不写 = 关：批设置里没有这个键，复核用的已取箱掩码列表也和以前一样。

## 现场变体 `single_carton.field_obsR_20261208_field_merge.json`

`make_variant.py`：以现场树 20261207-b3567f4 的 `_support_skip_rebind` 为底，加：

- `geometry.support_front_policy`、`detach_pull_extent` + `detach_outward_clearance_m: [0.06]`、
  `geometry.missing_boundary_policy.thickness_check`（取自 `single_carton.field_obsR_20261208_support_front_pull.json`，
  脚本核对它正好是 `_default_size` 加这三项）；
- `continuous_job.batch.hidden_behind_taken: NOT_ADDED`（用户 2026-12-06 "整块不加"；现场在用的调试模式
  `debug_near_target_obstacles` 开着，12-06 的 0f 测量里此时这个开关不改变任何计划）。

不加：`planner.detach_profile_switch`（"K=1不打开"；只有一档外拉时配置本身也会拒绝它）、`taken_presence`。
原生规划进程用 `install/moveit-dev20`：合并后 `ros2/` 与现场分支 3ce9992 完全相同（dev20 就是从它编的）。

## 定向测试（51b93e5，dev20，`run_directed.sh`）

- 单箱、连续作业、批量、现场分支、已取箱、支撑体正面、查看器、远程检测 / VLM 等 28 个测试文件：573 passed，4 failed；
  两个界面文件单独进程：2 + 10 passed（`pytest/`）。
- 4 个失败在合并前的 936dbb0 上原样复现（同样的报错），与本次合并无关：
  - `test_software_gap_round2_20261205.py::test_parallel_box_recovery_returns_the_serial_boxes_in_order`：测试桩 `_SyncPool.submit`
    参数个数跟不上（12-07 已记为原有失败）；
  - `test_eco65_batch_task.py` 3 项：`CoupledTask.clear_stack_pose`、`BatchTask.sync_location`、`CoupledTask.release_candidates`
    已不存在（离线批量仿真测试与代码脱节）。

## 原生检查（合并后，dev20）

`m710_clearance_test` optimized / reference、`tools/check_eco65_single_carton_native.py` 均 exit 0（`native-checks-dev20/`）。

## 现场树 `/home/jd/eco65-field/20261208-a86f6eb`

- `make_field_tree.sh a86f6eb`：以 20261207-b3567f4 为参照（链接、`remote_detector` / `remote_vlm` 本地文件 = connect.westd:14706、标定副本），
  变体由 `make_variant.py` 生成在树内，外参指向树内标定文件；`start-field.sh`（dev20）。
- 树内只读配置检查 exit 0，`--ui-smoke`（xvfb，不连设备）exit 0。变体 sha256 `a9186089a9cbe878…`。

## 离线回放（`run_replays.sh`，从主目录 a86f6eb 跑、配置用树内变体，每条记录单独目录，互不继承）

| 回放 | 记录 | 结果 | 入口→PLAN_READY | 释放点（序号/筛过） | 直拉 | 对照 |
|---|---|---|---|---|---|---|
| A | 11d94875 第 3 轮，帧 6071ad08 | PLAN_READY | 5.57 s | 3 / 4 | 0.179 m | 现场无计划；`_support_skip_rebind` 18.8 s |
| B-L | d1845009，be8ad081 左箱 | PLAN_READY | 5.22 s | 6 / 7 | 0.179 m | support_front_pull V3：6.09 s，序号 6 |
| B-R | 同帧右箱 | PLAN_READY | 4.19 s | 0 / 1 | 0.179 m | V3：4.27 s，序号 0 |
| C | 0a a4fd78b6（长边朝里） | PLAN_READY | 5.12 s | 0 / 1 | 0.242 m | V3：5.21 s，序号 0 |
| D | 0a f2482243（长边朝里） | PLAN_READY | 4.79 s | 0 / 1 | 0.242 m | V3：5.28 s，序号 0 |

- 两组开关叠在一起能用：支撑体拆成 `<body>_top` / `<body>_body` 后，"被抓箱碰支撑体只记录"的对象列表里就是这些拆分后的 id
  （每条 2–6 个，加旁边的支撑件和观测支撑体），原生进程（能力 `payload_support_record_only_v1`）接受，没有在启动时拒绝。
- 释放点和直拉与 support_front_pull V3 一致；规划用时只作参考（同机还有其他会话的查看器在跑）。
- 未运行 / 未验证：0a 全部 25 条和 0f 的合并变体回放；同帧两箱批量的端到端假 IO；真机。物理验收 NOT_RUN。
