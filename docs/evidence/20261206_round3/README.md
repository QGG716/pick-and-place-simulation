# 软件间隙第三轮（2026-12-06）证据索引

任务书：`task_eco65_software_gap_round3_20261206.md`（用户："按md来干"）。用户决定 D9–D11 及补记见 AGENTS.md 顶部（`1e8c323`）。
所有提交在 `feat/v0.6-eco65-ubuntu-real-integration`，`8ccdb86` 起，**未推送**。新机制全部是显式开关、缺省关闭；现场配置未改；真机未连接，物理验收 NOT_RUN。

| 项 | 状态 | 证据 / 开关 |
|---|---|---|
| 0 决定写进 AGENTS | 完成 | AGENTS.md |
| 3.1 合并独立进程分支、合并变体 | 完成：原生检查（dev18）通过；0a 24/24、0f 25/25 与上一轮变体相同（0a 第 25 条在长队列补跑）；独立进程 nice 5 计划逐位相同，界面侧最大间隔 117–164 → 32–33 ms | `3_1_merge/`；变体 `..._20261207.json`（dev18） |
| 3.2 运动期间界面进程的 Python 工作 | **完成**：改后变体 `_ui` 6 箱 3 批全过（活动期间 tick ≤ 26.8 ms，无 > 20 ms 回收，0 次过期）；改前（合并变体）第 1 箱被 124 ms 回收卡住停车 → 现场树 1cf8fed 临时 INLINE 变体；另发现批内箱间 3 s（复核扫掠），加 `batch_recheck_sweep` | `record_only_audits.runner`、`rejected_contact_evidence.writer`、`ui_gc`、`batch_recheck_sweep`；`tools/e2e_fake_io_job.py` |
| 4.1 三片 25 条实测 | 排在 `queue_4_round3.sh` | `4_slices/` |
| 4.2 核心分配 | 代码完成；0a 前后对比排在队列 | `cpu_affinity` |
| 4.3 剩余切片 | 第 2 步（启动自检、核对改容差）、第 3 步（锁版本）完成；第 1 步只出分析；round2 第 2/3 步未开始 | `tolerance.py`、`configs/workbench/numeric_lock.txt`、`numeric_libraries` |
| 4.4 组请求线程安全 | 保持关闭，说明 | `7_small/README.md` |
| 5.1 批内不检测/恢复/建场景 | 完成（测试） | `test_software_gap_20261203.py::test_no_detection_recovery_or_scene_inside_a_batch` |
| 5.2 统计与提前判拒 | 完成：54 帧 54/54 相同 | `5_2_early_reject/`；`box_recovery_early_reject` |
| 5.3 箱体恢复提速 | Python 结果不变提速完成（54/54 相同）；C++ 未做 | `box_recovery_implementation: PYTHON_VECTORIZED` |
| 5.4 子进程传输 | 完成（共享内存，逐字节相同）；计时排在 `queue_5_box.sh` | `box_recovery_transport` |
| 5.5 场景 | 两处结果不变提速（5 帧相同，1.25 → 1.05 s）；C++ 未做 | `scene_build_implementation: PYTHON_VECTORIZED` |
| 6.1 外拉 60 mm 档尾部 | 开关完成（只用于离线配置）；k=3/5 的 0a/0f 排在队列 | `detach_profile_switch`；`6_1_detach_switch/` |
| 7 小问题 | 完成 | `7_small/` |

## 目标表

待队列结果（每批做完更新：中位、p95、平均，及"平均每箱"一行）。

## 待用户决定

待汇总。
