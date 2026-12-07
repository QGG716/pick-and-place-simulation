# 软件间隙第二轮（2026-12-05）证据索引

任务书：`task_eco65_software_gap_round2_20261205.md`。用户决定 D1–D7 见 AGENTS.md 顶部。

| 项 | 状态 | 证据 / 开关 |
|---|---|---|
| 0 决定记录、D1 测试 | 完成 | AGENTS.md；`tests/test_software_gap_round2_20261205.py::test_d1_gate_after_grip_confirmation` |
| 2.1 箱间复核判据 | 完成 | `2_1_recheck/`（真实帧对 3、合成取走 18 帧） |
| 2.2 过期重规划后复核 | 完成 | 单测 |
| 2.3 落点包络未知 | 完成 | 单测 |
| 2.4 只记录审计 / 进程池 | 完成（复测后又修两处：917351e 归还事件、99cb6c2 审计在落盘后启动） | `2_4_record_pool/`；`record_only_audits.worker`、`preplan_pool_handback` |
| 2.5 小问题 | 完成 | 单测 |
| 2.6 原生库启动检查 | 完成 | 字段 `native_libraries`；单测 |
| 2.7 外拉补抬方向 | 完成：0f 成批 18 → 22/25，f11ee239 第 2 箱规划成功 | `2_7_rise/`；`detach_outward_rise` |
| 2.8 面朝方向 | 完成 | `facing_deviation_deg`；通道 [−0.210, 0.497] |
| 2.9 5c/作业缓存 | 完成 | 单测 |
| 2.10 新变体 | 完成：0a 首箱中位 5.53 s，0f 成批 22/25 | `2_10_variant/` |
| 3.1 记账 | 完成：就绪摘要 0.58 → 0.01 s，搜索前已拆分 | `3_1_digest/`、`plan_digest_implementation` |
| 3.2 箱体恢复 + 场景 | 箱体恢复并行：25 帧逐字节相同，1.84 → 1.04 s；场景未做 | `3_2_box_recovery/`；`box_recovery_processes` |
| 3.3 尾部 | 完成：LINE_FIRST 25/25 结果相同 | `3_3_tails/`、`release_region_screen_order` |
| 3.4 逆解墙钟 | 完成：确定性两遍 25/25 相同，且与生产模式 25/25 相同 | `3_4_ik_wallclock/`、`deterministic_search` |
| 3.5 暖启动 | 完成：无可测收益，建议不采用 | `3_5_warm_start/`；`release_region_warm_start`（只测量） |
| 3.6 快速档 | 等第 4 节 | — |
| 4 第 0 步 | 完成 | `4_0_design/` |
| 4 第 1 步 | 关键路径：搜索 4.80 s 中原生计算约 3.05 s、编排与往返约 1.5 s。D8 三处 C++（dev15）：0a 三遍都 25/25 相同；C++ 正运动学重定时中位 −0.09 s；并发检查组在尾部帧因投机检查抢满 CPU 而变慢（规划中位 +0.15 s，尾部 +1.4–3.8 s），保持关。车道三片 SEGMENT / DETACH_TRANSFER / REGION_POINT（dev16–18）：0a 七遍都 25/25 相同；对无干扰基线规划中位 +0.02 / +0.08 / +0.25 s，Python 少的被往返开销抵掉，REGION_POINT 在尾部帧慢 1.6–2.3 s，三片都不打开 | `4_1_step1/`；`tcp_fk_implementation`、`concurrent_native_checks`、`candidate_loop_implementation` |

脚本在 `scripts/`；队列输出在 `outputs/software-gap-20261203/q20261205r2-*`（outputs 不进 git，结论汇总后写回这里，
小的汇总 JSON 复制在各目录与 `measurements/`）。

队列：q20261205r2（ec84e1d）、q20261205r2b（28e56ca）、q20261205r2c（cd4211c，只复测 2.4）、q20261206d（dffb20d，D8，dev15）、q20261206e（9ff6312，SEGMENT，dev16）、q20261206f（091df30，SEG+DT，dev17）、q20261206g（091df30，三片，dev18）。原生检查
`m710_clearance_test` optimized/reference、`check_eco65_single_carton_native.py` 在 ec84e1d、28e56ca 两棵树上都通过
（`measurements/native-checks-*.log`）；定向 pytest 1373 / 1381 通过（`measurements/pytest-*.log`）。
917351e、99cb6c2 之后跑过本轮与 12-03 的测试文件及生命周期相关测试（141 通过）；`test_review_lifecycle.py` 里按时间断言
（< 0.15 s）的 `test_tail_stages_are_transactional_and_bounded[True-flush]` 在机器有负载时偶发失败，空闲时稳定通过。

## 目标表（5.2，2026-12-05 晚）

批首各环节（中位 / p95 / 平均，s）。"—"是那次测量没记平均。

| 环节 | 目标（批首） | 现在 | 来源 |
|---|---|---|---|
| 取帧 | 0.1 | 0.010 | 12-04 假 IO（本轮未重测） |
| 检测 + 分割 | 0.5 | 0.606 / 0.717 / — | 12-04 4c（GPU 推理 0.49 s，模型输入不改） |
| 箱体恢复 | 0.5（与场景合计） | 串行 1.836 / 2.186 / 1.883；4 子进程 1.041 / 1.289 / 1.066（变体里未打开） | 本轮 3.2 |
| 场景 | 同上 | 1.474 / 1.627 / — | 12-04 4f（本轮未改） |
| 规划 | 2.4 | **5.53 / 9.49 / 6.16**（0a）；0f 首箱 5.48 / 9.30 / 6.21 | 本轮 2.10 |
| 执行前检查 + 首段提交 | 0.3 | 0.016 | 12-04 假 IO |
| **批首合计（中位相加）** | **约 3.8** | **约 9.5 s**（箱体恢复并行后约 8.7 s） | 12-04 是 11.7 s |

箱间：现场运动约 66 s/轮盖住了预规划，衔接约 0.03 s（12-04 假 IO + 现在的运动）；预规划本身（0f 第 2 箱，顺序跑）
**6.70 / 7.22 / 6.70 s**（12-04 是 10.09 s 中位）。

平均每箱软件时间（5.2 的算法，0f 变体：25 次批首，22 次批内，共 47 箱）：(25 × 9.5 + 22 × 0.03) / 47 ≈ **5.1 s/箱**
（12-04：25 次批首 + 12 次批内，约 7.9 s/箱）。按平均值算批首约 10.2 s，每箱约 5.4 s。

离 3.8 s 还差约 5.7 s（中位）：规划约 3.1 s（第 4 节），箱体恢复 + 场景约 2.8 s（3.2 剩余部分），检测约 0.1 s（不改模型）。

物理验收 NOT_RUN。
