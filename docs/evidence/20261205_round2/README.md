# 软件间隙第二轮（2026-12-05）证据索引

任务书：`task_eco65_software_gap_round2_20261205.md`。用户决定 D1–D7 见 AGENTS.md 顶部。

| 项 | 状态 | 证据 / 开关 |
|---|---|---|
| 0 决定记录、D1 测试 | 完成 | AGENTS.md；`tests/test_software_gap_round2_20261205.py::test_d1_gate_after_grip_confirmation` |
| 2.1 箱间复核判据 | 完成 | `2_1_recheck/`（真实帧对 3、合成取走 18 帧） |
| 2.2 过期重规划后复核 | 完成 | 单测 |
| 2.3 落点包络未知 | 完成 | 单测 |
| 2.4 只记录审计 / 进程池 | 完成，测量中 | `record_only_audits.worker`、`preplan_pool_handback`；队列 2_4、2_4-handback |
| 2.5 小问题 | 完成 | 单测 |
| 2.6 原生库启动检查 | 完成 | 字段 `native_libraries`；单测 |
| 2.7 外拉补抬方向 | 完成，测量中 | `detach_outward_rise`；队列 0f-rise vs d427299 |
| 2.8 面朝方向 | 完成 | `facing_deviation_deg`；通道 [−0.210, 0.497] |
| 2.9 5c/作业缓存 | 完成 | 单测 |
| 2.10 新变体 | 完成，0a/0f 测量中 | `2_10_variant/` |
| 3.1 记账 | 完成（搜索前分项待 0a） | `3_1_digest/`、`plan_digest_implementation` |
| 3.2 箱体恢复 + 场景 | 箱体恢复并行完成，逐位核对排队；场景未做 | `box_recovery_processes`；队列 b 3_2 |
| 3.3 尾部 | 完成 | `3_3_tails/`、`release_region_screen_order` |
| 3.4 逆解墙钟 | 清单完成，确定性 0a 排队 | `3_4_ik_wallclock/`、`deterministic_search` |
| 3.5 暖启动 | 开关完成，0f 排队 | `release_region_warm_start`（只测量） |
| 3.6 快速档 | 等第 4 节 | — |
| 4 第 0 步 | 完成 | `4_0_design/` |
| 4 第 1 步起 | 未开始 | — |

脚本在 `scripts/`；队列输出在 `outputs/software-gap-20261203/q20261205r2-*`（outputs 不进 git，结论汇总后写回这里）。
物理验收 NOT_RUN。
