# 四组连续回放逐层记录

| 箱 | 层/复用 | 起始→目标读数 mm | 升降次数 | 准备墙钟 s | 模拟升降/停稳 s | 运动规划/原预算 s | 结果 |
|---|---|---|---|---|---|---|---|
| 53f19ce0-2-chain-0 | 1/False | 422→472 | 1 | 2.87 | 1.25/3.30 | 5.38/90.00 | PLAN_READY |
| 53f19ce0-2-chain-1 | 2/False | 472→344 | 1 | 3.37 | 3.25/3.30 | 2.58/45.00 | NO_PLAN |
| 53f19ce0-2-chain-2 | 2/True | 344→344 | 0 | 0.42 | 0.00/3.30 | 6.20/45.00 | PLAN_READY |

53f19ce0-2-timeline：ALL_VISIBLE_TARGETS_ATTEMPTED；剩余 [5]。

| 6264ddda-0-chain-0 | 上层/— | 300→300 | 0 | 0.43 | 0.00/3.30 | 9.36/45.00 | PLAN_READY |
| 6264ddda-0-chain-1 | 上层/— | 300→300 | 0 | 0.48 | 0.00/3.30 | 14.93/20.00 | NO_PLAN |

6264ddda-0-timeline：NO_COMPLETE_PLAN_IN_CURRENT_LAYER；剩余 [1, 6, 7]。

| b3107332-1-chain-0 | 1/False | 422→342 | 1 | 3.04 | 2.00/3.30 | 4.90/30.00 | PLAN_READY |
| b3107332-1-chain-1 | 1/True | 342→342 | 0 | 0.51 | 0.00/3.30 | 10.10/10.00 | NO_PLAN |
| b3107332-1-chain-2 | 1/True | 342→342 | 0 | 0.52 | 0.00/3.30 | 4.71/10.00 | PLAN_READY |

b3107332-1-timeline：ALL_VISIBLE_TARGETS_ATTEMPTED；剩余 [0]。

| e324c69d-0-chain-0 | 1/False | 422→639 | 0 | 2.69 | 0.00/1.65 | —/45.00 | NO_PLAN |

e324c69d-0-timeline：LAYER_PREPARATION_REJECTED；剩余 [0, 1, 3, 7, 8]。

