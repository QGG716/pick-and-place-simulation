# 2026-12-11 吸附失败箱下一轮照常规划；箱间深度复核放宽（开关）

用户 2026-12-11，现场作业 5d1d12cc（树 20261210-0ad9b02，真空泵没开，每次吸附都失败）之后：
"一是大臂门可以适当放开，二是刚刚的第一轮，吸盘没有对准箱面，三是抓取失败是正常的，'箱间深度复核'是不是太严格了，
四是'本次作业吸附失败过'，这条取消，失败箱子仍然要进下一轮的规划"。

本目录做了三、四两条（显式开关，不写 = 不变）；一、二两条只做了分析，等用户回答。

## 四：`continuous_job.grip_failed_target` 新模式 `SEARCHED_AGAIN_NEXT_OBSERVATION`

- 批内跟 SKIP_REST_OF_JOB 一样：失败箱留在箱堆上（照观测的样子当障碍），同一帧的下一只箱子带着它重新规划，再做箱间复核。
- 下一次观测起，失败箱照常排进搜索顺序，不再记为 GRIP_FAILED_EARLIER_IN_JOB，也不会出现 ONLY_GRIP_FAILED_TARGETS_LEFT。
- 连续 3 轮吸附失败仍然结束作业（GRIP_FAILED_REPEATEDLY），批内也一样。
- 记录：轮记录 `grip_failed_target.searched_again = NEXT_OBSERVATION`，事件 `grip_failed_target_kept_for_this_batch`。

## 三：`continuous_job.batch.recheck_tolerance {mode: MASK_EDGE_BAND_AND_SPECKLE, target_edge_band_px 7, coherent_pixels 30}`

作业 5d1d12cc 第 1 批的复核失败（预规划 705a7f39，`batch-recheck-failure.npz`，头帧 = 第 1 轮观测 5fa11d10）：

| 项 | 原规则 | 实测 | 放宽后 |
|---|---|---|---|
| 下一箱没动（左箱，28431 像素） | >4 mm 的像素 ≤5 % | 7.5 %，几乎全在轮廓上；深度差中位 0.0 mm | 去掉 7 px 边带后判 21553 像素：PASS（复核帧和第 2 轮观测帧都过） |
| 掠过空间无新点 | 连通 ≥9 px 即失败 | 左箱左下角 12 px（25 个新像素），607 对 611 mm，即 4 mm 噪声 | 连通 ≥30 px 才失败：PASS |

- 边带只从"下一箱没动"这一项里去掉；4 mm、5 %、颜色、95 % 覆盖不变。
- 新点仍按 4 mm、已取空间、掠过体素判；只把连通面积门槛从 9 px 提到 30 px（0.6 m 处约 5 × 5 mm）。
- 7 px / 30 px 是实施者取的值。整只箱子后退 10 mm 仍失败（单元测试）。

## 变体

`outputs/workbench/single_carton.field_obsR_20261211_grip_retry.json` = `_20261210_side_step` + 上面两个开关（`make_variant.py`，
只改这两项，脚本里检查），配 dev21。

## 一、二：只分析，没改

- 一（大臂门）：右箱（帧 e02477c8 的 0 号箱，y +0.124 m，离右挡板内面 y +0.210 m 约 2 cm）的预规划 7dca68cd / d605cc6f 都报
  UPPER_ARM_GATE。过门的逆解分支（大臂离竖直约 26°）在接近终点 link_3 压进右挡板 layout_part_341；另一个分支离竖直 117.05°（肘朝下）。
  门从 45° 放到 60–90° 对这只箱子没有作用，要放到 ≥118° 才会去试肘朝下的分支。门值在 `posture_preference.upper_arm_max_from_vertical_deg`。
- 二（吸盘没对准）：第 1 轮按计划执行。实测面上 9 个吸盘密封，余量 3.57 mm。吸盘阵列是故意偏的：
  - 往上 21.5 mm：MOST_CUPS_ON_FACE，三排密封居中，最上一排悬空；
  - 往右（+Y）12.5 mm：LATERAL_TOWARD_ROBOT_MAX，横向只剩约 3.6 mm 余量。
  所以感知或外参的几毫米误差就会显出没对准。可选：横向居中，两边各约 16 mm 余量。这要改 11-28 的代码默认，等用户确认偏的方向。

## 测试

- `tests/test_grip_retry_recheck_20261211.py`（10 个）：开关校验；失败箱下次观测照常搜索；批内仍带着它规划；连续 3 次失败仍结束；
  边带只放过轮廓噪声，整箱后退仍失败；30 px 门槛；不开开关记录不变。
- 同时跑了 `test_grip_failed_skip_right_tie_20261207.py`、`test_batch_taken_presence_20261207.py`、`test_continuous_job.py`、
  `test_direct_next_edge_align_20261209.py`、`test_software_gap_20261203.py`、`test_software_gap_round2_20261205.py`（跳过 fake-IO）：
  231 个通过，1 个失败：`test_parallel_box_recovery_returns_the_serial_boxes_in_order`。它的替身进程池没跟上 12-09 给
  `perception.py` 加的 `options` 参数，跟这次改动无关。

## 未运行 / 未验证

- fake-IO 作业和离线重放：现场界面开着（不做重负载），等关掉界面再跑帧 95dddafb、e02477c8。
- 现场树没建；真机 NOT_RUN。
