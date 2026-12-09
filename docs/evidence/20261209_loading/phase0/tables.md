# 阶段 0 逐项表格（自动生成：scripts/p0_tables.py）

数值全部是 STEP 设计几何（纵带水平的升降状态）+ 现场变体 field_merge 的规划设置下的原生逆解 / 碰撞结果，不是现场实测。

## 1. 取箱位（3.2 第 1 项）

| 前端面 x | 箱中心 (x, y, z) | 箱顶中心到 J1 轴 r | 朝向 | W | 预接触 | 接触 | 上提 | 同一分支最大关节跳变 ° | 进入取箱区的部件 |
|---|---|---|---|---|---|---|---|---|---|
| -0.1887 | -0.101, -0.293, +0.099 | 0.310 | tool_x_plus_X | OK | OK | OK | OK | 14.96 | W: link_2; precontact: 无; contact: tool; lift: 无 |
| -0.1887 | -0.101, -0.293, +0.099 | 0.310 | tool_x_minus_X | OK | OK | OK | OK | 14.96 | W: link_2; precontact: 无; contact: tool; lift: 无 |
| -0.1387 | -0.051, -0.293, +0.099 | 0.297 | tool_x_plus_X | OK | OK | OK | OK | 15.14 | W: 无; precontact: 无; contact: tool; lift: 无 |
| -0.1387 | -0.051, -0.293, +0.099 | 0.297 | tool_x_minus_X | OK | OK | OK | OK | 15.14 | W: 无; precontact: 无; contact: tool; lift: 无 |
| -0.0887 | -0.001, -0.293, +0.099 | 0.293 | tool_x_plus_X | OK | OK | OK | OK | 15.19 | W: 无; precontact: 无; contact: tool; lift: 无 |
| -0.0887 | -0.001, -0.293, +0.099 | 0.293 | tool_x_minus_X | OK | OK | OK | OK | 15.19 | W: 无; precontact: 无; contact: tool; lift: 无 |
| -0.0387 | +0.049, -0.293, +0.099 | 0.297 | tool_x_plus_X | OK | OK | OK | OK | 15.14 | W: 无; precontact: 无; contact: tool; lift: 无 |
| -0.0387 | +0.049, -0.293, +0.099 | 0.297 | tool_x_minus_X | OK | OK | OK | OK | 15.14 | W: 无; precontact: 无; contact: tool; lift: 无 |
| +0.0113 | +0.099, -0.293, +0.099 | 0.309 | tool_x_plus_X | OK | OK | OK | OK | 14.98 | W: 无; precontact: 无; contact: tool; lift: 无 |
| +0.0113 | +0.099, -0.293, +0.099 | 0.309 | tool_x_minus_X | OK | OK | OK | OK | 14.98 | W: 无; precontact: 无; contact: tool; lift: 无 |
| +0.0613 | +0.149, -0.293, +0.099 | 0.329 | tool_x_plus_X | OK | OK | OK | OK | 14.7 | W: 无; precontact: 无; contact: tool; lift: 无 |
| +0.0613 | +0.149, -0.293, +0.099 | 0.329 | tool_x_minus_X | OK | OK | OK | OK | 14.7 | W: 无; precontact: 无; contact: tool; lift: 无 |
| +0.1113 | +0.199, -0.293, +0.099 | 0.354 | tool_x_plus_X | OK | OK | OK | OK | 14.37 | W: 无; precontact: 无; contact: tool; lift: 无 |
| +0.1113 | +0.199, -0.293, +0.099 | 0.354 | tool_x_minus_X | OK | OK | OK | OK | 14.37 | W: 无; precontact: 无; contact: tool; lift: 无 |
| +0.1613 | +0.249, -0.293, +0.099 | 0.384 | tool_x_plus_X | OK | OK | OK | OK | 14.49 | W: 无; precontact: 无; contact: tool; lift: 无 |
| +0.1613 | +0.249, -0.293, +0.099 | 0.384 | tool_x_minus_X | OK | OK | OK | OK | 14.49 | W: 无; precontact: 无; contact: tool; lift: 无 |
| +0.2113 | +0.299, -0.293, +0.099 | 0.418 | tool_x_plus_X | OK | OK | OK | OK | 14.45 | W: 无; precontact: 无; contact: tool; lift: 无 |
| +0.2113 | +0.299, -0.293, +0.099 | 0.418 | tool_x_minus_X | OK | OK | OK | OK | 14.45 | W: 无; precontact: 无; contact: tool; lift: 无 |

## 2. 吸具与箱顶面（3.2 第 2 项）

- 吸盘中心（TCP 系，mm）：x ∈ {±22.5, ±67.5}，y ∈ {0, ±45}；唇口外半径 20.56 mm；密封判据 {'mode': 'CENTRE_OPENING', 'opening_radius_mm': 3.0, 'edge_margin_mm': 3.0}。
- 居中抓取时唇口超出箱边：沿 175 方向 0.6 mm，沿 133 方向 -0.9 mm（负数 = 在边内）。
- 吸具本体（规划模型里的全部吸具凸体，已去掉 part_001 / part_026）在 TCP 系：x -109.0…90.0 mm，y -66.4…86.1 mm，z -142.8…-0.0 mm。

| 朝向 | 居中时通气孔在面上 | 12 个都在面上的最大停位误差 +x / −x / +y / −y（mm） | 斜向 | 本体超出箱投影 +x / −x / +y / −y（mm，箱坐标） |
|---|---|---|---|---|
| A_tool_x_along_carton_x | 12/12 | 14.0 / 14.0 / 15.5 / 15.5 | 19.5 | 2.5 / 21.5 / 19.6 / -0.1 |
| B_tool_x_against_carton_x | 12/12 | 14.0 / 14.0 / 15.5 / 15.5 | 19.5 | 21.5 / 2.5 / -0.1 / 19.6 |

## 3. 吸具朝下的可达性（3.2 第 3 项）

### 3a. 沿 base −X 射线（y = 0）的最远 r

| TCP z (m) | 任务书 3.1 运动学上限 r | 本工程逆解（任意分支）r | 加姿态门 r | 加姿态门 + STEP 碰撞 r |
|---|---|---|---|---|
| -0.25 | 0.661 | 0.660 | — | — |
| -0.20 | 0.678 | 0.670 | — | — |
| -0.15 | 0.690 | 0.690 | — | — |
| -0.10 | 0.697 | 0.690 | 0.460 | — |
| -0.05 | 0.698 | 0.690 | 0.540 | — |
| -0.00 | 0.695 | 0.690 | 0.580 | 0.580 |
| +0.05 | 0.686 | 0.680 | 0.610 | 0.610 |
| +0.10 | 0.672 | 0.670 | 0.620 | 0.620 |
| +0.15 | 0.652 | 0.650 | 0.620 | 0.620 |
| +0.20 | 0.626 | 0.620 | 0.610 | 0.610 |
| +0.25 | 0.591 | 0.590 | 0.580 | 0.580 |
| +0.30 | 0.546 | 0.540 | 0.540 | 0.540 |
| +0.35 | 0.486 | 0.480 | 0.480 | 0.480 |
| +0.40 | 0.397 | 0.390 | 0.390 | 0.390 |
| +0.45 | — | — | — | — |

### 3b. 机械臂 −X 前方网格（空吸具，逆解 + 姿态门 + STEP 静态层与工作空间边界碰撞）


**吸具 x 沿 base ±X（箱长边沿 X）**：每格 = 该列 y 上能放的最远 x（最 −X），两种 180° 朝向取并集；— = 这一列没有可达点（x ≤ −0.30 范围内）

| y \ TCP z | -0.10 | -0.05 | +0.00 | +0.05 | +0.10 | +0.15 | +0.20 | +0.25 | +0.30 | +0.35 | +0.40 | +0.45 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| -0.48 | — | — | — | — | — | — | — | — | — | — | — | — |
| -0.45 | — | — | — | — | — | — | — | — | — | — | — | — |
| -0.42 | — | — | — | -0.44 | -0.44 | -0.44 | -0.44 | -0.40 | -0.34 | — | — | — |
| -0.39 | — | — | — | -0.46 | -0.48 | -0.48 | -0.46 | -0.42 | -0.38 | — | — | — |
| -0.36 | — | — | — | -0.48 | -0.50 | -0.50 | -0.48 | -0.46 | -0.40 | -0.32 | — | — |
| -0.33 | — | — | — | -0.50 | -0.52 | -0.52 | -0.50 | -0.48 | -0.42 | -0.34 | — | — |
| -0.30 | — | — | — | -0.52 | -0.54 | -0.54 | -0.52 | -0.50 | -0.44 | -0.38 | — | — |
| -0.27 | — | — | — | -0.54 | -0.54 | -0.54 | -0.54 | -0.52 | -0.46 | -0.40 | — | — |
| -0.24 | — | — | — | -0.56 | -0.56 | -0.56 | -0.56 | -0.52 | -0.48 | -0.42 | -0.30 | — |
| -0.21 | — | — | — | -0.56 | -0.58 | -0.58 | -0.56 | -0.54 | -0.50 | -0.42 | -0.32 | — |
| -0.18 | — | — | — | -0.58 | -0.58 | -0.58 | -0.58 | -0.54 | -0.50 | -0.44 | -0.34 | — |
| -0.15 | — | — | — | -0.58 | -0.60 | -0.60 | -0.58 | -0.56 | -0.52 | -0.46 | -0.36 | — |
| -0.12 | — | — | — | -0.58 | -0.60 | -0.60 | -0.58 | -0.56 | -0.52 | -0.46 | -0.36 | — |
| -0.09 | — | — | -0.58 | -0.60 | -0.60 | -0.60 | -0.60 | -0.58 | -0.52 | -0.46 | -0.38 | — |
| -0.06 | — | — | -0.58 | -0.60 | -0.60 | -0.60 | -0.60 | -0.58 | -0.54 | -0.48 | -0.38 | — |
| -0.03 | — | — | -0.58 | -0.60 | -0.62 | -0.62 | -0.60 | -0.58 | -0.54 | -0.48 | -0.38 | — |
| +0.00 | — | — | -0.58 | -0.60 | -0.62 | -0.62 | -0.60 | -0.58 | -0.54 | -0.48 | -0.38 | — |
| +0.03 | — | — | -0.58 | -0.60 | -0.62 | -0.62 | -0.60 | -0.58 | -0.54 | -0.48 | -0.38 | — |
| +0.06 | — | — | -0.58 | -0.60 | -0.60 | -0.60 | -0.60 | -0.58 | -0.54 | -0.48 | -0.38 | — |
| +0.09 | — | — | -0.58 | -0.60 | -0.60 | -0.60 | -0.60 | -0.58 | -0.52 | -0.46 | -0.38 | — |
| +0.12 | — | — | -0.56 | -0.58 | -0.60 | -0.60 | -0.58 | -0.56 | -0.52 | -0.46 | -0.36 | — |
| +0.15 | — | — | — | — | — | — | — | — | — | — | — | — |
| +0.18 | — | — | — | — | — | — | — | — | — | — | — | — |

| TCP z | 可达点离 J1 轴 r 范围 | 碰撞最多的配对（次数） |
|---|---|---|
| -0.10 | — | part_000/site_layout_layout_part_030 (70); part_000/site_layout_layout_part_499 (48); part_000/site_layout_layout_part_122 (36) |
| -0.05 | — | part_000/site_layout_layout_part_155 (156); part_000/site_layout_layout_part_056 (98); part_000/site_layout_layout_part_187 (56) |
| +0.00 | 0.560–0.587 | part_002_lip/site_layout_layout_part_155 (198); part_002_lip/site_layout_layout_part_187 (133); link_3/site_layout_layout_part_341 (46) |
| +0.05 | 0.300–0.609 | link_3/site_layout_layout_part_341 (50); part_000/site_layout_layout_part_072 (12); part_000/site_layout_layout_part_341 (10) |
| +0.10 | 0.300–0.621 | link_3/site_layout_layout_part_341 (52); part_000/site_layout_layout_part_072 (14); link_5/site_layout_layout_part_072 (10) |
| +0.15 | 0.300–0.621 | link_3/site_layout_layout_part_341 (52); part_000/site_layout_layout_part_072 (14); link_5/site_layout_layout_part_072 (10) |
| +0.20 | 0.300–0.609 | link_3/site_layout_layout_part_341 (50); part_000/site_layout_layout_part_072 (12); part_000/site_layout_layout_part_341 (10) |
| +0.25 | 0.300–0.587 | link_3/site_layout_layout_part_341 (44); part_000/site_layout_layout_part_341 (10); part_000/site_layout_layout_part_072 (8) |
| +0.30 | 0.300–0.545 | link_3/site_layout_layout_part_341 (36); part_000/site_layout_layout_part_341 (10); part_027/site_layout_layout_part_072 (3) |
| +0.35 | 0.300–0.484 | link_3/site_layout_layout_part_341 (24); part_000/site_layout_layout_part_341 (9) |
| +0.40 | 0.300–0.391 | part_000/site_layout_layout_part_341 (8); link_3/site_layout_layout_part_341 (6); link_2/part_024_lip (4) |
| +0.45 | — | — |

**吸具 x 沿 base ±Y（箱长边沿 Y）**：每格 = 该列 y 上能放的最远 x（最 −X），两种 180° 朝向取并集；— = 这一列没有可达点（x ≤ −0.30 范围内）

| y \ TCP z | -0.10 | -0.05 | +0.00 | +0.05 | +0.10 | +0.15 | +0.20 | +0.25 | +0.30 | +0.35 | +0.40 | +0.45 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| -0.48 | — | — | — | — | — | — | — | — | — | — | — | — |
| -0.45 | — | — | — | — | — | — | — | — | — | — | — | — |
| -0.42 | — | — | — | — | — | — | — | — | — | — | — | — |
| -0.39 | — | — | — | -0.46 | -0.48 | -0.48 | -0.46 | -0.42 | -0.38 | — | — | — |
| -0.36 | — | — | — | -0.48 | -0.50 | -0.50 | -0.48 | -0.46 | -0.40 | -0.32 | — | — |
| -0.33 | — | — | — | -0.50 | -0.52 | -0.52 | -0.50 | -0.48 | -0.42 | -0.34 | — | — |
| -0.30 | — | — | — | -0.52 | -0.54 | -0.54 | -0.52 | -0.50 | -0.44 | -0.38 | — | — |
| -0.27 | — | — | — | -0.54 | -0.54 | -0.54 | -0.54 | -0.52 | -0.46 | -0.40 | — | — |
| -0.24 | — | — | — | -0.56 | -0.56 | -0.56 | -0.56 | -0.52 | -0.48 | -0.42 | -0.30 | — |
| -0.21 | — | — | — | -0.56 | -0.58 | -0.58 | -0.56 | -0.54 | -0.50 | -0.42 | -0.32 | — |
| -0.18 | — | — | -0.56 | -0.58 | -0.58 | -0.58 | -0.58 | -0.54 | -0.50 | -0.44 | -0.34 | — |
| -0.15 | — | — | -0.56 | -0.58 | -0.60 | -0.60 | -0.58 | -0.56 | -0.52 | -0.46 | -0.36 | — |
| -0.12 | — | — | -0.56 | -0.58 | -0.60 | -0.60 | -0.58 | -0.56 | -0.52 | -0.46 | -0.36 | — |
| -0.09 | — | — | -0.58 | -0.60 | -0.60 | -0.60 | -0.60 | -0.58 | -0.52 | -0.46 | -0.38 | — |
| -0.06 | — | — | -0.58 | -0.60 | -0.60 | -0.60 | -0.60 | -0.58 | -0.54 | -0.48 | -0.38 | — |
| -0.03 | — | — | -0.58 | -0.60 | -0.62 | -0.62 | -0.60 | -0.58 | -0.54 | -0.48 | -0.38 | — |
| +0.00 | — | — | -0.58 | -0.60 | -0.62 | -0.62 | -0.60 | -0.58 | -0.54 | -0.48 | -0.38 | — |
| +0.03 | — | — | -0.58 | -0.60 | -0.62 | -0.62 | -0.60 | -0.58 | -0.54 | -0.48 | -0.38 | — |
| +0.06 | — | — | -0.58 | -0.60 | -0.60 | -0.60 | -0.60 | -0.58 | -0.54 | -0.48 | -0.38 | — |
| +0.09 | — | — | -0.58 | -0.60 | -0.60 | -0.60 | -0.60 | -0.58 | -0.52 | -0.46 | -0.38 | — |
| +0.12 | — | — | — | — | — | — | — | — | — | — | — | — |
| +0.15 | — | — | — | — | — | — | — | — | — | — | — | — |
| +0.18 | — | — | — | — | — | — | — | — | — | — | — | — |

| TCP z | 可达点离 J1 轴 r 范围 | 碰撞最多的配对（次数） |
|---|---|---|
| -0.10 | — | part_000/site_layout_layout_part_030 (95); part_000/site_layout_layout_part_499 (56); link_3/site_layout_layout_part_341 (22) |
| -0.05 | — | part_000/site_layout_layout_part_155 (146); part_000/site_layout_layout_part_056 (84); part_000/site_layout_layout_part_005 (56) |
| +0.00 | 0.540–0.588 | part_002_lip/site_layout_layout_part_155 (168); part_002_lip/site_layout_layout_part_187 (146); link_3/site_layout_layout_part_341 (46) |
| +0.05 | 0.300–0.609 | link_3/site_layout_layout_part_341 (51); part_000/site_layout_layout_part_341 (39); part_000/site_layout_layout_part_072 (28) |
| +0.10 | 0.300–0.621 | link_3/site_layout_layout_part_341 (52); part_000/site_layout_layout_part_341 (42); part_000/site_layout_layout_part_072 (30) |
| +0.15 | 0.300–0.621 | link_3/site_layout_layout_part_341 (52); part_000/site_layout_layout_part_341 (42); part_000/site_layout_layout_part_072 (30) |
| +0.20 | 0.300–0.609 | link_3/site_layout_layout_part_341 (50); part_000/site_layout_layout_part_341 (40); part_000/site_layout_layout_part_072 (28) |
| +0.25 | 0.300–0.587 | link_3/site_layout_layout_part_341 (44); part_000/site_layout_layout_part_341 (38); part_000/site_layout_layout_part_072 (20) |
| +0.30 | 0.300–0.545 | link_3/site_layout_layout_part_341 (34); part_000/site_layout_layout_part_341 (31); part_000/site_layout_layout_part_072 (8) |
| +0.35 | 0.300–0.484 | part_000/site_layout_layout_part_341 (26); link_3/site_layout_layout_part_341 (23); link_2/part_018_lip (1) |
| +0.40 | 0.300–0.391 | part_000/site_layout_layout_part_341 (16); link_3/site_layout_layout_part_341 (6); link_2/part_012_lip (2) |
| +0.45 | — | — |

## 4. 槽位表（3.2 第 4 项）

### BEYOND_LIFT_TOP_long_edge_along_Y

区域 `BEYOND_LIFT_TOP`，箱长边沿 Y，最近一面墙前面 x -0.4976（lift top -X edge -0.4876 (turning belt frame) minus gap_wall），列中心 y：+0.1122, -0.0728, -0.2578（从 +Y 侧开始）

| 序号 | 墙（0=最近） | 层 | 列 | 箱中心 (x, y, z) | 箱顶 z | r | 释放位 A/B | 竖放 | 推放 | 释放后上提 | 携箱离布局 | 原因码 | 不加姿态门：释放/竖放/推放 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 2 | 1 | 1 | -0.850, +0.112, -0.084 | -0.027 | 0.858 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 1 | 2 | 1 | 2 | -0.850, -0.073, -0.084 | -0.027 | 0.853 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 2 | 2 | 1 | 3 | -0.850, -0.258, -0.084 | -0.027 | 0.888 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 3 | 2 | 2 | 1 | -0.850, +0.112, +0.029 | +0.086 | 0.858 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 4 | 2 | 2 | 2 | -0.850, -0.073, +0.029 | +0.086 | 0.853 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 5 | 2 | 2 | 3 | -0.850, -0.258, +0.029 | +0.086 | 0.888 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 6 | 2 | 3 | 1 | -0.850, +0.112, +0.142 | +0.199 | 0.858 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 7 | 2 | 3 | 2 | -0.850, -0.073, +0.142 | +0.199 | 0.853 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 8 | 2 | 3 | 3 | -0.850, -0.258, +0.142 | +0.199 | 0.888 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 9 | 2 | 4 | 1 | -0.850, +0.112, +0.256 | +0.312 | 0.858 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 10 | 2 | 4 | 2 | -0.850, -0.073, +0.256 | +0.312 | 0.853 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 11 | 2 | 4 | 3 | -0.850, -0.258, +0.256 | +0.312 | 0.888 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 12 | 2 | 5 | 1 | -0.850, +0.112, +0.368 | +0.425 | 0.858 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 13 | 2 | 5 | 2 | -0.850, -0.073, +0.368 | +0.425 | 0.853 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 14 | 2 | 5 | 3 | -0.850, -0.258, +0.368 | +0.425 | 0.888 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 15 | 1 | 1 | 1 | -0.707, +0.112, -0.084 | -0.027 | 0.716 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 16 | 1 | 1 | 2 | -0.707, -0.073, -0.084 | -0.027 | 0.711 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 17 | 1 | 1 | 3 | -0.707, -0.258, -0.084 | -0.027 | 0.753 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 18 | 1 | 2 | 1 | -0.707, +0.112, +0.029 | +0.086 | 0.716 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 19 | 1 | 2 | 2 | -0.707, -0.073, +0.029 | +0.086 | 0.711 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 20 | 1 | 2 | 3 | -0.707, -0.258, +0.029 | +0.086 | 0.753 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 21 | 1 | 3 | 1 | -0.707, +0.112, +0.142 | +0.199 | 0.716 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 22 | 1 | 3 | 2 | -0.707, -0.073, +0.142 | +0.199 | 0.711 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 23 | 1 | 3 | 3 | -0.707, -0.258, +0.142 | +0.199 | 0.753 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 24 | 1 | 4 | 1 | -0.707, +0.112, +0.256 | +0.312 | 0.716 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 25 | 1 | 4 | 2 | -0.707, -0.073, +0.256 | +0.312 | 0.711 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 26 | 1 | 4 | 3 | -0.707, -0.258, +0.256 | +0.312 | 0.753 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 27 | 1 | 5 | 1 | -0.707, +0.112, +0.368 | +0.425 | 0.716 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 28 | 1 | 5 | 2 | -0.707, -0.073, +0.368 | +0.425 | 0.711 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 29 | 1 | 5 | 3 | -0.707, -0.258, +0.368 | +0.425 | 0.753 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 30 | 0 | 1 | 1 | -0.564, +0.112, -0.084 | -0.027 | 0.575 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:BELOW_MINIMUM | SLOT_UNREACHABLE | A / A / ✗ |
| 31 | 0 | 1 | 2 | -0.564, -0.073, -0.084 | -0.027 | 0.569 | A:OK/B:COLLISION | A:✓ | A:✗ | A:✓ | A:MINIMUM_ONLY | PUSH_BLOCKED | A / A / ✗ |
| 32 | 0 | 1 | 3 | -0.564, -0.258, -0.084 | -0.027 | 0.620 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:MINIMUM_ONLY | SLOT_UNREACHABLE | A / A / ✗ |
| 33 | 0 | 2 | 1 | -0.564, +0.112, +0.029 | +0.086 | 0.575 | A:OK/B:COLLISION | A:✓ | A:✗ | A:✓ | A:BELOW_MINIMUM | PUSH_BLOCKED | A / A / ✗ |
| 34 | 0 | 2 | 2 | -0.564, -0.073, +0.029 | +0.086 | 0.569 | A:OK/B:COLLISION | A:✓ | A:✗ | A:✓ | A:BELOW_MINIMUM | PUSH_BLOCKED | A / A / ✗ |
| 35 | 0 | 2 | 3 | -0.564, -0.258, +0.029 | +0.086 | 0.620 | A:OK/B:COLLISION | A:✗ | A:✗ | A:✓ | A:BELOW_MINIMUM | NO_HEADROOM_AND_PUSH_BLOCKED | A / ✗ / ✗ |
| 36 | 0 | 3 | 1 | -0.564, +0.112, +0.142 | +0.199 | 0.575 | A:OK/B:COLLISION | A:✗ | A:✓ | A:✓ | A:BELOW_MINIMUM | NO_HEADROOM | A / ✗ / A |
| 37 | 0 | 3 | 2 | -0.564, -0.073, +0.142 | +0.199 | 0.569 | A:OK/B:COLLISION | A:✗ | A:✓ | A:✓ | A:PREFERRED | NO_HEADROOM | A / ✗ / A |
| 38 | 0 | 3 | 3 | -0.564, -0.258, +0.142 | +0.199 | 0.620 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:PREFERRED | SLOT_UNREACHABLE | A / ✗ / ✗ |
| 39 | 0 | 4 | 1 | -0.564, +0.112, +0.256 | +0.312 | 0.575 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 40 | 0 | 4 | 2 | -0.564, -0.073, +0.256 | +0.312 | 0.569 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 41 | 0 | 4 | 3 | -0.564, -0.258, +0.256 | +0.312 | 0.620 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 42 | 0 | 5 | 1 | -0.564, +0.112, +0.368 | +0.425 | 0.575 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 43 | 0 | 5 | 2 | -0.564, -0.073, +0.368 | +0.425 | 0.569 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 44 | 0 | 5 | 3 | -0.564, -0.258, +0.368 | +0.425 | 0.620 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |

### BEYOND_LIFT_TOP_long_edge_along_X

区域 `BEYOND_LIFT_TOP`，箱长边沿 X，最近一面墙前面 x -0.4976（lift top -X edge -0.4876 (turning belt frame) minus gap_wall），列中心 y：+0.1332, -0.0098, -0.1528, -0.2958（从 +Y 侧开始）

| 序号 | 墙（0=最近） | 层 | 列 | 箱中心 (x, y, z) | 箱顶 z | r | 释放位 A/B | 竖放 | 推放 | 释放后上提 | 携箱离布局 | 原因码 | 不加姿态门：释放/竖放/推放 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 2 | 1 | 1 | -0.955, +0.133, -0.084 | -0.027 | 0.964 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 1 | 2 | 1 | 2 | -0.955, -0.010, -0.084 | -0.027 | 0.955 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 2 | 2 | 1 | 3 | -0.955, -0.153, -0.084 | -0.027 | 0.967 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 3 | 2 | 1 | 4 | -0.955, -0.296, -0.084 | -0.027 | 1.000 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 4 | 2 | 2 | 1 | -0.955, +0.133, +0.029 | +0.086 | 0.964 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 5 | 2 | 2 | 2 | -0.955, -0.010, +0.029 | +0.086 | 0.955 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 6 | 2 | 2 | 3 | -0.955, -0.153, +0.029 | +0.086 | 0.967 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 7 | 2 | 2 | 4 | -0.955, -0.296, +0.029 | +0.086 | 1.000 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 8 | 2 | 3 | 1 | -0.955, +0.133, +0.142 | +0.199 | 0.964 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 9 | 2 | 3 | 2 | -0.955, -0.010, +0.142 | +0.199 | 0.955 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 10 | 2 | 3 | 3 | -0.955, -0.153, +0.142 | +0.199 | 0.967 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 11 | 2 | 3 | 4 | -0.955, -0.296, +0.142 | +0.199 | 1.000 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 12 | 2 | 4 | 1 | -0.955, +0.133, +0.256 | +0.312 | 0.964 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 13 | 2 | 4 | 2 | -0.955, -0.010, +0.256 | +0.312 | 0.955 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 14 | 2 | 4 | 3 | -0.955, -0.153, +0.256 | +0.312 | 0.967 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 15 | 2 | 4 | 4 | -0.955, -0.296, +0.256 | +0.312 | 1.000 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 16 | 2 | 5 | 1 | -0.955, +0.133, +0.368 | +0.425 | 0.964 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 17 | 2 | 5 | 2 | -0.955, -0.010, +0.368 | +0.425 | 0.955 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 18 | 2 | 5 | 3 | -0.955, -0.153, +0.368 | +0.425 | 0.967 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 19 | 2 | 5 | 4 | -0.955, -0.296, +0.368 | +0.425 | 1.000 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 20 | 1 | 1 | 1 | -0.770, +0.133, -0.084 | -0.027 | 0.781 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 21 | 1 | 1 | 2 | -0.770, -0.010, -0.084 | -0.027 | 0.770 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 22 | 1 | 1 | 3 | -0.770, -0.153, -0.084 | -0.027 | 0.785 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 23 | 1 | 1 | 4 | -0.770, -0.296, -0.084 | -0.027 | 0.825 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 24 | 1 | 2 | 1 | -0.770, +0.133, +0.029 | +0.086 | 0.781 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 25 | 1 | 2 | 2 | -0.770, -0.010, +0.029 | +0.086 | 0.770 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 26 | 1 | 2 | 3 | -0.770, -0.153, +0.029 | +0.086 | 0.785 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 27 | 1 | 2 | 4 | -0.770, -0.296, +0.029 | +0.086 | 0.825 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 28 | 1 | 3 | 1 | -0.770, +0.133, +0.142 | +0.199 | 0.781 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 29 | 1 | 3 | 2 | -0.770, -0.010, +0.142 | +0.199 | 0.770 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 30 | 1 | 3 | 3 | -0.770, -0.153, +0.142 | +0.199 | 0.785 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 31 | 1 | 3 | 4 | -0.770, -0.296, +0.142 | +0.199 | 0.825 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 32 | 1 | 4 | 1 | -0.770, +0.133, +0.256 | +0.312 | 0.781 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 33 | 1 | 4 | 2 | -0.770, -0.010, +0.256 | +0.312 | 0.770 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 34 | 1 | 4 | 3 | -0.770, -0.153, +0.256 | +0.312 | 0.785 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 35 | 1 | 4 | 4 | -0.770, -0.296, +0.256 | +0.312 | 0.825 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 36 | 1 | 5 | 1 | -0.770, +0.133, +0.368 | +0.425 | 0.781 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 37 | 1 | 5 | 2 | -0.770, -0.010, +0.368 | +0.425 | 0.770 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 38 | 1 | 5 | 3 | -0.770, -0.153, +0.368 | +0.425 | 0.785 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 39 | 1 | 5 | 4 | -0.770, -0.296, +0.368 | +0.425 | 0.825 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 40 | 0 | 1 | 1 | -0.585, +0.133, -0.084 | -0.027 | 0.600 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 41 | 0 | 1 | 2 | -0.585, -0.010, -0.084 | -0.027 | 0.585 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:MINIMUM_ONLY/B:MINIMUM_ONLY | SLOT_UNREACHABLE | AB / AB / ✗ |
| 42 | 0 | 1 | 3 | -0.585, -0.153, -0.084 | -0.027 | 0.605 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:MINIMUM_ONLY/B:MINIMUM_ONLY | SLOT_UNREACHABLE | AB / AB / ✗ |
| 43 | 0 | 1 | 4 | -0.585, -0.296, -0.084 | -0.027 | 0.656 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:MINIMUM_ONLY/B:MINIMUM_ONLY | SLOT_UNREACHABLE | AB / AB / ✗ |
| 44 | 0 | 2 | 1 | -0.585, +0.133, +0.029 | +0.086 | 0.600 | A:COLLISION/B:COLLISION | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 45 | 0 | 2 | 2 | -0.585, -0.010, +0.029 | +0.086 | 0.585 | A:OK/B:OK | A:✓/B:✓ | A:✗/B:✗ | A:✓/B:✓ | A:PREFERRED/B:PREFERRED | PUSH_BLOCKED | AB / AB / ✗ |
| 46 | 0 | 2 | 3 | -0.585, -0.153, +0.029 | +0.086 | 0.605 | A:OK/B:OK | A:✗/B:✗ | A:✗/B:✗ | A:✓/B:✓ | A:BELOW_MINIMUM/B:BELOW_MINIMUM | NO_HEADROOM_AND_PUSH_BLOCKED | AB / ✗ / ✗ |
| 47 | 0 | 2 | 4 | -0.585, -0.296, +0.029 | +0.086 | 0.656 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:BELOW_MINIMUM/B:BELOW_MINIMUM | SLOT_UNREACHABLE | AB / ✗ / ✗ |
| 48 | 0 | 3 | 1 | -0.585, +0.133, +0.142 | +0.199 | 0.600 | A:COLLISION/B:COLLISION | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 49 | 0 | 3 | 2 | -0.585, -0.010, +0.142 | +0.199 | 0.585 | A:OK/B:OK | A:✗/B:✗ | A:✓/B:✓ | A:✓/B:✓ | A:PREFERRED/B:PREFERRED | NO_HEADROOM | AB / ✗ / AB |
| 50 | 0 | 3 | 3 | -0.585, -0.153, +0.142 | +0.199 | 0.605 | A:OK/B:OK | A:✗/B:✗ | A:✓/B:✓ | A:✗/B:✗ | A:PREFERRED/B:PREFERRED | NO_HEADROOM | AB / ✗ / AB |
| 51 | 0 | 3 | 4 | -0.585, -0.296, +0.142 | +0.199 | 0.656 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 52 | 0 | 4 | 1 | -0.585, +0.133, +0.256 | +0.312 | 0.600 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 53 | 0 | 4 | 2 | -0.585, -0.010, +0.256 | +0.312 | 0.585 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 54 | 0 | 4 | 3 | -0.585, -0.153, +0.256 | +0.312 | 0.605 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 55 | 0 | 4 | 4 | -0.585, -0.296, +0.256 | +0.312 | 0.656 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 56 | 0 | 5 | 1 | -0.585, +0.133, +0.368 | +0.425 | 0.600 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 57 | 0 | 5 | 2 | -0.585, -0.010, +0.368 | +0.425 | 0.585 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 58 | 0 | 5 | 3 | -0.585, -0.153, +0.368 | +0.425 | 0.605 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 59 | 0 | 5 | 4 | -0.585, -0.296, +0.368 | +0.425 | 0.656 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |

### ORIGINAL_STACK_long_edge_along_Y

区域 `ORIGINAL_STACK`，箱长边沿 Y，最近一面墙前面 x -0.6650（12-02 scan.py stack face x -0.665），列中心 y：+0.1122, -0.0728, -0.2578（从 +Y 侧开始）

| 序号 | 墙（0=最近） | 层 | 列 | 箱中心 (x, y, z) | 箱顶 z | r | 释放位 A/B | 竖放 | 推放 | 释放后上提 | 携箱离布局 | 原因码 | 不加姿态门：释放/竖放/推放 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 1 | 1 | 1 | -0.875, +0.112, -0.084 | -0.027 | 0.882 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 1 | 1 | 1 | 2 | -0.875, -0.073, -0.084 | -0.027 | 0.877 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 2 | 1 | 1 | 3 | -0.875, -0.258, -0.084 | -0.027 | 0.912 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 3 | 1 | 2 | 1 | -0.875, +0.112, +0.029 | +0.086 | 0.882 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 4 | 1 | 2 | 2 | -0.875, -0.073, +0.029 | +0.086 | 0.877 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 5 | 1 | 2 | 3 | -0.875, -0.258, +0.029 | +0.086 | 0.912 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 6 | 1 | 3 | 1 | -0.875, +0.112, +0.142 | +0.199 | 0.882 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 7 | 1 | 3 | 2 | -0.875, -0.073, +0.142 | +0.199 | 0.877 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 8 | 1 | 3 | 3 | -0.875, -0.258, +0.142 | +0.199 | 0.912 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 9 | 1 | 4 | 1 | -0.875, +0.112, +0.256 | +0.312 | 0.882 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 10 | 1 | 4 | 2 | -0.875, -0.073, +0.256 | +0.312 | 0.877 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 11 | 1 | 4 | 3 | -0.875, -0.258, +0.256 | +0.312 | 0.912 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 12 | 1 | 5 | 1 | -0.875, +0.112, +0.368 | +0.425 | 0.882 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 13 | 1 | 5 | 2 | -0.875, -0.073, +0.368 | +0.425 | 0.877 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 14 | 1 | 5 | 3 | -0.875, -0.258, +0.368 | +0.425 | 0.912 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 15 | 0 | 1 | 1 | -0.732, +0.112, -0.084 | -0.027 | 0.740 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 16 | 0 | 1 | 2 | -0.732, -0.073, -0.084 | -0.027 | 0.735 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 17 | 0 | 1 | 3 | -0.732, -0.258, -0.084 | -0.027 | 0.776 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 18 | 0 | 2 | 1 | -0.732, +0.112, +0.029 | +0.086 | 0.740 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 19 | 0 | 2 | 2 | -0.732, -0.073, +0.029 | +0.086 | 0.735 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 20 | 0 | 2 | 3 | -0.732, -0.258, +0.029 | +0.086 | 0.776 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 21 | 0 | 3 | 1 | -0.732, +0.112, +0.142 | +0.199 | 0.740 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 22 | 0 | 3 | 2 | -0.732, -0.073, +0.142 | +0.199 | 0.735 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 23 | 0 | 3 | 3 | -0.732, -0.258, +0.142 | +0.199 | 0.776 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 24 | 0 | 4 | 1 | -0.732, +0.112, +0.256 | +0.312 | 0.740 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 25 | 0 | 4 | 2 | -0.732, -0.073, +0.256 | +0.312 | 0.735 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 26 | 0 | 4 | 3 | -0.732, -0.258, +0.256 | +0.312 | 0.776 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 27 | 0 | 5 | 1 | -0.732, +0.112, +0.368 | +0.425 | 0.740 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 28 | 0 | 5 | 2 | -0.732, -0.073, +0.368 | +0.425 | 0.735 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 29 | 0 | 5 | 3 | -0.732, -0.258, +0.368 | +0.425 | 0.776 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |

### ORIGINAL_STACK_long_edge_along_X

区域 `ORIGINAL_STACK`，箱长边沿 X，最近一面墙前面 x -0.6650（12-02 scan.py stack face x -0.665），列中心 y：+0.1332, -0.0098, -0.1528, -0.2958（从 +Y 侧开始）

| 序号 | 墙（0=最近） | 层 | 列 | 箱中心 (x, y, z) | 箱顶 z | r | 释放位 A/B | 竖放 | 推放 | 释放后上提 | 携箱离布局 | 原因码 | 不加姿态门：释放/竖放/推放 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 1 | 1 | 1 | -0.938, +0.133, -0.084 | -0.027 | 0.947 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 1 | 1 | 1 | 2 | -0.938, -0.010, -0.084 | -0.027 | 0.938 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 2 | 1 | 1 | 3 | -0.938, -0.153, -0.084 | -0.027 | 0.950 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 3 | 1 | 1 | 4 | -0.938, -0.296, -0.084 | -0.027 | 0.983 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 4 | 1 | 2 | 1 | -0.938, +0.133, +0.029 | +0.086 | 0.947 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 5 | 1 | 2 | 2 | -0.938, -0.010, +0.029 | +0.086 | 0.938 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 6 | 1 | 2 | 3 | -0.938, -0.153, +0.029 | +0.086 | 0.950 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 7 | 1 | 2 | 4 | -0.938, -0.296, +0.029 | +0.086 | 0.983 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 8 | 1 | 3 | 1 | -0.938, +0.133, +0.142 | +0.199 | 0.947 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 9 | 1 | 3 | 2 | -0.938, -0.010, +0.142 | +0.199 | 0.938 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 10 | 1 | 3 | 3 | -0.938, -0.153, +0.142 | +0.199 | 0.950 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 11 | 1 | 3 | 4 | -0.938, -0.296, +0.142 | +0.199 | 0.983 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 12 | 1 | 4 | 1 | -0.938, +0.133, +0.256 | +0.312 | 0.947 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 13 | 1 | 4 | 2 | -0.938, -0.010, +0.256 | +0.312 | 0.938 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 14 | 1 | 4 | 3 | -0.938, -0.153, +0.256 | +0.312 | 0.950 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 15 | 1 | 4 | 4 | -0.938, -0.296, +0.256 | +0.312 | 0.983 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 16 | 1 | 5 | 1 | -0.938, +0.133, +0.368 | +0.425 | 0.947 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 17 | 1 | 5 | 2 | -0.938, -0.010, +0.368 | +0.425 | 0.938 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 18 | 1 | 5 | 3 | -0.938, -0.153, +0.368 | +0.425 | 0.950 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 19 | 1 | 5 | 4 | -0.938, -0.296, +0.368 | +0.425 | 0.983 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 20 | 0 | 1 | 1 | -0.752, +0.133, -0.084 | -0.027 | 0.764 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 21 | 0 | 1 | 2 | -0.752, -0.010, -0.084 | -0.027 | 0.753 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 22 | 0 | 1 | 3 | -0.752, -0.153, -0.084 | -0.027 | 0.768 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 23 | 0 | 1 | 4 | -0.752, -0.296, -0.084 | -0.027 | 0.808 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 24 | 0 | 2 | 1 | -0.752, +0.133, +0.029 | +0.086 | 0.764 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 25 | 0 | 2 | 2 | -0.752, -0.010, +0.029 | +0.086 | 0.753 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 26 | 0 | 2 | 3 | -0.752, -0.153, +0.029 | +0.086 | 0.768 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 27 | 0 | 2 | 4 | -0.752, -0.296, +0.029 | +0.086 | 0.808 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 28 | 0 | 3 | 1 | -0.752, +0.133, +0.142 | +0.199 | 0.764 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 29 | 0 | 3 | 2 | -0.752, -0.010, +0.142 | +0.199 | 0.753 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 30 | 0 | 3 | 3 | -0.752, -0.153, +0.142 | +0.199 | 0.768 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 31 | 0 | 3 | 4 | -0.752, -0.296, +0.142 | +0.199 | 0.808 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 32 | 0 | 4 | 1 | -0.752, +0.133, +0.256 | +0.312 | 0.764 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 33 | 0 | 4 | 2 | -0.752, -0.010, +0.256 | +0.312 | 0.753 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 34 | 0 | 4 | 3 | -0.752, -0.153, +0.256 | +0.312 | 0.768 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 35 | 0 | 4 | 4 | -0.752, -0.296, +0.256 | +0.312 | 0.808 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 36 | 0 | 5 | 1 | -0.752, +0.133, +0.368 | +0.425 | 0.764 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 37 | 0 | 5 | 2 | -0.752, -0.010, +0.368 | +0.425 | 0.753 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 38 | 0 | 5 | 3 | -0.752, -0.153, +0.368 | +0.425 | 0.768 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 39 | 0 | 5 | 4 | -0.752, -0.296, +0.368 | +0.425 | 0.808 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |

### BEYOND_LIFT_TOP_ONE_WALL_long_edge_along_Y

区域 `BEYOND_LIFT_TOP_ONE_WALL`，箱长边沿 Y，最近一面墙前面 x -0.4976（only the wall next to the lift top (edge -0.4876); no farther wall），列中心 y：+0.1122, -0.0728, -0.2578（从 +Y 侧开始）

| 序号 | 墙（0=最近） | 层 | 列 | 箱中心 (x, y, z) | 箱顶 z | r | 释放位 A/B | 竖放 | 推放 | 释放后上提 | 携箱离布局 | 原因码 | 不加姿态门：释放/竖放/推放 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 0 | 1 | 1 | -0.564, +0.112, -0.084 | -0.027 | 0.575 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:BELOW_MINIMUM/B:BELOW_MINIMUM | SLOT_UNREACHABLE | AB / AB / ✗ |
| 1 | 0 | 1 | 2 | -0.564, -0.073, -0.084 | -0.027 | 0.569 | A:OK/B:OK | A:✓/B:✓ | A:✗/B:✗ | A:✓/B:✓ | A:MINIMUM_ONLY/B:MINIMUM_ONLY | PUSH_BLOCKED | AB / AB / ✗ |
| 2 | 0 | 1 | 3 | -0.564, -0.258, -0.084 | -0.027 | 0.620 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:MINIMUM_ONLY/B:MINIMUM_ONLY | SLOT_UNREACHABLE | AB / AB / ✗ |
| 3 | 0 | 2 | 1 | -0.564, +0.112, +0.029 | +0.086 | 0.575 | A:OK/B:OK | A:✓/B:✓ | A:✗/B:✗ | A:✓/B:✓ | A:BELOW_MINIMUM/B:BELOW_MINIMUM | PUSH_BLOCKED | AB / AB / ✗ |
| 4 | 0 | 2 | 2 | -0.564, -0.073, +0.029 | +0.086 | 0.569 | A:OK/B:OK | A:✓/B:✓ | A:✗/B:✗ | A:✓/B:✓ | A:BELOW_MINIMUM/B:BELOW_MINIMUM | PUSH_BLOCKED | AB / AB / ✗ |
| 5 | 0 | 2 | 3 | -0.564, -0.258, +0.029 | +0.086 | 0.620 | A:OK/B:OK | A:✗/B:✗ | A:✗/B:✗ | A:✓/B:✓ | A:BELOW_MINIMUM/B:BELOW_MINIMUM | NO_HEADROOM_AND_PUSH_BLOCKED | AB / ✗ / ✗ |
| 6 | 0 | 3 | 1 | -0.564, +0.112, +0.142 | +0.199 | 0.575 | A:OK/B:OK | A:✗/B:✗ | A:✓/B:✓ | A:✓/B:✓ | A:BELOW_MINIMUM/B:BELOW_MINIMUM | NO_HEADROOM | AB / ✗ / AB |
| 7 | 0 | 3 | 2 | -0.564, -0.073, +0.142 | +0.199 | 0.569 | A:OK/B:OK | A:✗/B:✗ | A:✓/B:✓ | A:✓/B:✓ | A:PREFERRED/B:PREFERRED | NO_HEADROOM | AB / ✗ / AB |
| 8 | 0 | 3 | 3 | -0.564, -0.258, +0.142 | +0.199 | 0.620 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:PREFERRED/B:PREFERRED | SLOT_UNREACHABLE | AB / ✗ / ✗ |
| 9 | 0 | 4 | 1 | -0.564, +0.112, +0.256 | +0.312 | 0.575 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 10 | 0 | 4 | 2 | -0.564, -0.073, +0.256 | +0.312 | 0.569 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 11 | 0 | 4 | 3 | -0.564, -0.258, +0.256 | +0.312 | 0.620 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 12 | 0 | 5 | 1 | -0.564, +0.112, +0.368 | +0.425 | 0.575 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 13 | 0 | 5 | 2 | -0.564, -0.073, +0.368 | +0.425 | 0.569 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 14 | 0 | 5 | 3 | -0.564, -0.258, +0.368 | +0.425 | 0.620 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |

### BEYOND_LIFT_TOP_ONE_WALL_long_edge_along_X

区域 `BEYOND_LIFT_TOP_ONE_WALL`，箱长边沿 X，最近一面墙前面 x -0.4976（only the wall next to the lift top (edge -0.4876); no farther wall），列中心 y：+0.1332, -0.0098, -0.1528, -0.2958（从 +Y 侧开始）

| 序号 | 墙（0=最近） | 层 | 列 | 箱中心 (x, y, z) | 箱顶 z | r | 释放位 A/B | 竖放 | 推放 | 释放后上提 | 携箱离布局 | 原因码 | 不加姿态门：释放/竖放/推放 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 0 | 1 | 1 | -0.585, +0.133, -0.084 | -0.027 | 0.600 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 1 | 0 | 1 | 2 | -0.585, -0.010, -0.084 | -0.027 | 0.585 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:MINIMUM_ONLY/B:MINIMUM_ONLY | SLOT_UNREACHABLE | AB / AB / ✗ |
| 2 | 0 | 1 | 3 | -0.585, -0.153, -0.084 | -0.027 | 0.605 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:MINIMUM_ONLY/B:MINIMUM_ONLY | SLOT_UNREACHABLE | AB / AB / ✗ |
| 3 | 0 | 1 | 4 | -0.585, -0.296, -0.084 | -0.027 | 0.656 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:MINIMUM_ONLY/B:MINIMUM_ONLY | SLOT_UNREACHABLE | AB / AB / ✗ |
| 4 | 0 | 2 | 1 | -0.585, +0.133, +0.029 | +0.086 | 0.600 | A:COLLISION/B:COLLISION | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 5 | 0 | 2 | 2 | -0.585, -0.010, +0.029 | +0.086 | 0.585 | A:OK/B:OK | A:✓/B:✓ | A:✗/B:✗ | A:✓/B:✓ | A:PREFERRED/B:PREFERRED | PUSH_BLOCKED | AB / AB / ✗ |
| 6 | 0 | 2 | 3 | -0.585, -0.153, +0.029 | +0.086 | 0.605 | A:OK/B:OK | A:✗/B:✗ | A:✗/B:✗ | A:✓/B:✓ | A:BELOW_MINIMUM/B:BELOW_MINIMUM | NO_HEADROOM_AND_PUSH_BLOCKED | AB / ✗ / ✗ |
| 7 | 0 | 2 | 4 | -0.585, -0.296, +0.029 | +0.086 | 0.656 | A:POSTURE_GATED_OUT/B:POSTURE_GATED_OUT | — | — | — | A:BELOW_MINIMUM/B:BELOW_MINIMUM | SLOT_UNREACHABLE | AB / ✗ / ✗ |
| 8 | 0 | 3 | 1 | -0.585, +0.133, +0.142 | +0.199 | 0.600 | A:COLLISION/B:COLLISION | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 9 | 0 | 3 | 2 | -0.585, -0.010, +0.142 | +0.199 | 0.585 | A:OK/B:OK | A:✗/B:✗ | A:✓/B:✓ | A:✓/B:✓ | A:PREFERRED/B:PREFERRED | NO_HEADROOM | AB / ✗ / AB |
| 10 | 0 | 3 | 3 | -0.585, -0.153, +0.142 | +0.199 | 0.605 | A:OK/B:OK | A:✗/B:✗ | A:✓/B:✓ | A:✗/B:✗ | A:PREFERRED/B:PREFERRED | NO_HEADROOM | AB / ✗ / AB |
| 11 | 0 | 3 | 4 | -0.585, -0.296, +0.142 | +0.199 | 0.656 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 12 | 0 | 4 | 1 | -0.585, +0.133, +0.256 | +0.312 | 0.600 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 13 | 0 | 4 | 2 | -0.585, -0.010, +0.256 | +0.312 | 0.585 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 14 | 0 | 4 | 3 | -0.585, -0.153, +0.256 | +0.312 | 0.605 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 15 | 0 | 4 | 4 | -0.585, -0.296, +0.256 | +0.312 | 0.656 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 16 | 0 | 5 | 1 | -0.585, +0.133, +0.368 | +0.425 | 0.600 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 17 | 0 | 5 | 2 | -0.585, -0.010, +0.368 | +0.425 | 0.585 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 18 | 0 | 5 | 3 | -0.585, -0.153, +0.368 | +0.425 | 0.605 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |
| 19 | 0 | 5 | 4 | -0.585, -0.296, +0.368 | +0.425 | 0.656 | A:NO_IK/B:NO_IK | — | — | — | — | SLOT_UNREACHABLE | ✗ / ✗ / ✗ |

## 5. 净空与 k（3.2 第 5 项）

上盖板 `layout_part_125` 下表面 z +0.800。

| 区域/朝向 | 层 | 箱顶 z | 竖放起点 TCP z | 释放位：吸具/腕/小臂最高点比 TCP 高（m） | 释放位：除桅杆外最高点离上盖板 | 桅杆相机最高点 z | 竖放可放列（带门/不带门） | 推放可放列（带门/不带门） |
|---|---|---|---|---|---|---|---|---|
| long_edge_along_Y | 1 | -0.027 | 0.106 | 0.409 | 0.413 | 0.707 | 1/3 of 3 | 0/0 of 3 |
| long_edge_along_Y | 2 | +0.086 | 0.219 | 0.329 | 0.380 | 0.707 | 2/2 of 3 | 0/0 of 3 |
| long_edge_along_Y | 3 | +0.199 | 0.332 | 0.267 | 0.329 | 0.707 | 0/0 of 3 | 2/2 of 3 |
| long_edge_along_Y | 4 | +0.312 | — | — | — | — | 0/0 of 3 | 0/0 of 3 |
| long_edge_along_Y | 5 | +0.425 | — | — | — | — | 0/0 of 3 | 0/0 of 3 |
| long_edge_along_X | 1 | -0.027 | 0.106 | 0.399 | 0.423 | 0.707 | 0/3 of 4 | 0/0 of 4 |
| long_edge_along_X | 2 | +0.086 | 0.219 | 0.319 | 0.390 | 0.707 | 1/1 of 4 | 0/0 of 4 |
| long_edge_along_X | 3 | +0.199 | 0.332 | 0.267 | 0.329 | 0.707 | 0/0 of 4 | 2/2 of 4 |
| long_edge_along_X | 4 | +0.312 | — | — | — | — | 0/0 of 4 | 0/0 of 4 |
| long_edge_along_X | 5 | +0.425 | — | — | — | — | 0/0 of 4 | 0/0 of 4 |
