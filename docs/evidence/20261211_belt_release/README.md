# 2026-12-11 第 4 轮 0 号 / 1 号箱：顶吸可达性、放横带

用户（对作业 51dcb764 第 4 轮，帧 e0db8266，任务 ae234be928184098a45bff2e0feda5aa，0 号、1 号都 NO_COMPLETE_PLAN）：
"对于第4轮，一是0号和1号可以尝试顶吸，吸具的长边平行于x轴或y轴都行，二是0号和1号可以放横带，两条短的，平行于y轴的传送带，都是横带"。

## 一、顶吸：0 号、1 号够不到（没实现）

`top_grip_reach.py`（官方 URDF、官方关节限位、现场 TCP 标定，数值逆解，只算运动学、不查碰撞）给出吸具竖直朝下时
TCP 离 J1 轴最远的水平距离，长边沿 X 和沿 Y 结果相同（`top_grip_reach.txt`）：

| TCP 高度 z (m) | +0.29 | +0.20 | +0.10 | 0.00 | −0.10 |
|---|---|---|---|---|---|
| 最远 (m) | 0.556 | 0.626 | 0.672 | 0.695 | 0.697 |

- 0 号、1 号箱的顶面在 z ≈ 0.29 m，离 J1 轴 0.66–0.79 m；
- 在这个高度 TCP 最远只到 0.556 m；
- 离 TCP 最远的吸盘在对角线上约 81 mm（4×3 阵列、间距 45 mm），即使用它，离箱顶近边也还差约 3 cm，更不用说 12 个吸盘都落在箱面内。

所以这一帧的 0 号、1 号顶吸在运动学上就到不了，碰撞检查只会让它更难。

只有顶面低到 z ≲ 0.1 m 的前排箱，最外的吸盘才可能够到。这要等那一层露出来以后再看，这次没有实现顶吸。

## 二、放横带：新开关 `release_pose.transverse_belts`

- **何时用**：仍先筛纵带释放区（21 个点）；全都不行，再按顺序筛两条横带上的点。
  - 横带 STEP 件：layout_part_356（BAS01-B200-L300）、layout_part_387（BAS01-B200-L250）。
  - 位置来自 STEP 布局的设计变换（含现场抬高 −0.046 m）。
- **横带上的点**：
  - 带面缩进 `reserve_m` 1 cm 后，按 `step_m` 2 cm 取网格，从带中心往外排；
  - 356 有 153 个点，387 有 117 个点。
- **同纵带不变的规则**：释放高度（start_height_m 0.20 m，同样的下降规则）、工具朝下、箱边平行于 X/Y，以及转运直线、带载终点、布局间隙、空载回程这些检查。
- **横带点额外要求**：在 IK 之前先算被吸箱子（测得箱）的水平投影，必须整个落在缩进后的带面内。
  - 投影出界的朝向不用；四个朝向都出界，这个点就不用，原因记为 `CARRIED_CARTON_FOOTPRINT_NOT_INSIDE_THE_TRANSVERSE_BELT`。
  - 用测得箱而不是碰撞包络：包络的不确定余量只是碰撞体，落到带上的是实际箱子。
- **证据记录**：
  - 选中的横带和投影写在 `release-region-<profile>.json` 的 `chosen.receiver` / `belt_footprint`；
  - 每条带的点数和原因统计在 `belt_summary`。
- **没进规划的部分**：两条横带的带面 z −0.266 m，在工作空间地面（site_boundary_2_0，顶 z −0.15 m）以下，没有进规划世界。
  - 释放后的箱子仍按落到工作空间地面建模，比真实带面高约 0.12 m；
  - 从 TCP 0.20 m 释放时，箱底离带面约 0.35 m。
- **只是开关**：默认关；只在 OBSERVATION_RELEASE_SEPARATE 下可用。
- **新变体** `outputs/workbench/single_carton.field_obsR_20261211_belt_release.json` = `_speed_half` + 这个开关，由 `make_variant.py` 生成，配 dev21。
- **横带走向，两条数值待用户确认**：
  - 356 宽 0.20 m、沿 Y 长 0.34 m，是沿 Y 的；
  - 387 在 STEP 里沿 X 长 0.29 m、沿 Y 宽 0.20 m，按螺母位置看是沿 X 走的，和用户说的"都平行于 y 轴"不一致；
  - 这里按 STEP 的矩形判断"落在带面内"，与走向无关。
  - 步距 2 cm、留边 1 cm 是实施者取的。

## 三、离线重放第 4 轮（现场树 20261211-06a8427 的记录，nice 19，ROS_DOMAIN_ID 44）

```
M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 ROS_DOMAIN_ID=44 nice -n 19 .venv/bin/python tools/batch_feasibility.py \
  /home/jd/eco65-field/20261211-06a8427/outputs/single_carton/ae234be928184098a45bff2e0feda5aa \
  --config outputs/workbench/single_carton.field_obsR_20261211_belt_release.json \
  --output outputs/belt-release-20261211/round4-e0db8266 --max-cartons 2
```

汇总见 `round4-e0db8266-batch-feasibility.json`。

### 1 号箱：规划成功（8.0 s），放在横带 387 上

- **纵带**：21 个纵带点照旧全不行。转运直线在约 21 % 处，link_3 与吸具 part_039 只有 4.99 mm，要求 5 mm。
- **横带 356**：153 个点里：
  - 148 个投影出界：带面留边后宽 0.18 m，箱子箱边平行于 X/Y 后的投影是 0.155 × 0.228 m。
    - 只有正中那一列放得下（偏离中心不超过 1.2 cm，网格步距 2 cm）；
    - 沿带长 0.228 m，这一列里只有 5 个点放得下。
  - 这 5 个点都卡在转运直线上：
    - 4 个是同样的 link_3 / part_039 4.99 mm；
    - 1 个是箱子在转运时离上盖板 layout_part_125 只有 1.5 mm。
- **横带 387**：第 5 个点 (−0.322, −0.293) 通过。
  - 箱子绕竖直轴转 −119°，测得箱投影 X −0.441…−0.214、Y −0.370…−0.215 m，在带面内。
  - 运动段：接近 2.8 s、压入 1.1 s、脱垛转运 5.0 s、空载回程 2.1 s（半额定速度）。
- **截图**：`screens/carton1-at-release-on-belt387.png`，停在释放时刻。

### 0 号箱：仍规划不出，换释放点帮不了

- 失败在脱垛终点预查：直线外拉 0.303 m 后，臂折到 q = [−36.0, 49.5, −139.7, −90.4, −122.2, 89.8]°。
  - link_5 离 J1 轴只有 0.15 m，与 link_1 相交。
  - 这发生在转运之前，和释放点放哪里无关。
- 外拉这么长，是因为两只箱都没对上箱型：
  - 测得的面是 156 × 229 mm（1 号 155 × 228 mm），229 mm 超出大箱型 213 mm + 12 mm 容差，`thickness_check` 记为 CARTON_SIZE_MISMATCH / NO_CARTON_TYPE_MATCHES；
  - 按 12-07 的规则，外拉回落到包络最大尺寸 0.243 m + 0.06 m；
  - 若能按厚度 124 mm 外拉（≈0.18 m），终点会离 J1 轴远得多。
- 这需要用户决定，没实现：要么现场有第三种箱型（约 229 × 156 × 124 mm？），要么容差 / 匹配规则要改。
- **截图**：`screens/carton0-detach-end.png`。查看器"失败线路"里能回放到相交那一刻。

### 三维查看

```
M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 ROS_DOMAIN_ID=44 .venv/bin/python tools/view_field_failures_in_sim.py \
  --replay outputs/belt-release-20261211=放横带 --config outputs/workbench/single_carton.field_obsR_20261211_belt_release.json
```

- 两条横带画成青色薄板，选中的那条更亮；
- 文字面板写出释放点、转角、投影和落差；
- 查看器新增 `--cam back,az,elev` 和 `--at-release`，供截图用。

## 测试与未验证

- 新测试：`tests/test_belt_release_20261211.py` 12 项通过。
- 定向测试：direct_next、observation_release_separate、software_gap_round2、job_stop_frame，共 125 项通过。
- 两项旧测试的问题与这次改动无关：
  - `test_software_gap_round2_20261205.py::test_parallel_box_recovery_returns_the_serial_boxes_in_order` 失败，在不带这次改动的代码上同样失败（perception.py:403 TypeError）；
  - `test_eco65_camera_and_edge_alignment.py` 收集时缺 `eco65_camera_mount` 模块（tools 不在路径上），没跑。
- 未运行 / 未验证：
  - 横带上箱子实际落下和被带走（落差约 0.35 m，规划世界没有横带）；
  - 其他帧的重放；
  - 现场树；
  - 真机（NOT_RUN）。
