# 2026-12-17 顶吸按位置逐个预检、不跑配置释放点的带载检查、顶吸不做大臂门（离线）

用户 2026-12-17：
- "顶吸做了大量用不到的计算，这个你准备怎么改"
- "候选数量能否精简"
- "开始改"（对"候选按需生成、便宜的先做，再加上跳过配置释放点的带载检查"）
- "顶吸时，关闭大臂门"

分支 `feat/eco65-top-lazy-screen-20261217`（从 c3dac05a 拉出，后变基到另一会话的 6710c78“承载能力只对进入完整规划的候选计算”之上）。三项都是显式开关，不写 = 不变；
没有原生改动（install/moveit-dev23）；现场树和正在用的现场配置不变。

## 起因（现场记录，只读）

5 个顶吸任务（d480b523、a3d790dc：树 20261217-3dd040c；1d1bddc7、470c5790、cf821db5：树 20261217-3dd040c-gate80）：

- 预检发出 992 个原生请求，合计 627 s。其中 904 个（571.5 s，91 %）花在最后被吸附位置上限（max_placements 1）丢掉的候选上。
- 被丢掉的候选里：过渡点 142 个 / 141 s，接近直线 92 / 109 s，配置释放点的带载检查 148 / 98 s，三个终态 282 / 190 s，逆解 240 / 34 s。
- 最终计划用的候选：1、7、1、33、13。上限保留下来的两个都是同一 TCP 位置的 J6 两种朝向（+X / -X 或 +Y / -Y）。

## 开关

### `top_grip_screening {mode: PLACEMENT_BY_PLACEMENT_UNTIL_THE_CAP_IS_DECIDED, basis}`

（`planner.top_grip_screening`、`SinglePlanner.lazy_parallel_screen`；需要 `contact_search.top_contact.placement.max_placements`、
`parallel_screening` 和 PYTHON 流程，`config.issues` 检查）

- 车道、进程分配（候选 i 在进程 i % n）和每个候选只用自己的逆解种子，都和 `parallel_screen` 一样，所以一个候选的预检结果和
  别的候选筛没筛无关。
- 顶吸候选按生成顺序（吸盘多的先、离 J1 轴近的先、方向顺序）预检。一旦前 max_placements 个"有终态通过候选"的 TCP 位置确定
  （`placement_cap_spots`：在它们之前的顶吸候选全部筛完），就不再启动其余顶吸候选，正在跑的取消（取消不算失败，不进失败表）。
  选定位置上的候选全部筛完（两种 J6 朝向）。
- 正吸候选不受影响，全部预检。任何候选报出"整个目标被挡"（TargetBlocked）照旧整目标失败。
- 之后 `top_placement_cap` 照旧执行，保留的行与全部预检后相同（理由：上限只看生成顺序和终态是否通过；每个候选的预检独立）。
- 记录 `<箱>-top-grip-screening.json`：每个候选的状态（SCREENED / SCREENED_FAILED / NOT_SEARCHED_CAP_DECIDED /
  CANCELLED_IN_FLIGHT_CAP_DECIDED）、选定的 TCP 位置、决定用时。未检查的候选写明"不是不可行"。
- 承载能力和被动吸盘邻箱判断不动（与另一会话"只对进入完整规划的候选计算"的改动互不重叠）。

### `configured_release_point_screen {mode: NOT_RUN_RELEASE_POINT_SEARCHED_PER_CANDIDATE, basis}`

（`planner.configured_release_screen`；只在 cycle_structure OBSERVATION_RELEASE_SEPARATE + PYTHON 流程下允许）

- 这种结构下，预检里"在配置释放点做带载终态检查"不通过时只写一份记录（`configured-point-rejected.json`），不否决候选；
  每个候选真正的释放点之后在释放区域里逐点检查。开关打开时不再发这个请求，写 `*-not-run.json` 说明。

### `top_grip_upper_arm_gate {mode: NOT_APPLIED_TO_TOP_GRIP_CANDIDATES, basis}`（准则改动，用户 "顶吸时，关闭大臂门"）

（`planner.top_grip_upper_arm_gate`、`approach_upper_arm_gate`、`gate_policy`；PYTHON 流程）

- 对顶吸候选（`contact_search.top_contact.grip == 'TOP_FACE'`），`posture_preference.upper_arm_max_from_vertical_deg`
  不再删掉预检里接近段的逆解分支，也不再否决位姿目标接近自己选出的分支；原来会被删掉 / 否决的分支照样记录
  （预检记录 `conclusion NOT_APPLIED_TOP_GRIP_CANDIDATE`、`would_have_removed`；`approach-upper-arm-gate-not-applied.json`）。
- 不变：姿态排序（大臂偏竖直的权重仍在，所以门外的分支仍排在后面）、朝向门（FRONT_ONLY，11-28 的"仰泳"仍被它拦下）、
  腕部姿态簇门、所有碰撞和关节限位检查、正吸候选的大臂门。
- release_branch NEAREST_GRASP_BRANCH 的参考分支选择仍按门（只是参考，不否决；现场变体里没有这一项）。

## 变体

`make_variant.py` 在 `single_carton.field_obsR_20261217_clipped_right*`（另一会话 c3dac05a 的现场变体）上加这三项，
得到 `single_carton.field_obsR_20261217_top_lazy_nogate*`。没有建现场树。

## 测试

- `tests/test_top_grip_lazy_screen_20261217.py`（23 个）：真实的顶吸候选（12-12 的扫描几何），假预检结论，比较
  `parallel_screen + 上限` 和 `lazy_parallel_screen + 上限` 的保留行（第一 / 第三 / 最后一个位置通过、全不通过、混合，
  1 / 3 / 12 条车道；上限 2）、取消正在跑的预检、TargetBlocked、开关关 / 不适用时为 None、配置释放点检查的开 / 关。
- `tests/test_top_grip_upper_arm_gate_20261217.py`（4 个）：设置校验、只对顶吸去掉门限、预检的门（门开时记录与原来逐字相同）、
  位姿目标接近（顶吸放行并记录，正吸和开关关照旧否决）。
- 相关：`test_top_grip_one_placement_20261217.py`、`test_latency_fixes_20261130.py`、`test_single_carton_face_unloading_20261128.py`、
  两个并行预检测试，全部通过。

## 离线重放

同一份代码（本分支），开关关 / 开各跑一次；冻结场景（`--frozen-scene`，第 5 层右箱除外，见下），`--plan-cycle-entry
--prewarm-workers`，ROS_DOMAIN_ID 47，nice 5，每次单独的父目录（继承库和释放侧缓存不互相复用）；现场界面没开，其他会话的重放
跑完才开始。机器：i5-12500H（4P+8E，16 线程），内核 6.8.0-149-generic，非实时。脚本和输出在会话临时目录（compare.py：结果、
候选号、每段发送点的 q 列 SHA-256、点数、发送时长、释放点、q_release、上限保留行逐项比较）。

### 批 A：按需预检 + 不跑配置释放点检查（关 = 现场变体原样，开 = + 这两项）

| 任务 | 树 / 配置 | 结果 | 候选 | 计划逐点相同 | 批首规划用时 关 → 开 | 预检窗口 关 → 开 | 原生请求 关 → 开 |
|---|---|---|---|---|---|---|---|
| d480b523 | 3dd040c / j1_first | PLAN_READY | 1 | 是 | 31.8 → 18.2 s | 22.1 → 8.1 s | 311 → 152 |
| a3d790dc | 3dd040c / j1_first | PLAN_READY | 7 | 是 | 21.1 → 15.0 s | 11.6 → 4.7 s | 285 → 159 |
| 1d1bddc7 | gate80 | PLAN_READY | 1 | 是 | 18.6 → 11.4 s | 11.2 → 4.1 s | 295 → 154 |
| cf821db5 | gate80 | PLAN_READY | 13 | 是 | 22.8 → 17.6 s | 12.2 → 6.8 s | 224 → 152 |
| 470c5790 | gate80 | PLAN_READY | 33 | 是 | 16.7 → 14.6 s | 5.9 → 3.7 s | 149 → 115 |
| b94860c7 | gate80（正吸） | PLAN_READY | 0 | 是 | 8.5 → 8.4 s | 1.2 → 1.0 s | 53 → 52 |
| 420b3d54 | 3dd040c / j1_first（60° 门） | 两边都 NO_PLAN | - | 两边失败原因相同 | - | 1.7 → 0.3 s | 81 → 53 |

- 6 个规划成功的任务：候选号、四段发送点（q 列 SHA-256、点数、发送时长）、释放点、q_release、上限保留行全部相同；开的失败表是
  关的子集。
- 顶吸 5 个：位置在 2.9–7.5 s 内确定，未启动 5–15 个、取消在跑 11–12 个（470c5790 第一个通过的位置在第 33 号，28 个全筛）。
- 420b3d54 在 60° 门下两边都失败（接近段位姿目标的分支大臂离竖直 77°，UPPER_ARM_GATE），没有位置通过，按需预检就把 28 个全筛完，
  省下的只是配置释放点的带载检查。

### 批 B：顶吸不做大臂门（门 = clipped_right + 批 A 两项，80° 门；不做门 = 再加 `top_grip_upper_arm_gate`）

| 任务 | 结果 | 候选 | 计划逐点相同 | 批首规划用时 门 → 不做门 |
|---|---|---|---|---|
| dbfe6e96（第 5 层右箱，检测 1，重建场景） | PLAN_READY | 1 | 是 | 9.2 → 9.1 s |
| 420b3d54 | PLAN_READY | 1 | 是 | 12.7 → 12.0 s |
| a3d790dc | PLAN_READY | 1 | 是 | 17.3 → 17.8 s |
| 470c5790 | PLAN_READY | 33 | 是 | 14.6 → 14.6 s |
| b94860c7（正吸） | PLAN_READY | 0 | 是 | 8.5 → 8.4 s |

- dbfe6e96 用冻结场景时检测 1 没有测出箱子（记录里的场景是 c3dac05a 之前的），所以这一只不冻结场景、按 clipped_right 的
  恢复规则重建场景后再比较。
- 80° 门在这些帧上只删掉大臂向后倒 130° 左右的分支（420b3d54：门删 20 处，不做门时同样 13 处记为 would_have_removed）；
  这些分支在姿态排序里本来就排后面，所以选中的候选和计划都不变。
- 在 60° 门下（j1_first 树）420b3d54 规划不出，换成 80° 或不做门都能规划：这个开关的作用在门比 80° 更严时才显出来。

物理验收 NOT_RUN。
