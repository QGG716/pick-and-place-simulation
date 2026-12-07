# Claude Code 任务（2026-12-07）：自身支撑体正面竖直并对齐上箱、外拉按拉出方向厚度 + 6 cm、厚度兜底校核

用户原话（2026-12-07）：
- “没有边界证据的边、看不到的厚度，按 长175mm×宽133mm×高113mm补，不再按最大尺寸 0.20 m”；“最近的测试都是长宽这一面面向机械臂”。这条已经由 `geometry.missing_boundary_policy`（DEFAULT_SIZE，LENGTH_WIDTH_FACE_TOWARD_ROBOT）实现，见 AGENTS.md 12-07 一节和 `docs/evidence/20261207_default_size_support_record/`。**本任务不改它的默认行为**，只在第 3 节加一个兜底校核。
- “在真实场景中，上层箱子和下层支撑体沿在x轴最大值处是对齐的”
- “支撑体去掉倾斜外凸（正面竖直），让顶面前棱和上箱正面对齐”
- “外拉 = 厚度 + 6 cm，对高箱是ok的”；“矮箱的余量定 6 cm”
- 用户问：“‘沿拉出方向的厚度 + 6 cm’，如果厚度测得不准，要怎么办？”第 3 节是对这个问题的答复方案（Claude 12-07 提出，用户要求一并整理进本任务）。

**只做离线代码、测试和回放。你不启动界面、不连设备、不动机械臂、不改 active 现场配置、不建现场树。物理验收 NOT_RUN。**

---

## 背景（为什么改）

**基准 0a 共 25 条**（12-01、12-02 现场记录），分两种朝向：

- 20 条“高箱”：长×宽面朝机械臂。
- 5 条“矮箱”：宽×高面朝机械臂，长边朝里。分别是 21610fb9、a4fd78b6、bf0ab8b6、ca7aee32、f2482243，全部采于 12-01 14:12–14:33。

在 `q20261206r3c-e2a85f7/0a-base` 里，125 个被拒释放点中有 96 个出自这 5 条矮箱；有两条在 60 mm 档上 21 个点全部被拒。原因相同：携箱转运直线上，箱尾碰到了自身支撑体。

**根因一：支撑体建模造成外凸。**

1. `stack_support.py` 先求下层箱的“可能体”：工作区 ∩ 下层实测正面以内（+4 mm 带宽）∩ 支撑面以下。这个多面体的正面基本竖直。
2. 随后把它换成一个长方体。长方体的 frame 取 x = 正面法向在支撑面内的投影、z = 支撑面法向，尺寸取顶点包围盒。
3. 拟合支撑面倾 2–4°，长方体从支撑面一直伸到工作区底，高约 0.47–0.50 m。竖直的正面只能被这个倾斜长方体外包，于是顶面前棱外凸，外凸量 ≈ 高度 × tan(夹角)。

在目标的横向位置量，25 条里支撑体顶面前棱都比上箱实测正面底边更靠机械臂，多出 15–47 mm，中位 29 mm（见文末附表）。现场实际是对齐的。

**根因二：外拉规则用了最大边。** 外拉 = 包络最大边 + 间隙。

- 高箱的最大边是竖着的 175 边（包络约 190 mm），厚度只有 113 mm，所以每次多拉 7–9 cm。
- 外拉直线段受 J2/J3 的 0.095 rad/s 限制，TCP 只有 0.024–0.029 m/s。现在 23–25 cm 的外拉要走约 11 s。

**离线几何估算**（Claude 做的，只作参考，不能当验收依据，以本任务的回放为准）：

- 方法：长方体近似，释放点关节不变。脚本在 `outputs/viz/timing_3d_20261206/whatif/`。
- 条件：支撑体正面竖直、顶面前棱对齐上箱实测正面；外拉 = 厚度 + 6 cm。
- 矮箱 5 条：在 60 mm 档、释放点 0 上，离自身支撑体最近 19.6–22.5 mm（现在是 −12 至 −2 mm）。
- 高箱 3 条（16729295、98dc1d9d、3709759c）：外拉从 251–266 mm 降到 179 mm，最近距离 54–65 mm（现在是 26–50 mm）。
- 在支撑体已对齐的前提下，如果真箱比假定厚度长 δ：
  - 矮箱：δ = +10 mm 时剩 10–13 mm，δ = +20 mm 时只剩 1–4 mm。
  - 高箱：δ = +40 mm 时仍有 15–25 mm。
  - 把长边当成 113（δ ≈ +62 mm）时，高箱会擦上或撞上。

## 0. 先看清楚现场状态（只读）

1. 运行 `pgrep -af "unloading_sim.workbench"`。如果现场界面正在运行，**立即停下，告诉用户**，什么都不要做。
2. 测量队列：第 4 轮的 `queue_r4_*`，以及“外拉距离决策逻辑测试”会话的计时队列。
   - 只看状态，不要停、不要重启、不要改它们的工作树。
   - 如果有队列在跑，本任务的 pytest 和回放一律用 `nice -n 19`，并在汇报里写明“回放时队列 X 正在测”。
3. 主目录可能有别的会话的未提交改动。**只提交本任务改的文件**，不要 `git add -A`、不要 stash、不要 reset。
4. 先读完以下内容再动手：
   - AGENTS.md 最上面的 12-07、第 4 轮、第 3 轮几节；
   - `docs/evidence/20261207_default_size_support_record/README.md`；
   - `measured_envelope.missing_boundary_policy` 和 `default_axis_extents` 两个函数。

## 1. 自身支撑体：正面竖直，顶面前棱对齐上箱实测正面

**开关：** `geometry.support_front_policy {mode: VERTICAL_ALIGNED_TO_UPPER_FACE, alignment_tolerance_m: 0.05, basis}`。

- 缺省或 OFF 时，boxes、场景、计划都必须与现在逐位相同。
- 只在 PYTHON 规划流程生效，NATIVE 流程由配置校验拒绝。

**1.1 必改：两处“可能体 → 长方体”。**

- `stack_support.infer_supports`：`rgbd_confirmed_stack_support_*`，约 L276–287。
- `stack_support.general_supports`：`rgbd_resting_support_*`，约 L484–493。

两种 `front_bound` 都要覆盖：`LOWER_OBSERVED_FRONT_FACE_PLANE`，以及 `FRONTMOST_OBSERVED_LOWER_RETURN_ALONG_UPPER_FACE_DIRECTION`。

**1.2 先量后定：目标下方的其他支撑体。**

- 范围：未解析叠压体的支撑片 `rgbd_observed_*_rest_*`（`rest_overlap.py`）、`shared_lower_world`、实测支撑等。
- 在 0a 25 条和 be8ad081 上量出它们在目标横向位置的顶面前棱外凸。
- 外凸 > 5 mm 的，用同一开关、按同一规则改，并在汇报里列出种类和数量。其余不动。

**几何规则：**

- **正面：** 一个竖直平面。法向 f 取上箱实测正面法向的水平分量，单位化。
- **对齐位置：** 取点 P_upper，它在上箱**实测盒**（measured box，不是碰撞包络）正面与支撑面的交线上，也就是上箱正面底边上，横向位于目标中心。正面平面满足 f·p = f·P_upper。
- **适用条件：** 比较下层原来的正面界（实测正面 +4 mm 带宽，或最前回波界）在支撑面高度、目标横向位置处与 P_upper 沿 f 方向的差。
  - 差在 ±`alignment_tolerance_m`（0.05 m）以内：对齐到 P_upper。
  - 超出：正面仍改成竖直，但放在下层实测正面界上，不对齐。同时记 `LOWER_FRONT_NOT_ALIGNED`（带差值），不能静默处理。
  - 0.05 m 的来源：25 条的外凸最大 47 mm。
- **顶面：** 仍是原支撑面，法向和 offset 不变。`support_penetration_limit_m`（0.4 mm）等判据不变。**任何部分都不得高出支撑面。**
- **背面、侧面、底面：** 仍按原可能体的范围，不得比原来缩小。被切掉的只有正面外凸那一部分。
- **形状：** 原生场景只收长方体，“倾斜顶面 + 竖直正面”拼不成一个长方体。建议用两块拼，不改原生：
  - a) **顶板**：姿态和现在相同（z = 支撑面法向），顶面就是支撑面。厚度 t = max(0.03 m, 支撑面在本体前后深度上的高差)。顶板最靠前的点不得超出对齐平面；顶面前棱与对齐平面的差 ≤ 2 mm（倾斜带来的残差约为 t·tan(倾角)，约 2 mm，记录下来）。
  - b) **主体**：frame 取 x = f、z = 世界竖直，正面在对齐平面上。顶面高度取支撑面在主体投影范围内的最低点，这样不会高出支撑面，和顶板之间也不会留缝。其余边界取原可能体顶点在这个 frame 下的包围盒。
  - id 用原 id 加后缀（`_top`、`_body`）。所有引用支撑体 id 的地方都要跟着处理，包括：允许对、`payload_support_contact` 的对象列表、单箱支撑规则、`release_supports`、5f/端点预检、查看器导出。单箱支撑判定（支撑面 0.4 mm）对两块按原语义分别生效。
  - 如果两块方案行不通，才考虑让原生直接收凸多面体。那需要新的原生前缀（dev20 起），**动手前先汇报**。
- **记录：** 每个改过的支撑体记 `support_front`，字段包括：`mode`、`front_normal_world`、`upper_front_point_m`、`original_top_front_overhang_m`（目标横向位置处）、`applied_shift_m`、`aligned`、`tolerance_m`、`top_slab_thickness_m`、`basis`。

## 2. 外拉距离 = 沿拉出方向的厚度 + 6 cm

**开关：** `detach_pull_extent {mode: ALONG_PULL_DIRECTION, basis}`。缺省 = 最大边，即现状。只在 PYTHON 流程生效。

- **`planner.py` 的 `detach_goals`**（约 L3660–3680，OUTWARD 档和后续档两处）：把 `max(box['size_m'])` 改成 `pull_extent(box, candidate)`。
  - 取的是同一个 `box`（包络），沿拉出方向（候选正面法向 n）的投影厚度：Σ_i |n·R[:,i]|·size_i。
  - 正对时它就等于厚度那条轴的尺寸。
- **`planner.py` 的合并段 detach_transfer**（约 L4630，`straight_min=float(max(box['size_m']))`）：改用同一个 `pull_extent`。不改的话，转弯起点的下限会超过新的直线长度。
- 如果第 4 轮的 C++ 候选切片里也算了外拉终点或 straight_min，同样改，并按 D9“到舍入相同”的口径对照。
- **间隙档位：** 新变体把 `detach_outward_clearance_m` 写成 `[0.06]`（用户：“矮箱的余量定 6 cm”），不再有 10 cm 第二档。对照组 V2b 保留 `[0.06, 0.10]`，用来统计 10 cm 档被用到的次数。
- **不变：** 外拉上抬（`detach_outward_rise` ALONG_NEAR_VERTICAL_EDGE）。
- **保持 OFF：** `detach_profile_switch`。本任务不评价它，与“外拉距离决策逻辑测试”会话的 k=1 测量互不影响。

## 3. 厚度兜底校核（答复“厚度测得不准怎么办”）

**开关：** 在 `geometry.missing_boundary_policy` 里加可选项 `thickness_check {mode: GROW_TO_TYPE_EDGE, tolerance_m: 0.012, basis}`。缺省时与现状相同。

核心思路：厚度不靠测量，而是用看到的正面去配箱型，剩下的那条边就是厚度。正面一般看得全、测得准。

1. **默认分配不变：** LENGTH_WIDTH_FACE_TOWARD_ROBOT，厚度取 113 mm，正面两轴按最接近的跨度取 175 和 133。
2. **冲突一，侧面实测厚度超出：** 箱子自身回波测出的厚度 > 默认厚度 + tolerance，说明这一箱不是长宽面朝外。
   - 处理：在 CLOSEST_SPANS 的配法里，选满足“厚度 ≥ 实测厚度 − tolerance”且厚度最大的那个。0a 的 5 条矮箱实测厚度 152–157 mm，应得到 175。
   - 记 `THICKNESS_GREW_TO_TYPE_EDGE`。
   - 为什么要修：现在的实现靠自身回波把包络撑到约 157 mm 加余量，但真箱是 175 mm，包络短约 15 mm。外拉又按包络厚度 + 6 cm 算，真箱尾部只剩约 4.5 cm 余量。
3. **冲突二，箱型不符：** 正面上某条**有边界证据**的边，不在任何一条标称边 ±tolerance 以内。
   - 处理：这一箱退回最大尺寸规则（`max_carton_extent_m`），外拉也退回“最大边 + 间隙”。
   - 记 `CARTON_SIZE_MISMATCH`。
4. **没有边界证据的正面边：** 实测跨度只能当下限。在满足下限的配法里，取让这条轴最大的那个。例如被遮挡的边只测到 120 mm，不能配到 133 就停下，还要看 175 是否也满足。现在的 `default_axis_extents` 对缺边的轴也按“最接近”来配，这里要改。
5. **落在两条标称边正中间：** |跨度 − 两标称边中点| < 5 mm 时，取让厚度（或这条轴）更大的配法。
6. **离障检查用的真实箱子也要跟着改：** `payload_clearance.carried_box` 现在写死“113 朝里”。开关打开时，改用同一套逐轴分配（`uncertainty.missing_boundary_policy.size_index_per_axis`）。
   - 尺寸仍用配置里的 `carton_size_m`（177×134×113，12-01 用户决定），本任务不改。

**参考数据（Claude 核对 0a 实测盒的结果）：**

- 高箱正面两边 164–176 × 129–135 mm，矮箱 104–106 × 130–131 mm，25 条都能唯一配上。离误配最近的余量是 6 mm。
- 开这个开关后，20 条高箱的结果必须与不开时逐位相同，这一点要测。

## 4. 单元测试（新文件 `tests/test_support_front_pull_20261207.py`）

- **支撑体：**
  - 合成场景：支撑面倾 3°、下层正面竖直、上箱正面与下层正面相差 0 / 20 / 60 mm。
  - 检查：新的正面竖直；目标横向处顶面前棱与 P_upper 差 ≤ 2 mm；没有任何部分高出支撑面；主体顶与顶板之间没有缝。
  - 相差 60 mm 时记 `LOWER_FRONT_NOT_ALIGNED`，正面放在实测界上。
  - 两处入口（`infer_supports`、`general_supports`）和两种 front_bound 都要覆盖。
  - 开关 OFF 时，与现状逐位相同。
- **外拉：**
  - 开关开：OUTWARD 终点 = 拉出方向厚度 + 0.06 + 上抬。
  - 斜放的包络（n 不与轴对齐）要按投影厚度算。
  - 合并段的 straight_min 与终点一致。
  - 开关 OFF 时逐位相同。
- **厚度校核：**
  - 矮箱跨度（105, 130），实测厚度 155 → 厚度 175。
  - 高箱跨度（168, 133），实测厚度 60 → 厚度 113。
  - 单面（131, 173）→ 113。
  - 缺边轴测到 120 → 取满足下限的最大值。
  - 跨度 123（在 113 和 133 中间）→ 取大的那个。
  - 正面边 220 且有边界证据 → `CARTON_SIZE_MISMATCH`，退回最大尺寸。
  - `carried_box` 与分配结果一致。
- **配置校验：** 三个开关 basis 必填，NATIVE 流程拒绝。

另外跑现有的定向回归：`test_default_size_support_record_20261207.py`、stack_support、vision_policies、geometry_robustness、detach_transfer_one_segment、observation_release_separate、single_carton_planner、software_gap_round2、round4。报告时与改动前的失败清单对比。

## 5. 回放验收

**怎么跑：**

- 命令：`tools/replay_single_carton_record.py <记录> --plan-cycle-entry`，加 `ECO65_TIMING=1`。
- **不要加 `--frozen-scene`**：箱体恢复和场景都要重算，否则本任务的改动不会生效。
- 每条跑 1 次，规划时间只作参考；动作时长是计划的确定输出，不用重复。

**记录：** 0a 全部 25 条，加现场 be8ad081（作业 d1845009，两箱）。

**变体：** 全部从当前现场变体 `single_carton.field_obsR_20261207_default_size.json` 派生，MoveIt 前缀与它相同。

| 代号 | 内容 |
|---|---|
| V0 | 原样，作为基线（必须重跑，不要用 q20261206r3c 的旧数，那是最大尺寸规则下的结果） |
| V1 | V0 + `support_front_policy` |
| V2 | V1 + `detach_pull_extent` + `detach_outward_clearance_m: [0.06]` |
| V2b | 同 V2，但间隙为 `[0.06, 0.10]` |
| V3 | V2 + `thickness_check`，即新变体 `single_carton.field_obsR_20261208_support_front_pull.json` |

**每条记录报告以下各项，并按“高箱 20 / 矮箱 5 / be8ad081”分组汇总：**

- 是否 PLAN_READY、plan_ready_s；
- 目标包络尺寸，以及厚度的来源：默认值、校核放大、实测、退回最大尺寸；
- 用了哪个外拉档、外拉直线长度、detach_transfer 段时长和直线段 `split_time_s`；
- 用了第几个释放点；被拒释放点按原因分开计数：自身支撑体、左挡板 072、其他；
- 每个改过的支撑体：原外凸、移动量、是否对齐；
- 转运中被抓箱到自身支撑体的最小距离（从发送轨迹审计记录读取，或用同一几何单独算）。

**通过标准：**

- a) V3 下 25/25 PLAN_READY。V0 能出计划的，任何一个变体都不许变成出不来；出不来的必须列出原因（见证对、路径比例、距离）。
- b) 5 条矮箱在 V3 下都用 6 cm 档，第一个释放点（order 0）就通过；自身支撑体造成的转运直线拒收为 0。
- c) 25 条合计，因“携箱碰自身支撑体”被拒的释放点为 0（同时报出 V0 的数）。左挡板 072 等其他原因单列。
- d) 外拉直线长度：高箱约等于包络厚度 + 0.06，约 0.18 m；矮箱约 0.24 m。detach_transfer 段时长和 split_time_s 要与 V0 对比。
- e) 支撑体几何：目标横向处，顶面前棱与上箱实测正面的差 ≤ 2 mm；高出支撑面的部分为 0；`LOWER_FRONT_NOT_ALIGNED` 的次数和差值全部列出。每条记录的原外凸要与附表对得上，差值在 ±3 mm 以内，超出的要说明原因。
- f) 矮箱转运中离自身支撑体的最小距离 ≥ 10 mm（估算值 19.6–22.5 mm）。低于 10 mm 的列出来。
- g) V2b 中 10 cm 档被用到的次数，期望为 0。如果 > 0，列出帧号和原因，交给用户决定是否保留兜底档。
- h) 三个开关全关时，25 条的 boxes、场景、计划与 V0 逐位相同。
- i) be8ad081 两箱在 V3 下都 PLAN_READY。报告释放点、离 072 的最近距离，以及右箱是否还出现 `SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION`。

**如果结果和估算差得远**（例如矮箱仍然被拒）：停下，附上原生记录（见证对、路径比例、距离）汇报。**不要靠调阈值或调间隙去凑结果。**

## 6. 不做的事、不变的东西

- 不改任何阈值：1.5 mm 转运间隙、0.4 mm 支撑面穿入、离挡板 2 cm / 1 cm、速度 0.10 rad/s、加速度 0.20 rad/s² 等都不动。
- 不改释放区域网格和筛选顺序（LINE_FIRST）。
- 不改 `missing_boundary_policy` 的默认尺寸和默认朝向，也不改 `payload_support_contact`（那一项需要原生能力，另行处理）。
- 携箱转运 J1 方向不改。现在转运已经是一条关节直线，走近的一侧，25 条的 J1 变化都在 +30°～+107°，没有顺时针搜索。
- 不改 active 现场配置，不建现场树，不启动界面，不连设备。
- 两块方案不需要改原生。如果必须改原生：进新前缀（dev20 起）；每次原生提交前跑 `m710_clearance_test` 的 optimized/reference 两种，以及 `tools/check_eco65_single_carton_native.py`。

## 7. AGENTS.md 记一节（放在最上面，英文，与现有各节一致）

```markdown
# December 7 own support front vertical and aligned, pull by the extent along the pull, thickness check (current active override)

User decisions 2026-12-07 (after the 0a analysis: 96 of 125 rejected release points were the five
long-edge-inward records 21610fb9, a4fd78b6, bf0ab8b6, ca7aee32, f2482243, all hitting their own
support on the transfer line). Everything of the earlier December 7 sections stays in force.

- "在真实场景中，上层箱子和下层支撑体沿在x轴最大值处是对齐的", "支撑体去掉倾斜外凸（正面竖直），让顶面前棱
  和上箱正面对齐": `geometry.support_front_policy {mode: VERTICAL_ALIGNED_TO_UPPER_FACE,
  alignment_tolerance_m: 0.05, basis}`. The possible-lower-body box of `infer_supports` and
  `general_supports` was aligned with the fitted (2-4 deg tilted) support plane, so its front leaned
  out by height x tan(angle): the top-front edge stood 15-47 mm (median 29) in front of the upper's
  measured face at the target. Now: front a vertical plane through the upper's measured bottom-front
  edge (when the lower's own front bound is within 0.05 m, else vertical at that bound, recorded
  LOWER_FRONT_NOT_ALIGNED), top still the support plane, nothing above it; built as a top slab
  (plane pose) plus a body (vertical front).
- "外拉 = 厚度 + 6 cm，对高箱是ok的", "矮箱的余量定 6 cm": `detach_pull_extent {mode:
  ALONG_PULL_DIRECTION, basis}` - the straight pull is the envelope's extent along the face normal
  plus the clearance (was its largest extent; also the merged segment's straight minimum); the new
  variant has `detach_outward_clearance_m: [0.06]`.
- Thickness check (answer to "如果厚度测得不准，要怎么办"): `missing_boundary_policy.thickness_check
  {mode: GROW_TO_TYPE_EDGE, tolerance_m: 0.012, basis}` - own measured thickness above the default
  by more than the tolerance takes the carton-type edge that covers it (THICKNESS_GREW_TO_TYPE_EDGE);
  an evidenced face edge matching no type edge falls back to the maximum extent and the largest-extent
  pull (CARTON_SIZE_MISMATCH); an edge without boundary evidence is a lower bound (largest consistent
  edge); midway spans take the larger; `carried_box` uses the same per-axis assignment.
- Explicit switches, default off, PYTHON planning flow only; new dated variant
  `single_carton.field_obsR_20261208_support_front_pull.json` (= `..._20261207_default_size.json`
  + the three). No threshold, release grid or J1 rule changed; the active field configuration is
  unchanged. Physical acceptance NOT_RUN.
```

数字（外凸范围、回放结果）以你实测为准，写进去之前核对。

## 8. 证据与提交

- 证据目录 `docs/evidence/20261207_support_front_pull/`，放这些内容：
  - README（中文）：做了什么、对比表（V0–V3）、通过标准逐条的结果、没跑或没验证的项；
  - 回放摘要；
  - 新变体副本；
  - 本任务文件副本。
- 只提交本任务改的文件。提交信息说明三个开关和新变体，末尾按你自己的署名惯例。
- **只提交到本机，不推送**，除非用户另外说。

## 9. 汇报（中文，给用户）

- 提交号、改了哪些文件、单元测试结果（与改动前的失败清单对比）；
- V0–V3 对比表：按高箱、矮箱、be8ad081 三组，逐条列出通过标准 a–i 的结果；
- 每条的支撑体原外凸与移动量，以及 `LOWER_FRONT_NOT_ALIGNED` 的情况；
- 外拉缩短量和 detach_transfer 段时长的变化；
- 1.2 节里其他种类支撑体的测量结果，以及是否改了；
- 回放期间测量队列的状态；
- 任何跳过、或没按本文做的地方，以及原因。

---

## 附表：0a 25 条的实测正面与支撑体外凸（Claude 离线核对，供第 1、3 节自检）

- “实测正面”指测量盒在正面内两个轴的跨度（mm，测量盒，不是包络）。
- “侧面实测厚度”指测量盒沿正面法向的厚度，“单面”表示没测到侧面。
- “外凸”指在目标横向位置，支撑体顶面前棱比上箱实测正面底边靠机械臂的距离（mm）。有两个支撑体时用“/”分开。

| 记录 | 朝向 | 实测正面 | 侧面实测厚度 | 应配厚度 | 外凸 |
|---|---|---|---|---|---|
| 0289b141 | 高箱 | 168×133 | 80 | 113 | 23 |
| 16729295 | 高箱 | 166×130 | 71 | 113 | 34 |
| 21610fb9 | 矮箱 | 106×130 | 154 | 175 | 29/33 |
| 351f1175 | 高箱 | 165×129 | 58 | 113 | 31 |
| 3709759c | 高箱 | 174×133 | 55 | 113 | 28 |
| 3ce03836 | 高箱 | 169×132 | 66 | 113 | 17 |
| 3d6ec7b8 | 高箱 | 167×130 | 64 | 113 | 44 |
| 420ff275 | 高箱 | 173×135 | 54 | 113 | 20 |
| 4503c9b9 | 高箱 | 132×173 | 单面 | 113 | 34 |
| 605c05c3 | 高箱 | 165×130 | 74 | 113 | 34 |
| 8e3bee4a | 高箱 | 131×169 | 单面 | 113 | 16 |
| 98dc1d9d | 高箱 | 131×173 | 单面 | 113 | 15 |
| a4fd78b6 | 矮箱 | 105×131 | 152 | 175 | 24/27 |
| bf0ab8b6 | 矮箱 | 104×130 | 156 | 175 | 24/27 |
| c2d4e64c | 高箱 | 175×132 | 41 | 113 | 18 |
| c3752a7c | 高箱 | 132×175 | 单面 | 113 | 32 |
| ca7a7716 | 高箱 | 173×129 | 47 | 113 | 27 |
| ca7aee32 | 矮箱 | 106×130 | 153 | 175 | 34/34 |
| cbf75e19 | 高箱 | 167×130 | 53 | 113 | 19 |
| cd9da9ce | 高箱 | 165×129 | 72 | 113 | 32 |
| ee697260 | 高箱 | 167×130 | 68 | 113 | 44 |
| f11ee239 | 高箱 | 164×130 | 80 | 113 | 33 |
| f2482243 | 矮箱 | 105×130 | 157 | 175 | 25/30 |
| f3af28e1 | 高箱 | 171×133 | 78 | 113 | 47 |
| ffbc8032 | 高箱 | 176×135 | 54 | 113 | 34 |

数据来源：`outputs/software-gap-20261203/q20261206r3c-e2a85f7/0a-base/rep1/*/complete-plan-NOT-EXECUTABLE.json` 和 `native-scene-<目标>.json`，脚本为 `outputs/viz/timing_3d_20261206/whatif/overhang_all.py`。3d6ec7b8、ee697260、f3af28e1 的外凸最大（44–47 mm），建议先看一眼这三条的图像，确认现场确实是对齐的。
