# 2026-12-07 现场决定：缺边按默认尺寸；被抓箱子与支撑体的碰撞只记录

## 起因

现场作业 d1845009（现场树 `20261207-c3051ff`，变体 `_ui_sweep`，帧 be8ad081）：两个箱子都没有完整计划。
- **左箱（检测 2）：** 左边缘这次没有边界证据（12-05 同一箱靠颜色边界找到），按"缺失边界、取最大尺寸"往左放了 7.2 cm（y 到 −0.308）。
  6 cm、10 cm 两种外拉距离下的 21 个释放点，带箱转运时全部在路径约 30–45% 处碰到左侧挡板 `layout_part_072`。
- **右箱（检测 3）：** 两档外拉都在外拉结束那一刻 `SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION`
  （支撑体 `rgbd_observed_7_17_11_s0_adj0_rest_…_carton-3_1`，未解析体积的接触面）。

## 用户决定（2026-12-07）

- "缺失边界、取最大尺寸这条要取消掉，缺失边界，按默认尺寸"；默认尺寸先选 170×128×101 mm（`geometry.prior_size_m`），
  同日改为"长175mm×宽133mm×高113mm"，并说明"最近的测试都是长宽这一面面向机械臂"（厚度固定取高 113 mm，长、宽按实测跨度对应）。
- "与支撑体的碰撞，只记录，不否决"；范围选"只限被抓的箱子"。

## 实现（显式开关，缺省关，只在 PYTHON 规划流程）

- `geometry.missing_boundary_policy {mode: DEFAULT_SIZE, size_m, basis}`（`measured_envelope.py`）：
  - 没有边界证据的边 = 对边 + 该轴默认尺寸，至少到实测边 + 像素余量；
  - 可见面两轴取与实测跨度最接近的两个默认尺寸，厚度取剩下的一个；
  - 自由射线、阴影、接缝、颜色边界只有更紧时才替换它；箱子自身回波仍可让包络变大；
  - 每条边记录 `default_size`（默认值、原来按最大尺寸会到哪里、依据），包络记录 `missing_boundary_policy`。
- `payload_support_contact {mode: PAYLOAD_SUPPORT_CONTACT_RECORD_ONLY, basis}`（`planner.py`）：
  - 带载阶段的每个原生请求里，被抓箱子与所有支撑体（叠箱支撑、实测支撑、未解析体积的支撑片、本箱自己的脱垛支撑，
    但实测相邻箱的接触面除外）设为允许对，支撑平面判据不放进请求；
  - PLAN_READY 后按原判据重查每段带载路径，只写记录（`*-payload-support-contact.json`、`record-only-audits.json`），不改决定；
  - 机械臂、工具、吸盘照常判；不带载的阶段不变。
- 新变体 `single_carton.field_obsR_20261207_default_size_support_record.json`（本目录有副本）= `_ui_sweep` + 两个开关。现场在用的配置未改。

## 今天这一帧的箱体恢复（`missing_default_frame.py`，串行）

| | 原规则（最大尺寸） | 缺边按默认尺寸 |
|---|---|---|
| 左箱 包络 | 198 × 207 × 206 mm，y −0.308..−0.096 | 187 × 151 × 107 mm，y −0.250..−0.096 |
| 右箱 包络 | 149 × 210 × 206 mm | 149 × 201 × 107 mm |
| 成箱 / 拒收 | 2 箱 / 检测 0、1 未界定，4 在工作范围外 | 相同 |

## 测试

- 新测试 `tests/test_default_size_support_record_20261207.py` 5 个通过：开关校验、默认尺寸分配、单面厚度按默认、带载请求放开支撑体、
  只记录复查能还原原请求、不带载阶段不变。
- 定向回归：vision_policies、geometry_robustness、cup_body_passive、arm_gate_mast、detach_transfer_one_segment、
  observation_release_separate、single_carton_planner、ui_process_work_round3、variable_geometry、stack_support、
  software_gap_round2：333 个通过，1 个失败。
  - 失败的是 `test_software_gap_round2_20261205.py::test_parallel_box_recovery_returns_the_serial_boxes_in_order`，与本次改动无关：
    HEAD 的 `perception.py` 就这样调用，测试桩 `_SyncPool.submit` 在第三轮 5.4（`977909b`）加 `options` 参数时没跟着改；
    这个测试文件现在有另一会话未提交的改动，本次不动。

## 今天这一帧的离线重放（现场界面关闭后，2026-12-07 10:32–10:36，新树 `20261207-9a7d815`，dev19）

`tools/replay_single_carton_record.py <be8ad081 记录> --plan-cycle-entry`（重新做箱体恢复、场景和生产 plan_cycle），摘要副本在 `replay/`（完整报告在 `outputs/field-20261207-default-size-support/`）。

| 变体 | 目标 | 结果 |
|---|---|---|
| 两个开关都开 | 2,3 | `loaded-release:SINGLE_CARTON_EXTRA_COLLISION_PERMISSION`：原生规划进程逐条核对允许对，Python 加的支撑体对被拒（13 s） |
| 只开缺边按默认尺寸 | 2（左箱，先试） | **PLAN_READY 16.9 s**，释放点 (−0.10, −0.28)（第 4 个点），带箱离左侧挡板最近 26 mm |
| 只开缺边按默认尺寸 | 3（右箱单独） | **PLAN_READY 17.4 s**（厚度 206 → 107 mm 后外拉终点变了，不再压到那块接触面） |

默认尺寸改为 175×133×113 mm（长宽面朝机械臂，厚度取高）后再放一次（10:43–10:45，现场树 `20261207-a96a611`，与另一会话的计时队列可能重叠，时间仅供参考）：

| 变体 | 目标 | 包络（左 / 右，mm） | 结果 |
|---|---|---|---|
| `single_carton.field_obsR_20261207_default_size.json` | 2,3（先左箱） | 185×151×119 / 149×187×119 | **PLAN_READY 24.6 s**，释放点 (−0.10, −0.28)（第 4 个点） |
| 同上 | 3（右箱单独） | 同上 | **PLAN_READY 19.4 s**，释放点 (−0.10, −0.30)（第 1 个点） |

- 结论：开关 B（支撑体只记录）要改原生规划进程才能生效：加原生能力 `payload_support_record_only_v1`，
  按 `single_carton_contact.payload_support_record_only.object_ids` 在支撑体之后追加允许对。
  Python 侧已按这个顺序生成请求；没有这个能力时，`worker_ready` 在启动时就报
  `NATIVE_WORKER_UPDATE_REQUIRED_FOR_PAYLOAD_SUPPORT_RECORD_ONLY`，不会等到每次规划才失败。
- 现场树（原 `20261207-9a7d815`，改名为 `20261207-a96a611` 并切到 a96a611）的启动脚本改用只开开关 A 的变体 `single_carton.field_obsR_20261207_default_size.json`（本目录有副本）。
- 两箱同帧批量（第二箱在预测场景上）没有重放：`tools/batch_feasibility.py` 用保存的几何，不重做箱体恢复。

## 未运行 / 未验证
- 真机未运行，物理验收 NOT_RUN。默认尺寸 170×128×101 mm 待卷尺核对；比默认尺寸大的箱子可能超出包络。
