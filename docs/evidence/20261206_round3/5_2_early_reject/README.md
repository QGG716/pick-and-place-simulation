# 5.2 / 5.3 / 5.4 箱体恢复：统计、提前判拒、结果不变的提速（2026-12-06，D11）

## 数据

- 帧：54 帧现场帧（`records.txt`）＝ 11-30 现场树 43 帧 + 12-02 树 5 帧（这 48 帧即"4f 的 48 帧"，含 0a/0f 的 25 条）+ 12-05 树 6 帧（近期现场帧，含 eb2f57f6、bfde2bd3 两次作业的批首帧）。
- 配置：合并后变体 20261207（几何部分与现场配置相同）。
- 工具：`tools/box_recovery_stats.py`（每个检测单独计时 + cProfile 拆分）→ `box_recovery_stats.json`；`scripts/check_box_recovery_r3.py`（逐帧核对）→ `check_54_frames.json`。
- 计时在另一队列运行时测得（机器负载 4–5），绝对值偏大，比例可信。

## 1. 统计（第 1 步）

| | 数量 | 合计 | 中位 | p95 |
|---|---|---|---|---|
| 检测（每帧平均 4.6 个） | 246 | | | |
| 未进恢复（重复掩码、工作范围外） | 26 | | | |
| 恢复成箱 | 88 | 31.8 s | 0.351 s | 0.453 s |
| 被拒 | 132 | **65.2 s（67 %）** | 0.484 s | 0.771 s |

- **拒收原因：132 个全部是 `HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD`**：测量失败后，回退的"可视界限"也给不出包络。
- 测量失败的原因（`measurement_failure`）：超过最大尺寸 63、贴图像边 45、可见面边界不全 8、掩码混邻箱 7、内点深度不足 6、无可信主平面 3。
- 可视界限：130 个有记录的被拒检测里，**正面界限全部无界**（所以必然拒收）；深度界限 69 个有界（见证点中位 1.34 m）、61 个无界（3 m 内 300 档全部扫完）。
- 被拒检测的时间分布（cProfile 累计）：`bound_visible_carton` 56 %（其中 `inward_bound` 49 %、`face_bounds` 7 %），`measured_instance` 26 %，`observed_surface` 18 %。
- 成箱检测的时间：`conservative_envelope` 72 %（自由射线/可见面见证、接缝、阴影、颜色边界），`_visible_planes` 18 %。

## 2. 被拒检测的结果被谁用到（第 2 步）

| 消费方 | 用到的字段 |
|---|---|
| `runtime.rejected` → 作业目标顺序、批队列（`continuous/job.py` `_item_from_rejected`：中左右、层、未解析箱占位） | `detection_index`、`reason`、`evidence.observed_face` |
| 场景构建 `site_scene.build_scene(unresolved_cartons=…)`：未知箱体可能体积 `possible_static_cells`、支撑推断 `stack_support.infer_supports / general_supports`、近目标细化 | `evidence.observed_face`、`evidence.visibility_bounds`（`front.bounded/bounds_uv_m`、`depth.bounded/upper_m`） |
| `size_policy.mark_incomplete_scene` | `detection_index`、`reason` |
| `runtime.classify`（有 site 的现场配置只用原因计数） | `reason`（无 site 时还用 `measured_face_size_m`，现场不走） |
| 拒收接触证据（PLAN_READY 后，只记录） | `evidence.observed_face` |
| `geometry.json` 记录 | 全部（只记录，不参与判定） |

所以：拒收必须保留 `observed_face` 和 `visibility_bounds` 原值；`inward_bound` 的深度界限即使正面无界也会进场景，**不能跳过，只能算快**。

## 3. 提前判拒（第 3、4 步，`box_recovery_early_reject`）

- **能证明的检查**：测量用的掩码（掩码减去嵌套实例，与 `measured_instance` 相同）有像素落在图像边 2 px 内时，`_recover_measured` 必在"贴图像边"那一步抛出 `BOX_ENVELOPE_CLIPPED_BY_IMAGE`，或在它之前抛出别的 `GeometryRejected`。所以测量必然失败，直接进原来的回退：`observed_surface` → `bound_visible_carton`。
- **只在 `observed_surface` 成功时用**：它返回的字段覆盖回退和所有消费方读的字段（`observed_face`、`plane_rms_m`、`plane_inliers`、`valid_depth_points`）；失败则走原路径。
- **证据变短**：被跳过的测量自身证据不记录；记录带 `early_reject: {status: EARLY_REJECT, rule, basis}`，`measurement_failure` 写 `EARLY_REJECT_MEASUREMENT_SKIPPED:…`。
- 例外（写明）：原路径若在测量里抛出非 ValueError 的异常（如 OpenCV 内部错误），原来整帧恢复失败；提前判拒不会走到那里。54 帧上没有出现。
- 54 帧逐帧核对（无子进程，串行）：**54/54 相同**（成箱逐字节、拒收序号和原因逐项、拒收的 `observed_face`/`visibility_bounds` 逐字节）；命中 57 个检测；串行合计 99.97 → 95.12 s（−5 %）。

## 4. 结果不变的提速（5.3，`box_recovery_implementation: PYTHON_VECTORIZED`）

- **inward_bound 向量化**：每个内伸档的顶点、投影、像素框与原来完全相同；所有在视野内种子的深度块一次取出（不足部分补齐并屏蔽），比较、最小、最大都是精确运算，取种子顺序上第一个满足的，与逐个循环逐位相同。
- 54 帧：**54/54 逐字节相同**；串行合计 99.97 → 83.78 s；与提前判拒同开 80.84 s（−19 %），每帧中位 1.88 → 1.49 s。
- 合成深度图 25 例单测（有界/无界都覆盖）逐位相同。
- `NATIVE_LIBRARY`（C++）保留，未实现：见"未做"。
- `ECO65_VERIFY_BOX_RECOVERY=1`：开关打开时同时跑原路径，按 D9 的箱体容差比较（位置/尺寸 1e-9 m、姿态 1e-9 rad；接受/拒收、序号、原因相同；拒收的消费方字段同容差），不一致抛 `BOX_RECOVERY_MISMATCH` 并记数。

## 5. 子进程传输（5.4，`box_recovery_transport: SHARED_MEMORY`）

- 每帧一块共享内存放深度、RGB 和全部掩码；子进程每帧拷出一次、算一次点云（与串行循环相同），再逐个检测调用原来的 `_recover_one`；父进程整帧做完后释放。
- 2 帧冒烟：串行 = pickle = 共享内存，逐字节相同；全量计时见队列结果。

## 未做 / 未验证

- C++ 版箱体恢复（`NATIVE_LIBRARY`）未做：成箱检测的 72 % 在 `conservative_envelope`，被拒检测剩下的大头是 `measured_instance` 与 `observed_surface`，两者都用 numpy `Generator.choice`（PCG64）做 RANSAC，C++ 要逐位复现 numpy 随机流才能到舍入相同，工作量大，本轮未开始。
- 现场配置未改；开关只在带日期的变体里打开后才会生效。真机未运行，物理验收 NOT_RUN。
