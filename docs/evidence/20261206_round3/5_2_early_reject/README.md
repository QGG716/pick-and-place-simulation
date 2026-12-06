# 5.2 / 5.3 / 5.4 箱体恢复：统计、提前判拒、结果不变的提速；5.5 场景计时（2026-12-06 至 07，D11）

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
- 2 帧冒烟：串行 = pickle = 共享内存，逐字节相同；全量计时见第 6 节。

## 6. 安静机器上的计时（`../scripts/queue_5_box.sh`，2026-12-07 01:54–02:29）

- 输出 `outputs/software-gap-20261203/q20261206r3d-273b140/`，副本在 `measurements/`（`transport-base.json`、
  `transport-early-vec.json`、`scene.json`、`queue_5.log`）。
- 测量树 `273b140`，合并变体 20261207。54 帧，每帧 3 次取中位，4 个子进程。
- 只在别的队列都结束、负载 < 2 时跑。
- 机器：i5-12500H（4P+8E，16 线程），内核 6.8.0-149-generic，`PREEMPT_DYNAMIC`，`preempt=full`。

箱体恢复，每帧时间（s，中位 / p95 / 平均）：

| | 串行 | 4 子进程，pickle 传输 | 4 子进程，共享内存 | 54 帧逐字节相同 |
|---|---|---|---|---|
| 不开选项（第二轮基线） | 1.839 / 2.100 / 1.678 | **1.013** / 1.247 / 0.956 | 1.021 / 1.290 / 0.953 | pickle 54、共享内存 54 |
| 提前判拒 + `PYTHON_VECTORIZED` | 1.390 / 1.803 / 1.289 | **0.744** / 1.070 / 0.710 | 0.745 / 1.040 / 0.698 | pickle 54、共享内存 54 |

- 5.2 + 5.3 两个结果不变的选项：并行后每帧 1.01 → 0.74 s（−0.27 s，−27 %），54/54 逐字节相同。
- **5.4 共享内存没有收益**（1.013 → 1.021 s，0.745 → 0.744 s，都在噪声内）。传输不是剩下那 0.4 s 的来源。
  并行时间约等于最慢的那个子进程：每帧 4–6 个检测分到 4 个子进程，被拒检测单个就要 0.5–0.8 s，负载不均。
  所以 `box_recovery_transport` 保持缺省（pickle），共享内存不写进变体。
- 再往下要么让单个检测更快（C++，第四轮 2.2 已做 RANSAC 内环和自由射线见证），要么让负载更均（第四轮在测 6 / 8 个子进程）。

场景构建 `build_scene`（5.5，`scene_build_implementation: PYTHON_VECTORIZED`）：

| | 每帧中位 | 54 帧逐字节相同 |
|---|---|---|
| PYTHON | 1.353 s | — |
| PYTHON_VECTORIZED | **1.155 s**（−0.20 s，−15 %） | 54 / 54（障碍物列表、体素、支撑体） |

- 第四轮在此基础上又做了 `PYTHON_FAST`（20 帧相同，1.416 → 1.270 s，见 `../../20261206_round4/`）。
- 5.5 的 C++ 部分交给了第四轮（D12 第 1 项）。

**写进哪个变体：**
- 提前判拒、`PYTHON_VECTORIZED`（箱体恢复）、`PYTHON_VECTORIZED`（场景）都满足"结果不变 + 收益超出噪声"。
- 本轮没有另做第三轮的现场变体，避免和第四轮的 `..._20261208.json` 并行出两个候选。按 D12，第四轮的新变体只收通过等价且收益
  超过 0.17 s 配对噪声的开关，这三项会在那里一起评估（第四轮的 `_r4_percep_r3` 变体就是这三项，另加共享内存传输）。

## 未做 / 未验证

- C++ 版箱体恢复（`NATIVE_LIBRARY`）本轮未做：成箱检测的 72 % 在 `conservative_envelope`，被拒检测剩下的大头是 `measured_instance` 与 `observed_surface`，两者都用 numpy `Generator.choice`（PCG64）做 RANSAC，C++ 要逐位复现 numpy 随机流才能到舍入相同，工作量大。2026-12-06 晚移交第四轮（D12 第 1 项），第四轮已在 `2b06d65` 做了 RANSAC 内环和自由射线见证（`libm710_perception`，54 帧逐字节相同，缺省 PYTHON）。
- 现场配置未改；开关只在带日期的变体里打开后才会生效。真机未运行，物理验收 NOT_RUN。
