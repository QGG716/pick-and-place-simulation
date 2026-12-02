# 2026-12-02 观测位/释放区域分离：22 条真机记录离线重放

用户 2026-12-02 五条决定（观测位与释放位分开、释放点沿皮带前移、脱垛多拉 6–10 cm、关圆角过渡、释放位置在区域内不固定），并问"这样能否提升轨迹规划的效率"。实现说明见 `docs/eco65_real_site.md` 2026-12-02 一节。

## 方法

- 记录：现场目录 `~/eco65-field/20261130-f931b41-wip/outputs/single_carton` 中 12-01 有冻结观测、测得箱体、起点 J1 在 89–94° 的 22 条（`ffbc8032 3709759c c2d4e64c ee697260 3d6ec7b8 f3af28e1 c3752a7c cbf75e19 351f1175 cd9da9ce 8e3bee4a 420ff275 3ce03836 16729295 605c05c3 0289b141 f11ee239 a4fd78b6 21610fb9 ca7aee32 f2482243 bf0ab8b6`）。
- 工具：`tools/replay_single_carton_record.py <记录> --frozen-scene --plan-cycle-entry --prewarm-workers --start-arm-deg 60 -110 30 90 -87.3`：冻结场景（记录当时的几何和场景）、生产入口 `plan_cycle`（含 `Cycle.ready` 校验）、常驻进程预热后计时；起点 = 记录的 J1（相机视角不变）+ 观测起点的 J2–J6。主目录代码，`install/moveit-dev14`。
- 配置：
  - region：`outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json`（释放点 (-0.10, -0.30)，区域 x -0.16…-0.04、y -0.32…-0.28、2 cm，21 点）；
  - fixed：同上去掉 `position_region`（只用 (-0.10, -0.30)）；
  - pull6first：region 且 `detach_outward_clearance_m: [0.06, 0.10]`。
- 对照"现场"：同一批记录现场实际的规划耗时（events.jsonl）和计划运动时长（complete-plan.json）；现场当时是四段式循环（起点 = 释放位或带载返回到释放点），代码 f931b41 + 12-01 未提交改动。
- 脚本：`run.sh`、`summary.py`（本目录）；逐条结果 `results-*.txt`。原始输出 `outputs/single_carton_development/obsR-20261202/`（忽略目录）。

离线重放，不连设备、不发运动和阀门命令；计划都标 NOT_EXECUTABLE。物理验收 NOT_RUN。

## 结果（最终代码，`results-final-region-vs-fixed.txt`）

| | 现场实际 | 固定释放点 | 释放区域 |
|---|---|---|---|
| 出计划 | 19/22 | 20/22 | 22/22 |
| 规划耗时中位 / 最长 | 14.8 / 58.1 s | 10.7 / 16.4 s | 9.6 / 18.8 s |
| 运动时长中位 | 70.8 s（四段式，不含回观测位） | 89.8 s | 88.8 s |

- 区域让固定点失败的 0289b141、f3af28e1 出计划；3ce03836、8e3bee4a、c3752a7c、ca7aee32、a4fd78b6 在固定点下要放弃先搜的箱，区域下先搜的箱直接成功（前四条规划快 2.4–6.4 s）。
- 配置点能用的 13 条两者耗时相同。21610fb9、f2482243 的 6 cm 档在脱垛终点附近就撞相邻箱，区域把 21 个点筛完才放弃，多约 3 s。
- 过程版本：`results-region-v1-vs-fixed.txt`（第一版逐点串行筛、先 10 cm，慢案例 34–37 s）、`results-region10cm-vs-6cmfirst.txt`（先 6 cm 每圈少 1–4 s；其中 7 条失败是当时代码错误和运行中改文件触发的"输入已变"保护，已修，最终批次没有）。

## 去掉退离 6 cm 之后（用户"去掉退离6cm"，`results-final-no-withdraw.txt`）

五段循环，回观测位从释放位直接开始，已释放箱按竖直下落的落点留在回程场景里。22/22 出计划，规划中位 8.5 s、最长 17.9 s；一圈运动中位 81.6 s（六段时 88.8 s），回观测位 8.6–9.8 s。落点支撑：机架立柱 part_285 18 条、工作空间底面 4 条，落差 0.11–0.15 m（按碰撞包络）。
