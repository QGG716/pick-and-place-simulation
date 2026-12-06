# 2026-12-06 取走箱背后原帧没看到的空间：整块不加（实测）

用户决定（2026-12-06，经会话"连续作业1和2的改动展示"转达）：第 1 箱背后那块原帧没看到的空间（`batch_hidden_behind_<taken>`）
被剔除是合理的，"看不到就无法正确估计，而错误的估计会影响接下来其余箱的规划"；范围由用户选定："整块不加，且箱间复核先不做"。

## 实现（b969c0e，分支 feat/eco65-batch-unseen-behind-20261206）

- 开关 `continuous_job.batch.hidden_behind_taken: {mode: OBSTACLE | NOT_ADDED, basis}`；缺省 = OBSTACLE，`predicted_scene`
  的输出（含键顺序）与以前逐字节相同（测试）。
- NOT_ADDED：批内预测场景里不加 `batch_hidden_behind_<taken>`；它的位姿和尺寸照样记在 `batch_prediction.unseen_behind_taken`
  里，状态 `NOT_ADDED_NOT_SENSOR_FREE_SPACE`（不是传感器证明的空闲空间）。取走箱的包络照旧删除，支撑体裁剪、共用下层规则不变。
- 箱间复核（6d）不变，记录 `recheck: UNCHANGED_NOT_EXTENDED_TO_THE_UNSEEN_SPACE`：复核仍不统计批首帧表面后面的点。
- 读开关的地方：作业的批内预先规划（`ContinuousJob._start_preplan`）、`tools/batch_feasibility.py`（0f）、`tools/check_plan_process.py`。
- 变体（`outputs/workbench/`，不入库）：
  - `single_carton.field_obsR_software_gap_20261207_unseen.json` = 20261207 + NOT_ADDED（调试模式同 20261207）；
  - `_20261207_nodebug.json` = 20261207 但 `debug_near_target_obstacles: DISABLED`，开关缺省；
  - `_20261207_unseen_nodebug.json` = 调试模式关 + NOT_ADDED（仅测量用）。
  现场配置未改。

## 测量（队列 q20261206u-b969c0e，17:34–18:55，dev18，固定工作树 b969c0e）

0f = `tools/batch_feasibility.py`，25 个现场帧，每帧在批首帧上规划第 1 箱，再在预测场景上规划第 2 箱。参照
`q20261206r3a-93e5b9c/0f-merged`（变体 20261207，同代码不设开关；351f1175、8e3bee4a 两帧由 queue_3_3_fill 补齐）。

| 运行 | 调试模式 11-24 | 开关 | 成批 2 箱 | 第 2 箱失败原因 |
|---|---|---|---|---|
| merged（参照） | 开 | 缺省（OBSTACLE） | 22/25 | — |
| unseen | 开 | NOT_ADDED | 22/25 | — |
| nodebug | 关 | 缺省（OBSTACLE） | 7/25 | 6 帧与背后空间静止相交（GEOMETRY_UNCERTAINTY_BLOCKED_AT_REST）；2 帧脱垛碰 RGB-D 观测点 |
| unseen_nodebug | 关 | NOT_ADDED | 12/25 | 3 帧脱垛碰 RGB-D 观测点 |

- 调试模式开着时，开关不改变任何计划：25/25 帧逐箱相同（`0f-unseen-vs-merged.json`）。原因：11-24 调试模式本来就把下一目标附近的
  障碍去掉，背后空间也在其中。
- 调试模式关掉时，开关让第 2 箱从 7 帧增加到 12 帧（`0f-unseen_nodebug-vs-nodebug.json`）。351f1175、605c05c3、8e3bee4a、cd9da9ce、f11ee239
  这 5 帧原来因背后空间与第 2 箱包络静止相交失败（f11ee239 间隙 0.00 mm，要求 1.5 mm），现在都能规划。第 6 帧 16729295
  不再碰背后空间，但脱垛时碰到 RGB-D 观测点（rgbd_observed_8_14_3_s9），仍然失败。没有哪一帧因为开关变差，第 1 箱在两组里完全相同。
- 调试模式关掉时，剩下比参照少的 10 帧都与开关无关，开不开开关结果相同：
  - 3709759c、f3af28e1：两个目标的第 1 箱都失败（脱垛碰 RGB-D 观测点），整批 0 箱；4503c9b9 在参照里本来就只有 1 箱，这里也是 0 箱；
  - 21610fb9、a4fd78b6、ca7aee32、f2482243、ffbc8032：队列第 1 个目标规划失败，第 2 个目标作为第 1 箱成功后队列就空了，只有 1 箱；
    21610fb9、ffbc8032 失败的目标是脱垛碰 RGB-D 观测点，另外 3 帧的原因没有逐一查；
  - 16729295、c3752a7c、ca7a7716：第 2 箱脱垛碰 RGB-D 观测点。
  所以，不开调试模式时，限制成批的主要是批首帧里目标附近的 RGB-D 观测点。背后空间是另一回事，这个开关只处理背后空间。
- 计时不比较：开关只影响第 2 箱的场景；第 1 箱规划时间的差别（unseen 中位 4.87 s，参照 5.54 s）来自两次运行时的机器负载不同。
- 定向 pytest（`test_batch_unseen_behind_20261206.py`、`test_software_gap_20261203.py`、`test_software_gap_round2_20261205.py`、
  `test_continuous_job.py`）：157 passed。

文件：`measurements/0f-frames.json`（每帧每次运行的队列、箱数、失败原因，`scripts/frames_unseen.py` 生成）、`0f-summary.json`、
两个对比 JSON、`pytest-directed.log`、`queue.log`；队列脚本 `scripts/queue_unseen.sh`。

## 队列守护的修正

另一个会话起的假 IO 冒烟会启动独立规划进程 `python -m unloading_sim.workbench.single_carton.plan_process`。它也匹配"现场界面在运行"
的判断模式，结果误杀了另一个会话的两帧。本队列在开始干活前已改为排除该进程（先起新队列再停旧的等待进程，没有空档）；
带独立规划进程的现场界面仍由界面自己的命令行识别。

## 未运行 / 未验证

- 箱间复核没有扩展到背后空间（用户决定先不做）：复核看不到批首帧表面后面的东西，背后空间里如果真有东西，复核也发现不了。
- 现场配置未改；分支未合并到 feat/v0.6-eco65-ubuntu-real-integration，未推送。
- 未做原生改动，不需要原生检查。真机未运行，物理验收 NOT_RUN。
