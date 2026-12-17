# 2026-12-17 承载能力与被动吸盘邻箱判断挪到预检之后（只算进入完整规划的候选）

用户 2026-12-17 对"预检之前也在算所有候选。承载能力评估和被动吸盘邻箱判断对 28–36 个候选全都算一遍"："我觉得不合理"，随后"按方案改"。

## 改了什么

`SinglePlanner.search_box`（`src/unloading_sim/workbench/single_carton/planner.py`）：

- 承载能力为只记录（`holding_capacity.check_mode` 不是 `ENFORCED`）且规划为 PYTHON 流程时：生成候选后不再逐个算承载能力和被动吸盘邻箱。
  预检 → `top_placement_cap` → 只对留下来进入完整规划的候选计算这两项 → 按原排序键排序。
- 等价性理由：只记录模式下两项都不剔除候选，只在终态全部通过的候选之间排序；`top_placement_cap` 只按生成顺序和终态是否全部通过选位置，与排序键无关。
  因此保留的集合相同；对保留子集做稳定排序，与"先全排再过滤"的相对顺序相同。
- 承载能力为 `ENFORCED`（失败会在预检前剔除候选）或 NATIVE 流程（复合请求读取这两项）：照旧对全部候选先算，行为不变。
- 记录：`<目标>-candidates.json` 中推迟的候选写 `holding_capacity.status = DEFERRED_UNTIL_AFTER_SCREEN`；新增 `<目标>-ranking-inputs.json`，列出已预检、已计算、未计算的候选序号及已计算候选的两项结果。
  `candidate-priority.json` 内容不变。出计划前对实际发送轨迹的承载检查（`holding-capacity-final.json`）不变。
- 新增计时段 `search.ranking_inputs`、`search.passive_cup_neighbour`。

没有改任何阈值、判据、候选生成或排序规则；原生代码未改（dev23）。

## 验证

- 单元测试 `tests/test_ranking_inputs_after_screen_20261217.py`（9 例）：同一组假候选分别按强制模式（旧路径）和只记录模式（新路径）跑 `search_box`，
  max_placements 1 / 2 / 无、部分候选终态未通过的组合下规划顺序一致；新路径只对进入规划的候选调用两项计算。
  另跑 `tests/test_single_carton_capacity_planning.py`、`tests/test_top_grip_one_placement_20261217.py`、`tests/test_single_carton_cup_body_passive.py` 全过。
- 离线重放（本机，现场界面未开，`--frozen-scene`，ROS_DOMAIN_ID 77，install/moveit-dev23，nice 5）：最近 5 次现场顶吸记录，
  同一配置（各自现场树当时的配置，相对路径改成现场树绝对路径），旧版 = 用 c3dac05a 的 `search_box` 替换（`run_replay.py`，OLD=1），新版 = 本次代码。
  重放输出目录里没有历史库，两边都不用历史继承（与现场不同，但新旧一致）。

| 记录 | 选中候选（旧 / 新） | 排序记录、释放点、各段点数与时长、各段探测路径文件 | 预检开始（旧 → 新） | 规划总计（旧 → 新） |
|---|---|---|---:|---:|
| d480b523 | 1 / 1 | 完全一致 | 3.6 → 2.8 s | 32.75 → 32.67 s |
| a3d790dc | 7 / 7 | 完全一致 | 5.3 → 1.4 s | 32.11 → 24.67 s |
| 1d1bddc7 | 1 / 1 | 完全一致 | 10.2 → 3.9 s（第二次 5.2 → 1.4 s） | 44.93 → 64.35 s（第二次 45.61 → 26.83 s） |
| 470c5790 | 33 / 33 | 完全一致 | 6.6 → 1.9 s | 16.12 → 11.68 s |
| cf821db5（只搜 carton-1，`--targets 1`） | 13 / 13 | 完全一致 | 4.9 → 1.7 s | 20.74 → 18.11 s |

- "预检开始"是重放日志里"并行预检"一行的时间（从规划入口算起），包含载荷原位检查、候选生成，旧版还包含两项全量计算。新版每箱提前 0.8–6.3 s。
- 规划总计受机器负载影响很大（重放期间负载 7–10）：1d1bddc7 第一次新版慢 19 s，计划完全相同，第二次新版快 19 s。总计的差值不能当作本项收益，
  本项可归因的只有"预检开始"的提前量。
- cf821db5 不加 `--targets` 时，重放先搜 carton-0，新旧版都在它的预检里用完 74 s 预算（BUDGET_EXHAUSTED_IN_SCREENING，30 个候选都未检完），
  失败方式相同（`old-cf821db5-all.log` / `new-cf821db5-all.log`）；现场当时规划的是 carton-1。
- `compare-output.txt` 是比对脚本 `compare.py` 的输出；`cf821db5-ranking-inputs.json` 为新版记录样例（36 个候选只算了 12、13 两个）。

未做：现场树未更新，未在真机上跑；正吸只有一个候选，不受影响，未单独重放。顶吸预检窗口里对所有候选先查接近直线和过渡段（证据
`20261217_field_planning_latency` 第一条建议）是另一项，本次未动。Physical acceptance NOT_RUN。
