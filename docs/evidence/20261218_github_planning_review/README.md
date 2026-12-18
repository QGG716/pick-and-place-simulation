# ECO65 集成分支规划耗时复核 · 2026-12-18

**仍未解决每箱长时间规划的问题。** 旧现场出计划的 8 箱在合并配置下全部重新出计划，正吸中位数 13.00 → 8.98 秒，顶吸 25.89 → 15.15 秒，合计 23.96 → 13.58 秒。每一箱仍超过上次建议的第一阶段参考值（正吸 5 秒、顶吸 10 秒）。左侧是现场记录，右侧是本机离线复算。配置和运行条件有变化，不能用差值承诺现场提速幅度。

核对 [GitHub 集成分支提交 5c8b63bd](https://github.com/QGG716/pick-and-place-simulation/commit/5c8b63bded42662a5d6c143c4e48c131c2abfa46)。实际复跑使用 [eec482ed](https://github.com/QGG716/pick-and-place-simulation/commit/eec482ed68791974609c325b593ce36f1048354b)，两者只差合并说明、离线复测材料和三维查看器，规划源代码、原生端、测试和两个离线入口没有差异。现场启动脚本最后选中 20261217-3dd040c 和 moveit-dev23。测试使用[合并配置生成规则](https://github.com/QGG716/pick-and-place-simulation/blob/5c8b63bded42662a5d6c143c4e48c131c2abfa46/docs/evidence/20261218_merged_trunk/make_variant.py)对应的 Gemini 标定配置和 moveit-dev24。多个开关缺省不生效，更新源码不会自动替换现场树。全程未改现场配置，未下发轨迹，未做物理验收。

## 上次六项建议的落实情况

| 项目 | 判断 | 核查证据 |
|---|---|---|
| 顶吸按需预检 | 部分解决 | [按生成顺序并行预检](https://github.com/QGG716/pick-and-place-simulation/blob/5c8b63bded42662a5d6c143c4e48c131c2abfa46/src/unloading_sim/workbench/single_carton/planner.py#L6428)，位置足够后停止派发、取消在途工作。5 箱仍生成 158 个候选。接近直线和过渡段请求记录从 256 份降到 138 份，含取消记录。仍会为最后舍弃的候选做部分接近搜索。 |
| 被动吸盘邻箱计算 | 主要浪费已消除 | [推迟排序数据计算](https://github.com/QGG716/pick-and-place-simulation/blob/5c8b63bded42662a5d6c143c4e48c131c2abfa46/src/unloading_sim/workbench/single_carton/planner.py#L6599)，在 Python 流程、承载力仅记录的条件下，5 箱只有 10 个候选计算承载和邻箱信息。未添加空间包围盒索引。 |
| 重复传输碰撞许可列表 | 已解决本次配置的传输问题 | [原生推导](https://github.com/QGG716/pick-and-place-simulation/blob/5c8b63bded42662a5d6c143c4e48c131c2abfa46/src/unloading_sim/workbench/single_carton/planner.py#L2515)要配 dev24。8 箱候选目录 678 份请求指定 NATIVE_FROM_SPEC，0 份带完整列表。原生端按请求生成列表。[仓库独立对照](https://github.com/QGG716/pick-and-place-simulation/blob/5c8b63bded42662a5d6c143c4e48c131c2abfa46/docs/evidence/20261217_native_pairs/README.md)报告 8 箱合计 168.4 → 133.1 秒，不能与其他优化的降幅相加。 |
| 重复作业利用历史 | 仍未实现整轨迹复用 | [继承记录](https://github.com/QGG716/pick-and-place-simulation/blob/5c8b63bded42662a5d6c143c4e48c131c2abfa46/src/unloading_sim/workbench/single_carton/planner.py#L6798)主要用于逆解初值、候选优先级与释放选择。3 次正吸全命中，2 次顶吸命中。当前场景下仍走路径规划与验证。 |
| 脱离和合并轨迹的重复检查 | 仍有开销 | [脱离转运合并](https://github.com/QGG716/pick-and-place-simulation/blob/5c8b63bded42662a5d6c143c4e48c131c2abfa46/src/unloading_sim/workbench/single_carton/planner.py#L5746)前后仍有检查。6264ddda 原脱离与合并轨迹分别约 1.40、1.65 秒，可并行，不能直接相加。圆角、重采样和阶段许可可能改变，只能复用条件完全一致的计算，最终发送轨迹仍需验证。 |
| 预规划提前结束 | 代码已加，现场收益待测 | [批内时间判断](https://github.com/QGG716/pick-and-place-simulation/blob/5c8b63bded42662a5d6c143c4e48c131c2abfa46/src/unloading_sim/workbench/single_carton/planner.py#L1544)在已不足以后备规划时不再启动新工作，已开始的链继续做完。[7fd5f2c3 原时间线回算](https://github.com/QGG716/pick-and-place-simulation/blob/5c8b63bded42662a5d6c143c4e48c131c2abfa46/docs/evidence/20261218_preplan_early_end/README.md)估计放箱后等待 9.5 → 约 7 秒。单箱重放未复现真实放箱时序，不能当实测。 |

## 同任务对照

单位为秒。命中列为本次匹配的历史条目数。候选列为生成数 / 做承载与邻箱排序计算的数量。预检取 search.screen_candidate 的并发起止窗口。规划验证取 search.pipelined_candidates，包含候选路径规划、检查、等待和主线程验证。分项不重复累加，也不覆盖整个出计划流程。

| 任务 | 抓面 | 命中 | 候选 | 旧现场 | 新离线 | 预检 | 规划验证 | 最终候选 旧→新 | 发送数组比较 |
|---|---|---:|---:|---:|---:|---:|---:|---|---|
| d480b523 | 顶 | 0 | 30 / 2 | 38.55 | 15.15 | 5.43 | 6.60 | 1 → 1 | 四段相同 |
| a3d790dc | 顶 | 0 | 30 / 2 | 24.48 | 20.76 | 4.55 | 12.95 | 7 → 1 | 四段改变 |
| 1d1bddc7 | 顶 | 0 | 28 / 2 | 23.44 | 13.38 | 3.83 | 6.59 | 1 → 1 | 四段相同 |
| b94860c7 | 正 | 3 | 1 / 1 | 8.62 | 8.50 | 1.06 | 5.36 | 0 → 0 | 四段相同 |
| 6264ddda | 正 | 2 | 1 / 1 | 13.08 | 8.98 | 1.07 | 5.84 | 0 → 0 | 四段相同 |
| 470c5790 | 顶 | 2 | 34 / 2 | 25.89 | 13.79 | 2.96 | 6.47 | 33 → 33 | 脱离转运改变 |
| aa9afe8c | 正 | 3 | 1 / 1 | 13.00 | 9.14 | 0.83 | 6.71 | 0 → 0 | 四段相同 |
| cf821db5 | 顶 | 3 | 36 / 2 | 30.03 | 18.52 | 5.93 | 8.77 | 13 → 13 | 四段相同 |
| 420b3d54 | 顶 | 0 | 28 / 2 | 原拒绝 | 12.32 | 3.52 | 6.34 | — → 1 | 无旧计划 |

核对每段实际保存的时间、位置、速度、加速度数组文件及 SHA-256。8 次成功中 6 次四段完全相同。a3d790dc 新选第 1 号候选，大臂角 63.42°，旧版 60° 限制会排除它。470c5790 选点未变，外拉目标沿 X 增加约 6 cm，合并轨迹由 761 点变为 893 点。原先被挡下的 420b3d54 此次大臂角 77.09°，单列、不计入中位数。合并配置取消顶吸的大臂角度门、改变外拉优先距离，不能把可行性变化归因于性能优化。

所有 9 次均有 full_path_validated 和四段独立的原生、旧相交检查通过记录。单箱重放进程没有配套 PLAN_PROCESS，就绪后的异步附加记录返回 PLAN_PROCESS_NOT_AVAILABLE。它们只做记录，不参与出计划决策。本次没有验证真实后台记录流程、控制器反馈、连续批内放箱时序及现场安全性。

## 额外复核的回退案例与可操作的修复方向

[新版合并记录](https://github.com/QGG716/pick-and-place-simulation/blob/5c8b63bded42662a5d6c143c4e48c131c2abfa46/docs/evidence/20261218_merged_trunk/replay-summary.json)里的 06e49d08 第二箱不是前述 8 箱之一。旧集成版 86fb39c 重建场景后选 16 号候选，24.29 秒出计划。新版合并配置耗时 186.09 秒失败。原记录中两组一度同时运行，时长只作参考。

检查合并配置的原始记录发现，14、15 是同一吸附位置的两个朝向。通过预检后它们占满唯一的位置名额，16、17 在预检中被取消。14、15 各自两种顶吸外拉都在脱离起点触发 link_2 与 part_000 的自碰撞检查，改试垂直脱离时又各筛了 291 个释放点，随后换正吸仍未成功。预检通过不能保证完整脱离可行。

我用合并版同一份已重建场景重放完整两箱，仅在离线配置副本把 max_placements 从 1 改为 2，并同步修改说明文字。第一箱四段轨迹数组及放箱关节角、第二箱的起点和预测场景均相同。第二箱保留 14、15、16、17，按原规则排成 16、17、14、15，16 号以 6 cm 外拉余量通过，26.95 秒出计划，四段检查通过。结果见[回退试验逐项核查](regression.json)。

这说明单位置上限在该帧会排除可行方案。建议先测按需保留第二位置，尽早检查带载脱离起点，再决定是否扩大释放点搜索。应区分不同脱离方案的关节状态和碰撞许可，不能因一种方案失败就跳过其余可行路线。该对照使用离线 batch_feasibility 全量搜索，没有套用 20 秒现场批内预规划预算。26.95 秒仍超过该预算，不能据此承诺现场第二箱能接续，也不能推断所有箱都应固定保留两个位置。现场未改动。

## 方法和证据

- 原始样本来自[上次现场分析](../20261217_field_planning_latency/README.md)的 89134528、75f00297 和 ccd5557e。旧数取 planning.duration_s，新数取预热后 plan_cycle 入口至 PLAN_READY 的 entry_to_plan_ready_s。均排除观测构建、进程池预热、实际运动和真空等待。每次只测原目标和冻结场景，时限 90 秒。按原本可用的历史条数重建跨轮继承与释放缓存前缀，未使用之后完成的计划。冻结场景不衡量新版视觉、分割和目标排序。
- 初轮中有四箱启动时检测到其他离线重放，按统一规则在它们结束后串行重测这四箱，表内用重测值，原值一并保留。每箱只有一次无并发重放的采样。因缺少受控的同机交替 A/B，不能据此推算长期分位数或上线提速比例。
- [逐箱原始指标](summary.json)含历史匹配、候选数、分阶段计时、碰撞校验与异步状态。9 个相关测试模块共 104 项通过，见[测试日志](test.log)。[本机重放脚本](replay.py)、[核查脚本](summarize.py)、[位置上限试验](captrial.sh)和[回退核验脚本](regression.py)是留档副本，路径依赖本机测量树与现场记录，原执行目录为 `/home/jd/下载/code/eco65 pick and place/outputs/review-planning-20261218-eec482e`。
- 优先处理失败后的下一吸附位置回退，并复核历史匹配后的路径验证开销。保留完整碰撞检查。现场验收应分开统计出计划时间、规划失败耗时、放箱后等待和就绪后记录是否正常。
