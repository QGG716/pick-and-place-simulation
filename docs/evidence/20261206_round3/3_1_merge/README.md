# 3.1 合并独立进程分支，合并后的现场变体（2026-12-06）

## 合并

- `feat/eco65-plan-process-20261205`（`aa5dfb8`）合进主线：合并提交 `8ccdb86`。只有 `docs/eco65_real_site.md` 冲突（两边都在文末加了带日期的一节，两节都保留）；`config.py`、`runtime.py` 自动合并。
- 合并后跑相关测试：`test_plan_process_20261205`、`test_software_gap_round2_20261205`、`test_software_gap_20261203` 共 136/136 通过（`test_eco65_batch_task.py` 一项失败是离线仿真旧测试，`CoupledTask.clear_stack_pose` 早已不存在，与合并无关）。

## 统一前缀

- 选 `install/moveit-dev18`：`libm710_kernels` 接口 6；worker 带 `sc_plan_segment`、`sc_detach_transfer`、`sc_validate_chain`、`sc_validate_group`（`strings` 核对）。dev14/15/16/17 分别是接口 3/4/5/6（dev17 无 `sc_validate_chain`）。
- 原生检查（合并后代码，dev18，队列 `q20261206r3a-93e5b9c/native-checks`）：`m710_clearance_test` optimized、reference、`check_eco65_single_carton_native.py` 全部 exit 0。原生代码未改。

## 合并后的变体 `single_carton.field_obsR_software_gap_20261207.json`

生成脚本 `make_variant.py`，副本在 `variants/`。内容：

- 主线变体 20261206 的全部键（D1–D8：常驻观测、单视角批量、中左右、清空门在转运段前、快速档关、补抬沿近竖直边、只记录审计独立进程、C++ prepare 和三个内核、优化摘要、`release_region_screen_order LINE_FIRST`、`preplan_pool_handback WAIT_FOR_RETURN`、`box_recovery_processes 4`）；
- `batch_preplan_process: SEPARATE_PROCESS`，nice 5（D10）；
- `tcp_fk_implementation: NATIVE_LIBRARY`（D8，逐位相同）；
- 三个车道切片**不开**：4.1 实测判定 25/25 相同但都没变快（`../4_slices/README.md`），不写进本变体；
- `field_variant_basis` 写明需要 `M710_MOVEIT_INSTALL_PREFIX=<repo>/install/moveit-dev18`，以及"3.1、3.2 完成前现场批量用独立进程那份变体"。

逐键差异表：`diff_tables.md`（对主线变体 5 处、对独立进程变体 10 处；JSON 版 `diff_vs_mainline.json`、`diff_vs_plan_process.json`）。

配置校验（dev18 前缀）：`check-config.json`，`single_carton_issues = []`，`continuous_job_issues = []`。
3.2 的三个开关打开的版本是 `..._20261207_ui.json`（`../3_2_ui_process/variants/`）。

## 测量（队列 `scripts/queue_3_1.sh`，`outputs/software-gap-20261203/q20261206r3a-93e5b9c`）

| 项 | 结果 |
|---|---|
| 0a（24 条） | 与上一轮变体 0a（ec84e1d）**24/24 逐条相同**，与 dev16 基线 24/24 相同；入口→PLAN_READY 中位 5.82 s、p95 9.82 s、平均 6.46 s |
| 0a 缺的 1 条 | 420ff275：15:54 我在主树跑 `python -m unloading_sim.workbench.continuous.ui --check-config`，命令行匹配到队列的"现场界面在运行"守护，队列把这条杀掉并跳过。`queue_4_round3.sh` 第 a 步在 3.1 树上单独补跑（`measurements/0a-merged-vs-ec84e1d-variant-with-420ff275-rerun.json`，25 条 24 相同）：这条与上一轮不同，原因是测量方法不是代码。单独补跑时，跨周期继承（`IK_SEEDS_AND_FAMILY_FIRST`）读到的 `<run>/cross-cycle-inheritance.json` 是整遍 0a 跑完后最后几条（ffbc8032、f3af28e1 …）写的，而按顺序跑时它读的是 3d6ec7b8、3ce03836 … 写的（`cross-cycle-inheritance-input.json` 三遍对比）。在 `e2a85f7` 树上按顺序跑的 0a-base（合并变体相同）里，420ff275 与上一轮 **逐条相同**，0a-base 对 ec84e1d 变体 **25/25 相同**（`../4_slices/measurements/0a-base-vs-base.json`） |
| 0f | 与上一轮变体 0f（ec84e1d）**25/25 逐帧相同**（成批结果、每帧第 2 箱的计划），成批 2 箱 22/25 帧（上一轮同为 22）。首箱规划中位 5.55 s / p95 9.53 s，第 2 箱 6.45 / 7.52 s（23 帧时的汇总）。351f1175、8e3bee4a 两帧第一次在 16:32、16:44 被守护误杀（我在主树跑的假 IO 冒烟起了独立规划进程，命令行 `python -m unloading_sim.workbench.single_carton.plan_process` 匹配了"现场界面在运行"的模式），由 `scripts/queue_3_3_fill.sh` 补跑 |
| `tools/check_plan_process.py`（978aac04、2d3fd8e5，合并变体，nice 5） | 两条记录 A（本进程预规划）与 B（独立规划进程，提升后按执行认领核对 4 个包）**计划逐位相同**；本进程 20 ms 线程最大间隔 A 164 / 117 ms，B 33 / 32 ms；提升 0.47–0.51 s（在上一箱 COMPLETE 之后） |

计时期间我在本机跑了单元测试和箱体恢复统计（单核，nice），0a 的绝对时间偏大；同一变体的干净基线由 `queue_4_round3.sh` 的 0a-base 重测。

## 现场用哪份变体

在 3.1、3.2 验收完成前，现场跑批量用独立进程那份变体（现场树 `~/eco65-field/20261205-1cf8fed`，配置 `single_carton.field_obsR_batch_plan_process_20261206.json`），不用主线变体 20261206：主线变体的批内预规划还在界面进程里，可能再次像 eb2f57f6 那样停车。已写进合并变体的 `field_variant_basis`、AGENTS 和 `docs/eco65_real_site.md`。
