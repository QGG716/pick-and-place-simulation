# 3.1 规划关键路径上的记账（2026-12-05）

数据：0a kernels3（e7a7e38，25 条，`outputs/software-gap-20261203/q20261205-e7a7e38/0a-kernels3`），离线核对在当前机器
（现场 UI 运行中，nice 19，绝对时间偏慢，只看相对值）。

## 计划摘要（`prepare_plan.cycle_ready` 中位 0.577 s）

**原因：** 任务副本的 `StagedAuthority` 构造时 `signing_memo=None`。所以 (1) 注册各段 package 时没有 memo，共享的 binding
（约 2.2 MB）每段都重算；(2) `Cycle.ready` 用外层 Authority 的 memo，里面没有本任务的任何子树，整份计划全量重算。
`digest_memo` 开关（代码缺省开）因此在任务副本里一直不起作用。

**修正（结果不变）：** `StagedAuthority` 共享外层 Authority 的签发 memo（`lifecycle.py`）。摘要值不变；核对侧
（`Authority.verify`、`Cycle.start`）照旧不用 memo、全量重读。

**同一个 CANONICAL_TREE_SHA256 的优化实现：** `plan_digest._digest_fast`（开关 `plan_digest_implementation:
REFERENCE（缺省）| OPTIMIZED`，`ECO65_VERIFY_PLAN_DIGEST=1` 两边都算并比较）：键字节缓存、按精确类型编码标量、
字典/列表元素内联、浮点列用 `array('d')` 直接取小端字节（字节流与 numpy 路径相同），其余情形走参考实现。

`check-0a-kernels3.json`（`scripts/check_plan_digest.py`）：

| 项 | 结果 |
|---|---|
| 25 份计划 × （整份、binding、每段、每个 package、读回形式）参考 vs 优化 | 全部逐位相同 |
| 整份计划摘要，参考实现中位 | 0.251 s |
| 整份计划摘要，优化实现中位 | 0.181 s（−28%） |
| 先注册各 package（共享 memo）后，`Cycle.ready` 的整份计划摘要中位 | 0.028 s |
| 注册 + 就绪合计（参考实现，10 份）：修正前 → 修正后 | 0.276 s → 0.162 s |

单测：随机结构 400 例、numpy 标量、NaN/±inf 拒收（标量、数组、表格列）、键顺序、int/float/bool 区分、−0.0、
表格判定边界（TABLE_MIN−1 / TABLE_MIN）、str 子类、元组、非字符串键、选择开关与核对失败（`test_software_gap_round2_20261205.py`）。

C++ 实现没有做：memo 修正后关键路径上剩下的摘要是注册时各 package 一遍（约 0.1 s 量级），C++ 能再省一部分，
列入第 4 节清单（候选循环进程内化后，注册仍在 Python）。

## 证据落盘（`plan_cycle.evidence_flush` 中位 0.444 s）

`binary_plan_record` 已打开（代码缺省）。`report-0a-kernels3.json`（`scripts/report_3_1.py`）：

- `plan_record.write` 中位 0.440 s，几乎就是整个落盘等待（等待队列里其余文件早已在搜索中异步写完）。
- PLAN_READY 前落盘的文件（不含 PLAN_READY 后的只记录审计、拒收面证据、计时文件）：每条记录中位 **202 个、29.6 MB**。
  按种类主要是每次原生请求的 `*-native.json`、各段 `*-sent-check.json`、场景上传与 `native-scene*.json`、探测路径
  `.npy`、候选与目标世界记录、计划记录本身（`complete-plan.json` + `complete-plan-arrays/`）。逐条清单在 JSON 的 `records`。
- 计划记录本身（离线写一份 16729295）：0.18–0.28 s，11.6 MB、68 个文件，其中 JSON 骨架 5.1 MB；耗时主要在骨架遍历
  （长度不足 256 的浮点列表仍以 JSON 文本写出）。

"PLAN_READY 前证据先落盘"规则不改。**问题（供用户决定，不实施）：** 若把规则收窄为"PLAN_READY 前只要求计划记录
落盘，其余证据保持异步、执行前确认写完"，可省约 0.44 s；代价是 PLAN_READY 时刻磁盘上可能还没有全部原生请求记录。
另一个不改规则的选项：把计划记录骨架里的短浮点列表也写成数组文件（记录格式变化，读回值相同），预计可减半写入时间。

## 搜索前（中位 0.497 s）

kernels3 的计时只能拆出：原生请求 0.135 s（场景上传、布局起点检查），其他 span 0.013 s，未打点的 Python 步骤 0.345 s。
本轮给 `_plan_cycle` 搜索前各步加了 `plan_cycle.pre.*` 计时（只测量）。`deepcopy(scene['world'])` 离线只需 3 ms，不是大头。

**拆分结果**（队列 q20261205r2，ec84e1d；`report-3_1-0a-r2same.json`、`report-3_1-0a-variant.json`，两者一致，下表为 r2same）：

| 步骤 | 中位 |
|---|---|
| `layout_check_and_track`：加载现场布局、核对注册身份、逐个比较场景里的布局物体、登记输入文件（Python） | 0.207 s |
| `layout_start_check`：布局起点检查（含原生请求约 0.10 s） | 0.144 s |
| `native.request`（场景上传、布局起点检查等，与上两行部分重叠） | 0.138 s |
| `debug_world`：近目标障碍调试记录（11-24 调试模式，写 `debug-near-target-obstacles.json`） | 0.117 s |
| 其余各步（任务服务、取工作进程、世界复制、继承、策略） | 合计约 0.015 s |
| 未归属 | 0.014 s |
| **搜索前合计** | **0.498 s** |

搜索前约 0.47 s 落在三块上：布局核对（每次规划都重新加载布局、比较场景里的布局物体、登记输入文件；哪一部分为主还要再打点，
按布局身份缓存可以结果不变地省掉大部分）、布局起点检查本身、调试世界记录（只是证据，可以挪到 PLAN_READY 之后或异步写）。都是结果不变的改动，
放进第 4 节第 1 步一起做（候选循环进进程后搜索前的固定开销占比更大）。

## 计划记录落盘：0.44 s → 0.12 s 的原因（ec84e1d 之后发现）

新 0a 里 `plan_record.write` 中位只有 0.12 s（`evidence_flush` 0.139 s），kernels3 是 0.44 s。计划记录的内容和大小没变。
原因：缺省（规划进程池）模式下，只记录审计线程在计划记录写盘、证据落盘**之前**就开始干活，和写盘抢解释器锁；r2same 和
变体用的是独立进程模式，0a 每条记录单独起进程，审计线程先等专用进程启动（约 5 s），没有和写盘重叠。连续作业里专用进程
已经热了，重叠会回来。已修正（`99cb6c2`，结果不变）：只记录审计等 `_plan_cycle` 结束（证据已落盘）才开始，这也正是
决定 M 的本意（见 `../2_4_record_pool/README.md`）。

所以"PLAN_READY 前证据先落盘"规则在修正后的代价约 0.14 s（不是 0.44 s）；上面"收窄规则"的问题，可省的时间相应变小。
