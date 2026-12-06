# 第 4 节第 1 步：开工前的关键路径测量（2026-12-05 晚）

数据：0a 变体 20261206（ec84e1d，25 条，ECO65_TIMING=1）。`critical-path-0a-variant.json`（`scripts/critical_path_4_1.py`）。
把候选搜索的墙钟（布局起点检查结束 → 第一次注册）沿实际的关键链切开：规划线程（候选生成）→ 端点筛查车道 → 选中的
候选车道（含它等待的释放网格线程、候选链线程）→ 规划线程（等审计）。每段再分成：worker 里的原生计算（`handled_s`，
并行请求按在途时间折算）、请求往返开销（客户端在途 − worker 处理）、两次请求之间的 Python。

## 结果（中位 / 平均，s）

| 段 | 墙钟 | 原生计算 | 往返开销 | Python |
|---|---|---|---|---|
| 候选生成（规划线程） | 0.34 / 0.34 | 0 | 0 | 0.34 / 0.34 |
| 端点筛查车道 | 0.58 / 0.58 | 0.52 / 0.52 | 0.03 / 0.03 | 0.03 / 0.03 |
| 选中的候选车道 | 3.12 / 3.61 | 2.03 / 2.41 | 0.24 / 0.27 | 0.87 / 0.93 |
| 等审计、收尾（规划线程） | 0.50 / 0.56 | （等审计 worker） | — | — |
| 交接 | 0.08 / 0.33 | | | |
| **候选搜索合计** | **4.80 / 5.42** | | | |

车道里的 Python 0.87 s 主要是：LIN 重定时（两次约 0.2 s）、发送准备搜索（约 0.16 s，内核已是 C++）、合成段重定时
（约 0.11 s）、转弯筛查的 Python 部分、证据序列化；而且受多线程抢解释器锁影响很大：同一个 LIN 重定时，单线程离线
（258 个路点）0.09 s，在 0a 里 66 个路点就要 0.17 s。离线剖析里重定时一半以上时间是逐点正运动学（558 次 × 0.09 ms），
仓库里已有逐位相同的批量版本 `holding_capacity.tcp_batch`。搜索期间证据线程的 `json.dumps` 占锁约 0.35 s（中位）。

## 对第 1 步的含义

- 第 1 步（整条车道一个原生请求）能拿掉的是：候选生成的 Python（若一并移入）0.34 s + 车道 Python 与往返约 1.1 s +
  端点筛查的往返与 Python 0.06 s，上限约 1.5 s，实际按 C++ 版本的速度约 1.0–1.3 s。与 `4_0_design` 的估计（6.62 → 4.3–4.6 s）一致。
- 关键路径上的原生计算本身约 **3.05 s**（端点筛查 0.52 + 车道 2.03 + 等审计约 0.5）。编排全部进 C++ 后，搜索也不会
  低于约 3.05 s，加上搜索前 0.5 s、收尾 0.27 s，规划约 3.8 s。要到 2.4 s，必须把关键路径上**互相独立**的原生检查并发起来
  （第 2 步的内容），或让单个检查变快。
- 车道里互相独立、现在却串行的原生检查（判据不变，结果可以逐项相同）：
  1. 释放网格每个点的带载直线、带载终点、空载回程直线三项在给定 qR 后互不依赖；选中的那个点（每条记录关键路径上
     恰好一个）串行约 0.40 + 0.09 + 0.15 s，并发后约 0.40 s，**约省 0.25 s**；
  2. 5f 脱垛终点预检与第一批释放网格点互不依赖，可以同时开始（预检不过就丢弃网格结果），**约省 0.13 s**；
  3. 重定时改用 `tcp_batch`（逐位相同），并减少车道线程上的证据序列化，**约省 0.1–0.2 s**（受锁竞争影响，需实测）。
  这三项既可以先在 Python 流程里做（结果不变、显式开关），也就是第 2 步 C++ 线程化时的同一结构；Python 版同时是
  C++ 版的参考实现。

## 第 1 步的实施顺序（建议）

1. 先做上面三项结果不变的并发/批量（Python，开关缺省关，0a 逐条比较应 25/25 相同），预计规划中位 5.5 → 约 5.0 s。
2. C++ 车道请求 `sc_candidate_lane`（`candidate_loop_implementation: PYTHON | NATIVE_IN_PROCESS`），按切片推进，每片
   先对 Python 参考在确定性模式下逐条核对（4.1）：
   - 片 1：释放网格的单点链（逆解 → J1 → 前向姿态 → 布局余隙 → 带载直线 → 带载终点 → 落点与释放后场景 → 回程直线），
     每点一个请求（保留现有 3 路点并行）。需要先把 `release_check`、`cycle_structure.landing_pose/released_task` 和
     每类检查的上下文构造搬进 C++（现在都在 Python）。
   - 片 2：段规划链（接近 Pilz → 接触 LIN → 脱垛 LIN 及其速度阶梯 → 重定时 → 发送准备），重定时用已有 `topp.h`，
     样条按 scipy not-a-knot 实现，误差按 4.1（|dq| ≤ 1e-12 rad、段时长 ≤ 1e-9 s）。
   - 片 3：合成段（转弯筛查、TOPP、分段审计上下文）与空载返回；之后整条车道一个请求。
   - 原生代码只编进 `install/moveit-dev15`；每个原生提交前跑 `m710_clearance_test` optimized/reference 与
     `check_eco65_single_carton_native.py`。
3. 第 2 步：同一进程内多线程跑各车道与上面的独立检查（MoveIt 组件线程安全方案见 `4_0_design`）。

本节到此只有测量与计划，还没有 C++ 代码。

## 用户决定 D8（2026-12-05 晚）后的实现

"一是三处直接做C++，二是箱体恢复并行，开关要打开"。新开发前缀 `install/moveit-dev15`（从当前源码完整重建；worker 源码自
11-27 dev14 以来未变，本轮只加下面两处）。每个原生提交前 `m710_clearance_test` optimized/reference 与
`check_eco65_single_carton_native.py` 都通过（`native-checks-dev15-tcpfk/`、`native-checks-dev15-group/`）。

**箱体恢复并行：** 变体 20261206 写入 `box_recovery_processes: 4`（配置校验无错误，`../2_10_variant/`）。

**第三处：LIN 重定时的正运动学（948808e）。** `tcp_fk.h` + `m710_tcp_poses`（`libm710_kernels` 接口版本 4），开关
`tcp_fk_implementation: PYTHON（缺省）| NATIVE_LIBRARY`，供 `lin_retime` 的路点和节点位姿。与 `CoordinateModel.tcp` 逐位相同：
- numpy 的 4×4 矩阵乘（二维、堆叠、广播）在这台机器上逐元素等于升序的 FMA 累加链（24000 个二维、15000 个堆叠乘积核对，
  0 处不同）；三角函数与 glibc 分开的 cos/sin 相同；
- 第一次构建时 1 % 的状态差一位：GCC 把同一角度的 cos 和 sin 合并成一次 `sincos`，glibc 的 sincos 与分开调用不总相同。
  加 `-fno-builtin-sin -fno-builtin-cos` 后 10 万个状态 0 处不同；
- 32 个状态的自检没能发现上面的问题，所以自检改为 4096 个状态，在规划器启动时做（不进首次规划），任何一位不同即拒绝启动；
  `ECO65_VERIFY_NATIVE_KERNELS=1` 时逐次核对。

**前两处：并发检查组（387af6f）。** worker 新请求 `sc_validate_group`（能力 `sc_validate_group_v1`）：一个请求里带几个
validate 请求，每个按单独请求的方式准备（场景句柄/几何引用展开、场景导入在主线程；场景副本、间隙检查对象、过程策略和
检查在各自的线程里），回复与单独请求相同。原 `run()` 的 validate 路径改为调用同样的三个函数（`taskScene`、`taskChecks`、
`validateChecks`，代码原样搬出）。Python 侧开关 `concurrent_native_checks: OFF（缺省）| REGION_POINT_AND_DETACH_END`：
释放网格每个点的带载直线、带载终点、空载回程直线作为一组发出，第一个点的组里同时带 5f 脱垛终点预检；判定按原来的顺序
在回复上走一遍（5f 先判，审计提前拒档在 5f 之后判），所以选中点、每个拒收原因和记录行都与顺序版相同；顺序版走不到的检查
记为 `speculative_checks`。单测：三组场景下开关开/关的行、拒收原因、规划序列相同；5f 通过/不通过两种情况结论相同。
`ECO65_VERIFY_NATIVE_GROUP=1` 时每个组员再单独发一次，判定字段必须一致。

**冒烟（16729295，变体 + D8，两种核对都开）：** PLAN_READY；第一个点的组 4 项（5f + 三项）与单独请求一致；C++ 正运动学
4 次调用逐位一致。但并发收益很小：这台机器是 i5-12500H（4 个性能核 + 8 个能效核），组请求运行时另有 10 个审计进程在跑，
CPU 已经满了；组内各线程互相拖慢（场景副本 0.018 → 约 0.07 s/项，间隙检查对象 0.013 → 约 0.08 s/项，带载直线检查
0.20 → 0.52 s），整组 0.58–0.65 s，与 4 个单独请求依次发出（约 0.54 s）差不多。准备阶段串行、只并发检查的那一版也一样
（0.61 s）。结论要等 25 条 0a 的实测（队列 `scripts/queue_round2d.sh`：dev15 基线、D8 逐项核对、D8 生产三遍，都与
ec84e1d 的 0a 变体逐条比较）。

## 25 条 0a 实测（队列 q20261206d，dffb20d，2026-12-06 00:03–01:34）

三遍都用 `install/moveit-dev15`，配置都是变体 20261206（`box_recovery_processes: 4` 不进 0a）；D8 两遍另加
`tcp_fk_implementation: NATIVE_LIBRARY` 和 `concurrent_native_checks: REGION_POINT_AND_DETACH_END`
（`outputs/workbench/single_carton.field_obsR_software_gap_20261206_d8.json`，只供离线对比）。

**结果：三遍都与 ec84e1d 的 0a 变体 25/25 逐条相同。**

| 一遍 | 与 ec84e1d 0a 变体 | 规划中位 / p95 / 最大（s） |
|---|---|---|
| dev15 基线（D8 开关关） | 25/25 相同 | 5.29 / 7.87 / 9.24 |
| D8 + 逐项核对（`ECO65_VERIFY_NATIVE_GROUP=1`、`ECO65_VERIFY_NATIVE_KERNELS=1`） | 25/25 相同 | 7.52 / 17.37 / 19.83（核对本身的耗时，不作计时） |
| D8 生产 | 25/25 相同；与 dev15 基线也 25/25 相同 | 5.50 / 10.79 / 13.27 |

- 逐项核对：526 个组员（31 个 5f 预检、495 个释放网格检查）各自再单独发一次，判定字段全部一致；C++ 正运动学每次调用
  逐位核对，没有不同（任何不一致都会让这一条规划失败，25 条都是 PLAN_READY）。
- 原生检查（dev15）与定向 pytest：1391 通过，界面文件 7 个各自单独进程全过（`../measurements/native-checks-dffb20d-dev15.log`、
  `../measurements/pytest-dffb20d.log`）。

**计时（逐条配对，D8 生产 − dev15 基线，`d8-0a-per-record.json`，脚本 `../scripts/d8_0a_per_record.py`）：**

| 帧 | 条数 | 规划（中位 / 平均） | LIN 重定时 | 释放网格墙钟 | 投机检查 |
|---|---|---|---|---|---|
| 释放网格第一个点就通过 | 11 | −0.18 / −0.15 s | −0.11 / −0.12 s | −0.11 / −0.11 s | 0 |
| 要试多个点 | 14 | +0.67 / +0.97 s | −0.08 / −0.08 s | +0.55 / +0.95 s | 250（139 个点） |
| 全部 | 25 | +0.15 / +0.47 s | −0.09 / −0.10 s | +0.23 / +0.48 s | 250 |

同样语义的两遍之间（dev15 基线对 ec84e1d）规划逐条差的绝对值中位约 0.17 s，LIN 重定时约 0.02 s。

- **第三处（C++ 正运动学）有效**：LIN 重定时每条都快，中位 −0.09 s（两次重定时合计），远大于重测噪声。
- **前两处（并发检查组）在这台机器上变慢**：尾部帧（ca7aee32、21610fb9、f2482243、a4fd78b6 试了 21–23 个点）几乎每个点都
  在带载直线上被拒，顺序版到此为止，组请求却已经同时算了带载终点和回程直线两项（每点 2 项投机检查）；3 个网格点并行 ×
  每点 3–4 个线程，加上 10 个审计进程，16 个硬件线程（4 个性能核带超线程 + 8 个能效核）早已占满，这几帧的释放网格墙钟
  多了 1.4–3.8 s（例如 ca7aee32 5.27 → 9.08 s）。第一个点就通过的帧有约 0.1 s 收益，但在重测噪声范围内。
- 结论：`concurrent_native_checks` 保持缺省关，不进变体。`tcp_fk_implementation` 结果不变、有收益，可以在变体里打开，
  但打开后变体要用 dev15（现在写的是 dev14）。

**下一步可选（都不改判定）：**
1. 组请求按需投机：前一个点在带载直线上被拒时，下一个点只发带载直线（与顺序版相同），通过了才发同组的其余两项；或在
   worker 里让顺序靠前的检查一旦拒收就中止同组靠后的检查。预计尾部帧回到基线，第一个点就通过的帧保留约 0.1 s。
2. 核心分配：关键路径上的车道 worker 固定在性能核、审计进程放到能效核（只改调度）。审计每次规划要用约 12 s 的 CPU
   （`audit_work_s` 中位 11.75 s），现在和关键路径抢同一批核；需要实测审计变慢后"等审计"是否变长。
3. 第 1 步本体（整条车道一个 C++ 请求），按上面关键路径的估计可省约 1.0–1.3 s，是剩下最大的一块。

## 用户决定"直接做整条车道"（2026-12-06）后的实现：按切片推进

车道在 C++ 里按切片做，每片一个 worker 请求、一个开关值，先对 Python 参考逐位核对再用。开关
`candidate_loop_implementation: {mode: NATIVE_IN_PROCESS, parts: [...], basis}`（缺省 PYTHON，校验严格，worker 能力不符拒绝启动）。
`ECO65_VERIFY_CANDIDATE_LOOP=1` 时每个原生结果再由 Python 参考算一遍、逐位比较（不一致即 `CANDIDATE_LOOP_MISMATCH`）。
规划器启动时另做一次逐位自检（4 条直线重定时、2 例合成段、2 例停顿衔接），不一致拒绝启动：C++ 复刻的是本机
numpy/scipy/OpenBLAS 的舍入顺序，换机器或库版本必须先过这一关。

**片 SEGMENT（57b70e9，`install/moveit-dev16`）：** worker 请求 `sc_plan_segment` 在一个请求里做 `plan_segment` 的原生部分：
Pilz（LIN 速度阶梯或 PTP）→ PTP 失败时 OMPL 兜底（`NOT_STARTED_WHEN_SHORT` 规则不变）→ 拒收/延后检查确认 → LIN 的 PATH_TOPP 重定时 →
发送准备的降速搜索 → LIN 仍超限时按更低速度重规划。子请求经 worker 自己的 `dispatch()`，截止时间字段按
`deadline_native_call` 在派发时算，写进尝试日志。Python 照旧构造规划请求、写每个子请求的记录、在原来的位置抛原来的异常，
腕部 / 手臂朝向 / 规划记录 / 审计钩子仍是原代码（`plan_segment` 拆成三段，Python 路径逐句不变）。
- `lin_retime.h`（`libm710_kernels` 接口 5）：与 `lin_retiming.retime` 逐位相同。要点：scipy CubicSpline not-a-knot 用 LAPACK
  dgtsv 的逐步移植；PPoly 求值；np.interp / linspace；1-D 范数是不带 FMA 的顺序和；3×3 转置乘是 FMA 链。保存的 58 条 Pilz 直线
  全部逐位相同（`lin-retime-native-check-0a-baseline-dev15.json`），合成路径 190 条相同；三点样条（scipy 用 dgesv）交回 Python。
- worker 链接 `libm710_kernels` 调重定时，而不是把头文件编进 worker：worker 的编译选项不同（FMA 合并、sincos 合并），
  同名内联函数在两个编译单元里会各编一份。

**片 DETACH_TRANSFER（8ec6dfd，`install/moveit-dev17`）：** `sc_detach_transfer` 在一个请求里做 `plan_detach_transfer` 的转弯循环
（合成路径 → 转弯筛查（同一 validate 请求，经 `dispatch()`）→ 第一条通过的转弯的重定时）、都不通过时的停顿衔接、发送准备；
Python 按自己的键顺序重建 tries 行、定时字典和节点，写记录，后半段检查不变。
- `loaded_merge.h`（经 `lane_capi.cpp` 的 JSON 入口，接口 6，加 `-fno-builtin-pow`）：与 `loaded_merge.py` 逐位相同。实测的
  numpy 规则：求和是从 0 开始的成对求和（8 路累加）；(m×3)@(3,) 是 `fma(a2,x2, fma(a0,x0, a1*x1))`；数组平方是 x*x，
  数组三次方和 numpy 标量的整数次方是 libm pow；np.interp 带猜测的二分查找；scipy BPoly.from_derivatives / evaluate_bernstein；
  posture 链的批量正运动学（Rodrigues 公式，与 `CoordinateModel.tcp` 不逐位相等，照它的写法另做）。
  31 条保存的脱垛直线 × 5 个转弯距离共 155 例、31 例停顿衔接全部逐位相同（`loaded-merge-native-check-0a-baseline-dev15.json`）。
- 原生检查：`native-checks-dev16-segment/`、`native-checks-dev17-detach-transfer/` 全部通过；定向 pytest 233 项通过。
- 冒烟（两片都开、逐段核对都开，16729295 与尾部帧 ca7aee32）：两条都与 ec84e1d 的 0a 变体逐条相同。

**片 REGION_POINT（`install/moveit-dev18`）：** 释放后箱体位姿要 `np.linalg.inv`（OpenBLAS 的 LU 分解），C++ 无法保证逐位复刻，所以这一片
不把释放点的整条链搬进 C++，而是每点两个请求：IK（照旧）→ Python 照原代码算释放检查、落点、释放后场景和各检查的请求 →
一个 `sc_validate_chain` 请求，按顺序版的判定顺序放这个点的原生检查（遇到 Python 侧拒收的位置就不再往后放），worker 逐项跑，
遇到第一项不通过就停（端点在只记录策略下不停）。不做投机检查，所以跑的检查和顺序版完全一样。每点从 4 个请求减到 2 个。
整条链在派发前作为一份记录（`release-region-chain-<点>-native.json`）落盘，跑过的检查各自按原名写记录，没跑到的不留记录。
- 没有做成"整条车道一个请求"：那样会丢掉释放网格 3 个 worker 同时筛点的并行，以及每段一规划好就开始审计的重叠。
- 单测：三组场景下链式与顺序版的选中点、规划序列、拒收原因、行和实际跑的原生检查都相同。
- 原生检查 `native-checks-dev18-region-point/` 通过。冒烟（三片全开、逐段核对，16729295 与 ca7aee32）：两条都与 ec84e1d 逐条相同，
  两条记录里跑过的释放网格检查记录集合与参照完全相同。25 条 0a 与计时还没跑。
