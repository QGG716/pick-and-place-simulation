# 2026-12-09 14:24 现场：接近段 SDK_SEND_OVERRUN 停机；停止后无法重新观测（修复）

用户报告（2026-12-09）："一是我是在机械臂准备去抓第一箱的过程中打开的气泵和空压机，他俩一打开后，机械臂的运动就停止了，
二是在机械臂停止后，我先后点了'停止'和'立即观测'，但都无法启动新的一轮观测和执行"。看完分析后用户决定："提交并建新现场树"。

现场树 20261208-bf91403（变体 `single_carton.field_obsR_20261208_multi_type.json`，dev20）。记录只读：
`/home/jd/eco65-field/20261208-bf91403/outputs/single_carton/`。`summary.json` 由 `analyse_field_20261209_1424.py` 生成。

## 一、停机：一次 SDK 下发调用 2.83 ms > 2 ms，当时电脑内存已耗尽

作业 1a95751f 第 1 轮，任务 b767173e，接近段运动任务 30d9442d：发出 778 / 4560 点（3.885 s）后
`ROBOT_FAILED:SDK_SEND_OVERRUN`（`controlled/engine.py`：`rm_movej_canfd` 调用超过 `jitter_s` 2 ms 即停）。
软件停止已确认，没有持箱（阀门未动），之后操作员复位回起点成功（最大误差 0.074°）。

| 量 | 值 |
|---|---|
| SDK 调用耗时 中位 / p99 / 最大 | 0.132 / 0.324 / **2.831 ms**（最后一次，触发停止） |
| 超过 0.25 ms 的调用 | 1.23、1.35、2.44 s 各一次，3.19 s 以后 9 次（越来越多） |
| 机械臂 UDP 反馈间隔（接收线程打的时间戳，发送期间） | 中位 5.00 ms，最大 5.18 ms |
| 压力（1 Hz，序号连续） | 吸盘 -1.5 ~ -2.1 kPa，通道 4 约 203 kPa，全程不变 |

反馈包在停机那一刻仍按 5 ms 到达，压力读数也准时：网络、控制器和电气链路没有异常的证据；卡住的是本机的发送调用。

系统日志（`journalctl -k`）：14:24:43（停机后 4 s）全局 OOM，之后 14:25:14、14:25:36、14:30:06 又三次，每次杀掉
claude-desktop。14:24:43 时内存 32 GB 全满、交换区 16 GB 已用约 14 GB、页缓存只剩约 20 MB（在不停换页）。进程占用（RSS + 交换）：

| 进程 | 个数 | RSS | 交换 |
|---|---|---|---|
| m710_moveit_worker（界面规划池 + 独立规划进程的池） | 27 | 13.4 GB | 1.2 GB |
| python（界面 2.9 GB、独立规划进程 1.4 GB、箱体恢复进程等） | 13 | 5.4 GB | 0.6 GB |
| Edge、飞书、ChatGPT、Isolated Web Co、claude-desktop、claude、Grok、阿里、Firefox、向日葵等 | — | 约 8 GB | 约 7 GB |

下一箱的批量预规划在接近段开始的同一时刻启动（`batch_preplan_started` 670282.58 s，运动接受 670282.56 s），
规划 worker 正在分配内存，触发 OOM 的就是一个规划 worker。结论：发送调用被内存颠簸（缺页、回收）拖慢；
打开气泵和空压机正好是这几秒，时间上重合，但记录里找不到它们影响电脑或网络的证据。2 ms 停机阈值未改。

尚未做（需用户决定）：执行进程锁内存（mlockall）、减少独立规划进程的 worker 数、开机前的可用内存检查。
现场能做的：开界面前关掉不用的程序。

## 二、停止后"立即重新观测"和新作业都拿不到观测：代码缺陷（已修）

停机后的 4 个作业：47d3ae48、290262ef、7a6cad03 等了 19 / 34 / 48 s 被操作员停止，707f4728 等满 90 s
`OBSERVATION_TIMEOUT`（常驻观测刷新），都没有一轮观测。

原因（`single_carton/standing.py`，2026-11-25 引入常驻观测时就有）：循环停在 FAILED / CANCELLED 时，常驻观测暂停，
等操作员复位或"立即重新观测"；强制请求通过了暂停规则、取到了新帧，但 `_step` 在构建前清掉了强制标志，构建里的作废检查
`_cancelled()` 再查暂停规则时不带强制 → "循环已停止" → 远程检测等待的第一次检查就抛 CANCELLED，状态
"常驻观测：本次构建已作废（CANCELLED）"，不写任何记录。复位不会清掉停止的循环，所以只能重启界面。

修复：强制标志随这次构建一直带到安装（`_cancelled(generation, forced)`）。强制只放弃停止循环留下的"复位回本次起点"
（`install_standing(forced)` 本来就这样）；循环运行中、可能持箱、停止未确认仍然作废构建。

测试 `tests/test_single_carton_standing_observation.py::test_forced_refresh_after_a_stopped_cycle_installs_the_new_observation`：
修复前失败（"本次构建已作废（CANCELLED）"），修复后通过；同一文件 13、`test_field_support_standing_20261207.py` 6、
`test_continuous_job.py` 23、`test_software_gap_20261203.py` 68 passed / 4 skipped。原生代码未改，原生检查未跑。

## 现场树

`make_field_tree.sh <提交>`：以 20261208-bf91403 为参考建 `/home/jd/eco65-field/20261209-<提交>`，配置只换树路径（核对与参考相同），
`start-field.sh` 换树和说明；dev20 不变。

建成 `/home/jd/eco65-field/20261209-5f64ab1`（代码提交 5f64ab1）：链接与参考树相同（md5 一致），`remote_detector` / `remote_vlm` /
`detector` / `installation` 连接文件、标定目录与参考树相同，配置只差 `camera_extrinsics` 路径一行（sha256 `3591246249ac80af…`）。
树内只读配置检查 exit 0，`--ui-smoke`（xvfb，不连设备）exit 0；`/home/jd/eco65-field/start.sh` 改指新树（备份
`start.sh.bak-20261209-bf91403`），`start.sh --check` 通过（GPU 服务器 weste:19460 密钥登录、检测模型和 Qwen3.5-9B 都在）。

未运行 / 未验证：真机未运行，物理验收 NOT_RUN；修复只用假设备测过（没有在真实失败循环后重新观测过）；内存问题没有软件改动。
