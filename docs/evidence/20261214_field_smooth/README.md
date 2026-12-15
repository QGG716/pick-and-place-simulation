# 2026-12-14 晚：真机衔接改顺（吸附失败即重看、接近接触连发、取消到位等待、轨迹包后台写、两面候选、无深度检测当障碍、压力两拍即判）

用户 2026-12-14："一是1-5都改，二是到位规则"0.5°、持续 0.4 s"取消，三是吸盘压力读快一点，四是所有改动和"连续作业6"通个气"。

- 分支：`feat/eco65-field-smooth-20261214`，从"连续作业 6"的 491d4bb（不复核、保留常驻池、无深度外圈规则、停稳 0.1°）拉出。
- 每项都是开关，默认关；没有原生改动（dev21）。
- 现场变体：12-14 时是 `single_carton.field_obsR_20261214_eight_smooth.json` = `_eight_norecheck` + 下面全部开关；12-15 合并后改为下面第八节的两个变体，生成脚本 `make_variant.py`。
- 新测试：`tests/test_field_smooth_20261214.py`，14 个全部通过，假设备，含执行进程端到端成对提交。
- 已有测试：执行、循环、连续作业、批量、顶吸、八箱、不复核，共 220 个通过。
  - 另有 3 个失败（`test_eco65_batch_task.py`），在离线仿真模块 `eco65/coupled_task` 里，本分支没碰，原本就失败。
- 真机验收：NOT_RUN。

## 改了什么

| 项 | 开关 | 做法 | 原来耗时（现场记录） |
|---|---|---|---|
| 1 吸附失败 | `continuous_job.batch.after_grip_failure {NEW_OBSERVATION}` | 吸附失败那一轮直接结束本批，回观测位重新拍照规划；不再在原地用同一帧给下一箱重规划，也不再取复核帧 | 同帧重规划 10–11 s，一次 116 s；之后复核 4/4 失败 |
| 1 预规划上限 | `continuous_job.batch.preplan_budget {max_s: 20}` | 批内每次预规划最长 20 s（原来是 120 s 计划有效期），超时按"下一箱没有计划"处理，重新看 | — |
| 2 接近+接触 | `segment_chain {APPROACH_THEN_CONTACT_QUEUED}` | 两段的规划、审计、许可、记录都不变；启动前一次交给执行进程，接触段排在接近段后面；接近段最后一帧发出后，下一个 5 ms 周期接着发接触段第一帧，中间没有到位等待、没有提交间隙 | 预接触点停约 1 s |
| 3 轨迹包 | `trajectory_package_record {BACKGROUND_IN_UI_PROCESS}` | 执行进程不再在运动前写 `trajectory-package.json`；段被接受后，由界面进程里一个低优先级（nice 19）线程流式写出，内容逐字节相同，另记 `trajectory-package-record.json`；写失败则后续提交一律拒绝 | 每段起步前 0.2–0.7 s |
| 4 两面候选 | `grip_face_policy.other_face {SEARCHED_AFTER_THE_PREFERRED}` + `rotated_front_top_deg: 45` | 首选吸面（顶 / 正）搜不出时，同一箱的另一面接着搜（单独文件夹 `other-face-*`）；正面法向与基座 X 轴夹角 >45° 的斜放箱优先顶吸 | d47746a3 第 2 轮整帧无解 |
| 5 无深度检测 | `geometry.unmodeled_detection_policy {RAY_SPAN_FROM_RING_DEPTH}` | 恢复不出、也没有有效深度的检测，不再让整帧作废：取它外圈 8 px 的深度范围（近端减 5 cm，远端加最大箱长 0.25 m；外圈没深度就取 0.1–3 m），沿它自己的相机射线做成静态障碍。排在"连续作业 6"的外圈规则之后判 | 38a94eaa 第 3 轮 UNBOUNDED_INSTANCE_GEOMETRY |
| 到位规则 | `arrival_rule {LAST_COMMAND_SENT_TRACKING}` | 段在最后一帧发出后、收到第一个新鲜反馈且跟踪监控通过即结束；不再要求离终点 0.5°、速度 <0.5°/s、持续 0.4 s | 每段末 0.6–1.0 s |
| 吸盘压力 | `vacuum.pressure_heartbeat_rule {TWO_CONSECUTIVE_HEARTBEATS, min_span_s: 0.9}` | 两个达标读数间隔 ≥0.9 s 即判（原来 ≥1.0 s） | 一半情况多等一拍，约 1 s |

到位规则取消后：
- 接续前一段末令的提交（如接近段之后）允许臂还在收敛：误差在跟踪上限 3° 内即可，不查静止。
- 其它起点检查（0.01 / 0.02°、静止、硬上限 0.5°）不变。
- 停止判定（停止回复 + 静止 0.4 s）不变。
- 循环里"在释放位 / 回观测位"的守卫改用 3° 跟踪上限。
- 真空阀会在臂收最后约 1° 时打开（释放时约 1 cm）。这是我对"取消"的理解，你可以改。

吸盘压力为什么不能真的"读"快：
- 吸盘板每秒自己推一帧心跳。现场实测间隔 0.979–1.020 s，48% 小于 1.000 s，每次都要再等第三帧，约 2 s。
- 我们的代码只听不问，读数频率改不了。
- 要更快只有两条路：
  - 发协议里没写内容的查询命令 0x31，要先上台架抓包验证；
  - 改板子固件。
- 所以这里改的是判据：两个达标读数的间隔从 ≥1.0 s 改成 ≥0.9 s。这是我的理解，你可以改。

为什么第 3 项放在界面进程：执行进程里所有辅助线程都以 SCHED_FIFO 跑在发送线程之下（12-01 根治 SEND_DEADLINE_MISSED）。在那里做 14 MB 的序列化，会在运动中和 5 ms 发送线程抢解释器锁。

## 离线重放（现场界面关着；ROS_DOMAIN_ID 48，nice 19）

| 帧 | 变体 | 结果 |
|---|---|---|
| 831da345（d47746a3 第 2 轮，斜放 50° 的箱） | `_eight_norecheck` | 0.2 s 拒绝：SINGLE_CONTACT_NO_FACE_SPANNING_BASE_Y_Z（50° > 45°） |
| 同上 | `_eight_smooth`（`--plan-cycle-entry`，生产入口） | 先顶吸（ROTATED_CARTON_PREFERS_ITS_TOP，顶面 z 0.40 m）：2 个候选的接近段 OMPL 5 s 预算用完；再改搜正面，仍被 45° 拒绝。NO_PLAN，26.3 s |
| 930c593e（38a94eaa 第 3 轮，第四层） | `_eight_smooth` | det 4 被外圈规则判在工作空间外，第一箱 PLAN_READY，规划 10.3 s |
| 同上 | `_eight_smooth` 去掉外圈规则（只用第 5 项） | det 4 记为 NO_DEPTH_RAY_SPAN_REPRESENTED（外圈 53 个点，光轴深度 1.72–2.31 m，386 条射线），不再算未建模；第一箱 PLAN_READY，规划 10.1 s，与上一行同一计划 |

那个斜放箱这次仍规划不出：
- 正面：转了 50°，超过 45° 的正吸条件。
- 顶面：在 0.40 m，工具竖直向下时已超出可达范围（顶面 0.44 m 时约 0.45 m）。
- 要么摆正它，要么放宽 45° 的正吸条件（判据变更，需要你定）。

默认的重放工具（不带 `--plan-cycle-entry`）自己实现了逐目标循环，不经过生产 `plan_cycle`，所以第 4 项要用 `--plan-cycle-entry` 才看得到。

第 1、2、3 项、到位规则、压力规则都在执行侧，离线规划看不到。目前只有假设备测试：
- 成对提交在执行进程里连续发出，间隔不超过一个周期，共享的那一帧只发一次；
- 两段各自记录，接触段的 `accepted` 是 CHAINED_AFTER_THE_PREVIOUS_SEGMENT_LAST_COMMAND；
- 停止会丢弃排队段，并把它记为 CANCELLED / NOT_STARTED。

## 八、12-15 合并"连续作业 6"的改进和 Gemini 335L，相机可选

用户 2026-12-15："把"连续作业 6"的改进都合进来，相机做成d435和gemini可选，改完后生成现场树"。

分支 `feat/eco65-field-20261215`（工作树 `outputs/field-smooth-20261214`），在 6c37d74 上：
- 合入 Gemini 335L 分支 `feat/eco65-gemini335l-single-20261214`（904ddfd，含 491d4bb）：c1bfcf2，没有冲突；
- 合入"连续作业 6"的 c098d55（顶面包络：箱顶后边缘一小撮点不再把整个顶面抬高）：206729f。
  - 冲突 3 处，按约定处理：
    - top_grip.py 的吸面设置：两边的键都保留；
    - top_grip.py 的吸面应用：首选面、另一面两处重绑定都带上他的包络参数；
    - AGENTS.md：两节都保留。

两个现场变体（`make_variant.py`，一次生成）：

| 相机 | 变体 | 内容 |
|---|---|---|
| D435i | `single_carton.field_obsR_20261215_eight_smooth.json` | `_eight_norecheck` + 顶面包络开关（c098d55）+ 本文第一节的全部开关 |
| Gemini 335L | `single_carton.field_obsR_20261215_eight_smooth_gemini335l.json` | 上一行经 Gemini 变体脚本：只换相机、外参（空着待标定）和碰撞模型里的相机体 |

配置检查：D435i 版零条；Gemini 版标定前只有"外参路径、序列号"两条，`--check-config` 仍返回 0，界面照开，规划被拦住（和 Gemini 树一样）。

相机可选：现场树的 `start-field.sh` 先调 `tools/field_camera.py` 选配置。
- `--camera d435i` / `--camera gemini`：指定。
- 不写：看 USB 上接的是哪一种相机（只读 sysfs 里的设备编号：D435i 8086:0b3a、D435 8086:0b07、奥比中光 2bc5:*），只有一种就用它；一种都没有、或两种都接着，就不开界面，提示加 `--camera`。
- Gemini 的外参：
  - 本树标定面板"写入配置"生成的最新一份优先；
  - 本树还没有时，自动沿用旁边其它现场树里最新的 Gemini 标定：把那份外参文件拷进本树 `outputs/single_carton/calibration/carried/`，用标定面板同一个函数（外参状态必须通过、序列号取自标定照片）写一份本树的 `<Gemini 变体>.calib-<会话>.json`；
  - 都没有：用未标定的变体，界面照开，先标定。
- `--check-only`：只做配置检查，不开界面。
- 这是我对"可选"的理解：启动时选，不是界面里运行中切换。两台相机的碰撞模型、外参不同，运行中换相机要重建场景和执行配置。

测试：
- 新增 `tests/test_field_camera_select_20261215.py` 3 项，覆盖 USB 识别、指定 / 自动 / 拒绝、跨树沿用标定、本树标定优先、无标定。
- 合并后相关测试 293 项通过、1 项跳过（xvfb），覆盖：
  - 三方新测试；
  - 执行、循环、连续作业、连续界面；
  - 单箱界面三组、live、TCP 标定；
  - 批量、顶吸、八箱、不复核。

建树：`make_field_tree.sh COMMIT [REF]`，参考树默认 `20261214-a54b14b`（start.sh 原来指向的 Gemini 树）。

现场树 `/home/jd/eco65-field/20261215-cb60b0e`（`make_field_tree.sh cb60b0e`，参考树 20261214-a54b14b）：
- 代码 = 提交 cb60b0e；原生 `install/moveit-dev21`、ROS 域 42 不变；软链接、GPU 连接文件、标定目录照参考树，路径改写后核对过；Gemini 相机体快照与 Gemini 工作树逐文件哈希一致。
- 两个变体在树里由同一脚本重新生成，与工作树的一致（外参路径除外）；两者只差相机相关的 6 个键。
- 树里做过的检查（都不连设备、不动机械臂和阀门）：
  - `start-field.sh --check-only`：USB 上只有 D435i，自动选 D435i，配置检查通过；
  - `--camera gemini --check-only`：所有现场树都还没有 Gemini 标定，用未标定变体，配置检查通过（界面照开，规划被拦住）；
  - 两种配置的界面冒烟（`--ui-smoke`，xvfb）都通过；
  - `/home/jd/eco65-field/start.sh --check` 与 `--check --camera gemini` 结果同上。
- `/home/jd/eco65-field/start.sh` 已指向这棵树；旧入口备份 `start.sh.bak-20261215-a54b14b`（`cp -n`）。
- 离线重放，合并后代码、D435i 变体，走生产入口 `--plan-cycle-entry`：第三层右箱 bf8a51ea（任务 c6da7e59）PLAN_READY，25.1 s，重绑定后顶面包络 3.00 mm（不开修正时 5.45 mm）。
- 12-15 17:4x 时 GPU 服务器端口 38887 拒绝连接（AutoDL 没开机或换了端口），检测分割暂时不可用；界面照样能开。

### 12-15 补：换另一台 Gemini 的情况

会话"相机切换为双 Gemini 335L"指出的缺口：标定写出的配置绑定了相机序列号。以后换上另一台 Gemini，原来的选法仍挑最新那份标定，界面连不上新相机，也就没法在界面里给它标定，而且没有办法强制用未标定配置。现在改为：
- 本树和旁边其它现场树的 Gemini 标定放在一起，按标定时间取最新的一份；沿用到本树的那份保留原标定时间，所以以后在别的树重新标定，也会被换过来。
- 能从 USB 读到这台 Gemini 的序列号（sysfs）、且有和它一致的标定时，只在一致的里面挑。
- 一份都对不上时只提示（USB 的 iSerial 是否等于 SDK 序列号还没核实，要等 Gemini 接上），仍用最新那份。
- 新参数 `--uncalibrated`：`bash start.sh --camera gemini --uncalibrated`，用未标定配置启动，在界面里给新相机标定。
- 测试 4 项通过：覆盖序列号匹配、对不上时的提示、按标定时间、本树新标定优先、`--uncalibrated`。

## 九、12-15 晚：远处地上的物体挡住了接近段（现场树 20261215-eeaae8e 三次作业都规划不出）

用户 2026-12-15 "真机跑了一次，两轮规划都失败"。现场树 20261215-eeaae8e 的作业 aabf23f0 / c92c1a3e / a6fdda0f 各只有一轮，
都是 NO_COMPLETE_FEASIBLE_SINGLE_CARTON_PLAN：接近段终点吸具 part_027 碰到 rgbd_neighbor_shadow_15_20_15（第三次是 _15_22_15），
位置在底座 (-0.38, 0.02 / 0.10, 0.47) m，正好在相机和箱堆之间。

- 来源：箱堆右后方地上 3.3-4.4 m 外的一个小纸箱和一个红色袋子被检测成箱子（第 5/7、6/7/8 号，分数 0.27-0.38）。掩码里
  每个像素都有深度，但都超过 3 m 的有效上限，掩码外 8 像素一圈也一样，所以 12-14 的 D 项（看外圈）判不了；12-14 第 5 项
  就把它们沿相机射线从 0.1 m 到 3 m 整段做成障碍，射线锥从箱堆前方穿过。
- 修正：`geometry.no_depth_detection_policy.own_far_returns`（不写 = 不变）。0.1-3 m 内没有深度、但自身 3 m 外的回波
  ≥ 20 个且占掩码一半以上、全部落在工作区外的检测，算工作区外（和外圈规则同一条记录，证据 `own_far_returns`），不做障碍。
  3 m 仍是障碍的有效上限；完全没有回波的像素、近处的检测照旧。
- 三帧直接核对（`perception.no_depth_ring_outside`）：8 个远处检测全部判为工作区外，回波 3.2-4.6 m，底座 x -3.1 .. -4.5 m
  （工作区 x 下限 -1.0 m）；旧规则一个也判不了。
- 变体 `single_carton.field_obsR_20261215_eight_far.json` / `_eight_far_gemini335l.json` = `_eight_smooth` 两份 + 这个选项，
  其它键完全相同。测试 `tests/test_far_returns_20261215.py`。
- 没做：三帧的离线规划重放（现场界面开着，不跑重放）。真机 NOT_RUN。
- 现场树 `/home/jd/eco65-field/20261215-5ae519e`（start.sh 已改指向它，备份 start.sh.bak-20261215-eeaae8e）。建树时从
  20261214-a54b14b 拷来的 GPU 连接文件还是旧端口 38887，已手动改为 18766；建树脚本以后从主目录拷这两个文件。
  核对：选相机（自动 → D435i，`--camera gemini` → 未标定 Gemini 配置）、两份配置 `--check-config`（D435i 无问题项，Gemini
  只有未标定的两项）、两份 `--ui-smoke` 都通过，GPU 密钥登录正常。start.sh / start-field.sh 的 `--check` 在已有界面运行时
  按设计直接退出 1（"已有工作台窗口在运行"），所以这次没走它们。

### 九补：5ae519e 真机仍然失败——同一个袋子被检测了两次

- 作业 7bc31ae9（树 20261215-5ae519e）：6、8 号已判为工作区外，但第 9 号（"box" 0.26）和 8 号是同一个红袋子，掩码重叠 0.969。
  识别阶段把重叠 ≥ 0.95 的后一个当重复项直接跳过、不留记录，建场景时它又成了"没深度的检测"，射线障碍还在
  （仍是 rgbd_neighbor_shadow_15_20_15）。
- 修正（漏洞修正，始终生效）：`site_scene.no_depth_outside_duplicates`，无深度规则判为工作区外的检测，它被跳过的、同样没有
  有效深度的重复项也算工作区外，场景记录 `outside_workspace_duplicates`（为空时不写）。这一帧：9 号 → 8 号的重复，IoU 0.969。
- 测试：`tests/test_far_returns_20261215.py`（重复项、重叠不足 0.95 的保留）、场景构建相关 286 项通过。
- 现场树 `/home/jd/eco65-field/20261215-d833bd1`（start.sh 已改指向它，备份 start.sh.bak-20261215-5ae519e），GPU 连接文件
  这次由建树脚本从主目录拷来（18766）。两份配置检查（D435i 无问题项，Gemini 只有未标定两项）、界面冒烟、选相机都通过。
  四帧（eeaae8e 三帧 + 5ae519e 一帧）的完整规划重放要等现场界面关掉。

