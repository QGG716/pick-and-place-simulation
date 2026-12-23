# ECO65-B 真实现场单箱工作台（2026-11-12）

本入口自动连接已配置设备并持续显示视觉结果；真实运动只由操作者点击“执行单箱”启动。默认只读 `eco65-workbench`、空载 `eco65-workbench-controlled` 和历史仿真查看器仍是独立入口。

**2026-11-19 当前工具间隙：** 用户明确将 `tool_robot_clearance.clearance_m` 从 0.040 m 改为 **0.005 m**，共享单箱配置和本机 CPU 配置均已更新。下文历史 40 mm 结果保留原条件。此项是工具与机器人之间的间隙，不是纸箱尺寸不确定性；其余 2.4 mm 对间隙与完整碰撞几何保持。

**2026-11-19 当前点云排除：** 按用户选择，仅使用任务 `d6d985f1` 失败记录中的 53 个具名点云体原始范围，不外扩 6 cm。`site_scene.upper_carton_pointcloud_artifacts` 显式启用并绑定清单哈希；下箱掩码、支撑区域、固定结构和完整载荷保留。清单是用户现场确认，不是实测空闲空间；详情见文末本次验收。

**2026-11-19 当前尺寸路线：** 默认 `geometry.size_policy=MEASURED_PER_INSTANCE`，不使用尺寸先验，也不要求所有箱子先测出完整尺寸。优先从可见面和侧面测量；仅有可靠局部面时，尝试用同帧 RGB-D 中证实为空的空间约束完整碰撞包络，仍可生成并验证吸取候选。没有唯一尺寸并不等于不可抓。尺寸未知的邻箱保留为保守现场障碍，由本次目标及完整带载路径判断是否可行。历史170×128×101 mm不参与当前恢复。`UNKNOWN_PER_INSTANCE` 仅面诊断和 `CONFIGURED_SINGLE_TYPE` 已知箱型仍是显式独立策略。

## 启动

在仓库根目录、现有 Ubuntu / Humble / `.venv` 环境运行，无需重建接入或标定：

```bash
source /opt/ros/humble/setup.bash
cmake --build build/moveit --target m710_moveit_worker m710_clearance_test -j2
cmake --install build/moveit --prefix "$PWD/install/moveit"
.venv/bin/python -m unloading_sim.workbench.single_carton.ui --check-config
.venv/bin/python -m unloading_sim.workbench.single_carton.ui \
  --config configs/workbench/single_carton.example.json
```

安装过当前包时也可运行 `eco65-workbench-single-carton`。`--ui-smoke` 专用于开发，禁用自动连接并自动关闭；`--check-config` 只检查文件。旧进程不会热更新；现场先按原工作台的停止/持箱处理流程结束旧会话，再启动新版本。串口或机器人被其他进程占用时会报告失败，不抢占连接。

主窗口出现后，三个独立设备线程分别连接。相机优先使用已保存序列号，未指定且只有一台 D435i 才自动选择；多台时错误详情列出序列号。默认 RGB-D 为 **640×480@30fps**，不可用时保留原因，进入“相机配置 / 原始预览”或“现场配置”更改后重启，不自动降分辨率或帧率。

机械臂连接线程会先加载并启用系统中**已保存的 NetworkManager 有线网络配置**，再连接控制器。当前配置为 `ECO65-robot-eno1` / `eno1`，保存的本机地址为 `192.168.1.100/24`，控制器为 `192.168.1.19:8080`。已经激活时仅检查路由，不断开重连；应用不新建网络、不猜地址、不修改配置或 Wi-Fi 默认路由。配置必须为专用有线网络且 `ipv4.never-default=yes`。缺少配置、网卡冲突、权限不足、启用超时或路由仍走 Wi-Fi 时，设备详情显示具体错误，其他设备照常工作；“重试机械臂”会重新检查该网络。

检测和分割两个窗口自动打开，可移动、缩放、独立关闭及重新打开。关闭只隐藏窗口。检测结果含原帧、框、类别和分数；分割结果含对应原帧、掩码和轮廓。分别显示 RGB/depth 帧号、原始帧年龄、处理状态及实际显示刷新率。模型加载和推理失败直接显示，可“重试模型”；不存在演示结果兜底。

设备摘要区始终可见，详情显示地址/串口和失败原因。通信连接、等待首条数据、数据有效、数据过期和执行条件分别显示。某个设备失败不会阻塞另两个设备或视觉窗口。机械臂故障码、关节反馈年龄、吸具压力及其原始年龄显示在任务区。重试连接按钮不会执行运动或阀门命令。

## 配置位置

| 内容 | 文件或字段 |
|---|---|
| 单箱入口 | `configs/workbench/single_carton.example.json` |
| 已保存连接信息 | `device_config`，默认 `outputs/workbench/stage1.local.json`；存在时复用 robot_host、robot_port、serial_port、camera_serial |
| 已保存机器人网络 | `robot_network.manager=NetworkManager`、`connection` 为系统连接名称或 UUID、`interface` 为网卡；`device_config` 中同名对象优先 |
| 连接信息缺省 | 原 `controlled.example.json` 的机械臂地址/端口，单箱配置的串口；不改现场原文件 |
| 相机采集 | `camera.serial / width / height / fps`，缺省空序列号、640、480、30 |
| 尺寸策略 | 当前 `geometry.size_policy=MEASURED_PER_INSTANCE` 及 `size_policy_basis`：逐箱实测或同帧 RGB-D 保守范围，不要求唯一尺寸，不使用箱型先验。保留的 `prior_size_m=[0.17,0.128,0.101]`、`dimension_tolerance_m=0.008` 与任务 `7ccdb15e` 来源均不生效，也可从无先验配置中删除。`UNKNOWN_PER_INSTANCE` 为仅面历史诊断；`CONFIGURED_SINGLE_TYPE` 仅用于明确已知且适用的同箱型 |
| 发送速度 | 单箱配置 `time_scale`，2026-11-12 按用户要求由 10 改为 **1.0**：按原生规划速度发送（规划限速 0.10 rad/s，见 `eco65_controlled_execution.md`），5 ms 周期、跟踪误差、反馈过期和停止阈值不变；空载受控入口仍默认 10，可在其界面单独修改 |
| 实际机器人、TCP、映射 | 原 execution 配置指向的 installation、mapping、snapshot；snapshot **只提供硬件模型** |
| 原始外参 | `configs/workbench/reference/active_extrinsics.json`，原字节及历史状态不变 |
| 真实现场 | `site_scene`，默认 `configs/workbench/real_site.example.json` |
| 本次点云清单 | 现场配置 `upper_carton_pointcloud_artifacts.mode=USER_CONFIRMED_NAMED_LIST`，`manifest` 指向 `configs/workbench/field/upper_carton_artifacts_20261119_d6d985f1.json`，`manifest_sha256` 绑定原始范围；设为 `{"mode":"KEEP"}` 可完整保留点云。缺省为 KEEP，不支持扩大邻域式忽略 |
| 本轮承接策略 | 单箱配置 `release_policy=USER_DEFERRED_RECEIVER_QUALIFICATION` 及 `receiver_qualification_basis`；延期不改变环境碰撞检查 |
| 本轮未观测区域 | 现场配置 `unknown_policy=USER_CONFIRMED_CLEAR` 及 `unknown_clearance_basis`；按用户“未观测区域都已清空”确认，不生成未知体素障碍，实测障碍仍保留 |
| 检测模型 | `detector.dino_directory / sam_directory`，HF config/safetensors；初始化一次。`detector.backend` 选 `local`（本机 CPU 2 线程或本机 CUDA）或 `remote_ssh`（远程 GPU 服务器，2026-11-13 起默认），两者之间不静默切换 |
| 远程 GPU 连接 | 主机、端口、用户、密钥写在被忽略的 `outputs/workbench/remote_detector.local.json`（`detector.remote_config`），不进仓库；Python、目录、设备、超时在单箱配置 `detector.remote` |
| 记录 | `outputs/single_carton/<task_id>/` |

界面“现场配置”可编辑、滚动和复制单箱、现场、连接 JSON；保存后要求重启，不在活动任务或持箱时应用。建议将现场配置另存到忽略的 `outputs/workbench/real_site.local.json`，并修改单箱配置的 `site_scene`。所有数值用米、弧度、秒、千克；界面关节以固定精度度数显示。

标定和安装文件中旧的 `SOLVED_REQUIRES_VALIDATION` 等标签是原始证据，用户本轮现场确认单独绑定，不改成伪造的实测验收报告。当前现场约定 world=base_link、相机在 link_1；不会读取历史仿真的 `T_W_D` 或旧基座位置来移动现场障碍。

## 现场环境与承接位置

真实场景由冻结的当前 RGB-D、目标完整包络、其他检测物、未分类可见障碍和已有现场测量组成。未解邻箱同时保留实测表面和可能隐藏的体积，不因其无法唯一恢复而统一拒绝全部目标。局部面内向半空间与已有可见范围约束决定可能体积，仅传感器证实为空的完整格可以排除；无可靠面的实例保留更宽范围。静态障碍只查询强制工作范围内的交集，这不表示纸箱在工作范围边界结束，也不能将该裁剪结果用于附着载荷。机器人自身深度点仅在落入同次 q_capture 的源 CAD 凸实体内部时去除；机器人所有碰撞实体仍在原生模型中。

仅正面可见时，算法保留包含实际观测面点的全部非自由连通区域：前景遮挡、无深度和画面边界均不作为箱边。若同帧远背景围住该区域，可得面内范围；沿真实观测点向箱内延伸，若遇到有完整投影覆盖的实测自由空间，可得厚度上界。二者都有限时，使用包含所有可容许尺寸、中心和面内方向的碰撞包络，界面标注“保守包络，非实测箱尺寸”。3 m搜索距离只是有限搜索预算，无空隙证据时不会变成3 m箱长。该方法沿用可信局部平面模型和6 mm自由空间余量；不会把推断的隐藏面当成吸盘密封面。

若同帧仍不能约束待抓目标的完整载荷范围，保留接触候选并说明缺失边界；其他目标仍可规划。未知邻箱可能体积与目标包络冲突时，返回几何不确定性原因，不报告实物穿透，也不把未搜索候选算作物理无解。新观测可重新收紧这些范围，当前任务的冻结数据不会被实时推理替换。

`workspace_bounds_m` 指定有限工作范围，范围数值本身不是现场空旷声明。原生检查覆盖每个机器人连杆和附着包络，并保留工作范围边界。`voxel_m` 默认 0.04 m，粗网格可能产生保守拒绝；可在配置资源上限内减小。只有整个体素投影均有更远有效深度，才记为已观测自由空间。

用户最新明确确认“未观测区域都已清空，无需检查碰撞”。当前现场配置因此采用
`unknown_policy=USER_CONFIRMED_CLEAR`，并在 `unknown_clearance_basis` 中记录本次用户确认。
无深度、遮挡后方和视野外的**未知体素**不再生成碰撞障碍；这是用户现场确认，不伪称传感器已观测。
RGB-D 实测障碍、邻箱、固定障碍、机械臂/吸具、完整箱体及工作范围边界仍参与碰撞检查。
显式改为 `OCCUPIED` 可恢复未知占用策略；缺少策略或清空依据会报告配置错误，不静默清空。

后续新增的固定桌体、支架可使用 `fixed_obstacles` 补充。局部实测空旷区可用 `measured_clear_regions` 指定并记录依据。以上配置及本轮整体未知区清空确认，均不会抹去本次观察到的障碍。

现场模板的 `fixed_obstacles`、`measured_clear_regions` 为空、`receiver=null`，因为本轮没有提供桌体、盲区和承接面的实测尺寸。**这些值不能用仿真传送带或猜测坐标代填。**

本轮按用户明确要求，单箱配置采用 `release_policy=USER_DEFERRED_RECEIVER_QUALIFICATION`，
并用 `receiver_qualification_basis` 绑定该要求。此时 `receiver` 可为空，规划不再要求补填承接区测量；
计划、实际释放检查和最终任务状态记录 `RECEIVER_QUALIFICATION_DEFERRED_BY_USER`、`support_confirmed=false`。
延期只涉及承接区资格核验：完整箱体及不确定包络、带载终态、独立带载回程、全部发送路径检查、
现场已观测障碍均保留，未知区域采用上文单独的用户清空策略；不会生成虚假支撑物，也不给载荷与实际障碍增加接触豁免。

以后显式选择 `MEASURED_SITE_RECEIVER_REQUIRED` 时才必须填写实测 `receiver`；缺少配置会在候选搜索前
直接报告 `SITE_RECEIVER_NOT_CONFIGURED`，不会静默延期或重复报告 32 次轨迹不可行。
以下是固定障碍、已测空旷区及可选承接区的格式示例，数字仅说明格式，必须换成现场测量：

```json
{
  "fixed_obstacles": [{
    "id": "site_receiving_table",
    "size_m": [0.50, 0.40, 0.04],
    "pose": [[1,0,0,0.35],[0,1,0,-0.30],[0,0,1,0.08],[0,0,0,1]],
    "measurement_basis": "填写现场测量日期、方法及实际数值来源"
  }],
  "measured_clear_regions": [{
    "bounds_m": [[-0.10,-0.15,0.15],[0.20,0.15,0.50]],
    "measurement_basis": "填写该盲区已核对无固定障碍的现场依据"
  }],
  "receiver": {
    "support_ids": ["site_receiving_table"],
    "bounds_m": [[0.12,-0.48,0.06],[0.58,-0.12,0.10]],
    "margin_m": 0.003,
    "measurement_basis": "填写承接面实测依据"
  }
}
```

选择实测承接策略时，receiver 上边界 Z 必须等于已绑定支撑物的水平顶面，水平范围必须落在实际桌面内。返回同一 q_start 后，完整包络须在该范围内、底部与顶面间隙不超过 5 mm；所有保留的几何假设也必须满足承接高度。它是基于现场几何的检查，不等于接触传感器已证实支撑。

## 部分可见纸箱

从同帧 SAM 掩码提取深度，去除跳变、无效深度和离群点，确定性 RANSAC 拟合局部平面。真实可见的平面到更远背景的深度棱边，以及可见侧面法向，可以约束方向与中心；图像边界、前景遮挡边缘和 SAM 自身边缘不自动变成箱边。

当前 `MEASURED_PER_INSTANCE` 使用同帧点云的主平面、近似正交侧面及可见边界逐箱测量，显式忽略历史尺寸。实测面、尺寸与位姿保存在 `measured_box`；碰撞使用单独的保守包络，直接边界加入像素与噪声区间，缺失边界采用用户给定的 0.40 m 最长边上界。未见背面不标为观测，未能恢复完整箱体时仍保留深度连续实测面与实际 CAD 密封候选。存在完整目标但邻箱尺寸未解时，邻箱按视线延伸为保守障碍，任务可以进入 `TARGET_READY`；后续碰撞或场景审计仍可拒绝。只有没有完整目标时才进入 `GEOMETRY_UNRESOLVED`，未搜索候选不报为无解。具体范围及未验证项见文末步骤 2、3。

明确适用的 `CONFIGURED_SINGLE_TYPE` 模式继续从配置读取尺寸先验，保留尺寸排列、连续 yaw 区间及中心区间和所有可行假设的保守包络，区分 `observed_faces`、`inferred_faces`、`uncertainty`、`nominal_size_m` 和碰撞用 `size_m`；厚度来自先验时 `hidden_extent_measured=false`。该模式没有作为无先验测量失败后的回退。`UNKNOWN_PER_INSTANCE` 只提取实测面，历史诊断脚本可通过 `--config` 显式指定此模式的文件。

`dimension_tolerance_m` 应填写现场箱型量测的实际误差界。默认 8 mm 会保守扩大箱体；在显式实测承接策略下，如果这使返回后的底部高度区间超过承接面的 5 mm 允许范围，系统会报告 `GEOMETRY_UNCERTAINTY_AFFECTS_RECEIVER`。本轮延期策略仍保留相同的完整碰撞包络，不会为跑通路径在执行时自行缩小它。

候选只在实际观察到的深度连续面上生成。真实 CAD 密封轮廓及周围 3 mm 边缘带都检查深度支持，未观测孔洞不补成密封面。预计密封杯和允许目标边缘接触的被动杯唇分开，全部 12 杯共用一个阀门，未密封杯不能算成独立控制或密封证据。带载原生检查使用完整不确定包络，并在固定附着关系中复核可见接触区、密封间隙和所有允许杯唇的穿入限值。

部分出画面、被邻箱遮挡或只看到局部平面本身不是拒绝原因。可见区域不足、法向不可靠、观测与尺寸先验冲突、带载包络碰撞，会给出各自原因。只有显式占用策略才检查未知体素，只有实测承接策略才检查承接高度。用户确认盲区清空不改变箱体自身的尺寸和姿态不确定包络。

## 现场操作与验收

1. 在控制器中核对单箱设定为工具 1.5 kg + 箱子 2 kg，即 3.5 kg；本入口只读取设定，不自动写工具配置。机械臂额定 5 kg。打开新入口，检查三类设备状态、故障详情、实时检测和分割窗口。
2. 配好实际箱型和现场障碍。选择停稳、带箱能返回并释放的位置；此处就是本任务起点，不使用零位或 HOME。本轮界面应显示“承接区资格核验延期；支撑未确认”及“未观测区域：用户已确认清空”，不要求补填 receiver 或盲区测量来开始规划。
3. 准备一个**部分出画面或部分遮挡，但可见面足以密封**的真实箱体。点击“准备观测 / 锁定起始点”。关节持续停稳至少 0.4 s，RGB-D 年龄不超过 100 ms，采集关联关节接收时差不超过 30 ms。q_start 只冻结一次；相机坐标使用 q_capture，绝不使用推理结束时姿态。
4. 查看冻结图像、恢复几何和不确定包络，选择检测编号或留空自动选择，点击“规划所选箱”。查看完整预览；计划包含接近、接触、带载脱离、独立规划的带载返回，并先验查带载终态及释放包络。
5. 操作者点击“执行单箱”。执行前再次停稳取景，检查关节起点、目标深度覆盖、外观、场景深度、会话及文件版本；变化时作废计划，重新准备。局部连续深度变化独立检查，小障碍不会因只占全图很少像素而被忽略。后台视觉继续，绝不替换任务目标或轨迹。
6. 实测接触 FK 合格后才建立真空；吸具通道至少两条新心跳、跨度至少 1 s 且 ≤−60 kPa 才脱离。带载压力 >−30 kPa 停止。带箱实测返回同一 q_start 后，复核释放几何并发释放；两条新心跳跨度至少 1 s、≥−10 kPa 才完成。吸附/释放各超时 3 s，压力最大年龄 3 s，保留原始心跳时间，不插值假高频数据。
7. 验收记录应包含实际箱体与遮挡方式、原始 RGB-D/掩码、可见支持区、所有规划阶段、关节/压力反馈、带箱回起点及释放结果。只有实际完整链路才标记 `PHYSICAL_CYCLE_COMPLETE`。另由现场安排低速停止验收，核对反馈确认、停止后不续跑和不自动释放。

停止处理和压力监测独立于视觉。发送仍为纯 5 ms CANFD，高跟随参数、迟发/反馈过期/故障停止阈值不变。取消不会等待 SAM 完成。关闭结果窗口只隐藏显示；关闭主窗口在后台处理停止与资源关闭，可能持箱或 `STOP_UNCONFIRMED` 时保留连接并提示现场处理，不自动释放、回家、恢复或重试任务。

点击准备后立即显示“已受理”，准备按钮在当前操作结束前禁用，任务栏显示用时。
前 4 s 取景期间，详情每 250 ms 显示停稳窗口、关节位置范围/速度、RGB-D 年龄及配对时差。
停稳仍要求位置范围 ≤0.02°、速度 ≤0.5°/s；优先使用控制器原 UDP 的有效实测速度，
缺少时回退到实际位置样本差分，绝不补零。反馈窗口至少 0.4 s、样本间隔不超过 100 ms。
这样避免编码器极小跳动除以不规则短采样间隔产生虚假速度峰值，同时保留实际位置变化检查。

取景成功即显示原始冻结图像、q_start、q_capture 和帧号；随后复用已加载模型处理这同一帧。
若模型仍在处理实时帧，会显示“等待当前帧推理结束后处理已锁定帧”，接着显示检测或 SAM 阶段及用时。
实时窗口已有结果不代表新任务已经冻结；不能拿几十秒前的框/掩码套到新图像。
取景失败会在任务详情及提示栏显示具体未通过条件；不用重复连点按钮。
调整现场状态或等待设备恢复后可重新准备；新任务会清空旧图像对应的分割、几何及计划。

## 任务记录

每次准备建立独立 `outputs/single_carton/<task_id>/`。重新观测建立新任务，保留旧任务与拒绝原因。

| 文件 | 证据 |
|---|---|
| `observation.json/.npz` | 原 RGB-D、内参/尺度、帧号与时钟、q_capture、q_start、采集变换；`capture_checks` 保存停稳、实测速率来源及配对数值 |
| `detections.json`、`segmentation.npz`、`geometry.json` | 同帧检测来源、掩码、实测接触区、推断部分、有限假设、拒绝原因；检测与掩码在场景构建前保存，后续场景失败也可按原帧回放 |
| `site-scene.json` | 冻结现场障碍、未知空间策略及用户确认依据、未知总数/参与碰撞数、测量区域、自身深度去除统计；仿真物体导入数为 0 |
| 候选子目录及 `planning-failures.json` | 发出前保存的每次 Pilz/OMPL 请求、独立回复、超时类别和完整发送路径检查 |
| `complete-plan.json` | 四段计划、固定附着、现场释放检查及代码/模型/配置 SHA-256 绑定 |
| `pre_execute_observation.json/.npz` | 执行前新采集；旧观测的时间戳不变 |
| `events.jsonl`、`motion/<motion_task_id>/` | 阶段、原始压力心跳、实际关节、阀门字节、5 ms 发送时间与抖动、停止反馈 |
| `result.json` | 最终状态和实机验收结论；取景超时的 `evidence` 保留具体等待条件与数值；未运行、失败或假设备不能产生实机完成结论 |

目标附着时原生场景移除其同 ID 的世界物体，改用完整附着包络；邻箱、现场固定物和未知障碍保留。持续视觉仅更新显示，不能把附着目标重新写入正在执行的场景。

## 软件验证与实机范围

定向测试命令：

```bash
xvfb-run -a .venv/bin/pytest -q tests/test_single_carton_*.py \
  tests/test_controlled_status_ui.py tests/test_controlled_read_ui.py \
  tests/test_controlled_execution.py tests/test_controlled_payload_setting.py \
  tests/test_controlled_goal_planning.py tests/test_workbench_readonly.py \
  tests/test_workbench_coordinates.py tests/test_workbench_installation.py
source /opt/ros/humble/setup.bash
build/moveit/m710_clearance_test optimized
build/moveit/m710_clearance_test reference
.venv/bin/python tools/check_eco65_single_carton_native.py
```

最终结果 **271 passed，0 failed，0 skipped**。测试覆盖自动连接与独立失败、640×480@30fps 无静默切换、当前帧+最新待处理帧、检测先于 SAM、重连作废、GPU 忙时立即取消、Tk 控件像素位置稳定、滚动位置保留、分窗隐藏/重开、部分出视场/遮挡/孔洞、源 CAD 密封、完整不确定包络、现场场景贯通四段请求和原执行/停止回归。

原生 optimized/reference 两种碰撞检查均 PASS，保留 715 个机器人/工具碰撞形状及 12 杯。原生组件规划及 491 个最终轨迹点碰撞检查 PASS，不连接硬件，也不签发执行许可；它不是四段完整实机任务。本地真实 HF 权重已完成拆分后的 DINO 与 SAM 前向 API 检查，输入为合成图像；这不是现场识别质量验收。

开发期间检测到本机 D435i 和串口，串口由已有 Python 会话占用；未接管现有会话，未进行新实机抓放。**本轮自动连接实际设备、真实连续识别质量、部分可见实箱完整抓放及带载停止验收均为 NOT_RUN**。软件报告见 `docs/evidence/eco65_real_site_20261112/software_report.json`；历史成功/失败记录保留原样。

### 2026-11-12 晚间：恢复已保存的机器人网络

现场连接失败定位为 `eno1` 链路正常但保存的机器人网络未激活，没有 IPv4 地址，控制器访问错误地经过 Wi-Fi。启用原 `ECO65-robot-eno1` 后，`192.168.1.19:8080` TCP 可达，只读状态查询返回六关节及 `err:[0]`；现有工作台随后显示机器人数据有效，保留其连接，没有抢占。该记录仅证明现场网络与关节反馈恢复，抓放验收仍 NOT_RUN。

新增启动逻辑在机械臂设备线程中自动读取、必要时激活上述保存配置，再进入原 SDK 连接。92 项定向回归通过，覆盖激活顺序、已有连接不重复激活、错误路由、缺少配置/命令/权限、超时、其他网卡配置冲突及网络恢复期间相机和真空不阻塞。`--ui-smoke` 仍不触碰网络或设备。见同目录证据 `network_startup_report.json`。

### 2026-11-12 晚间：准备观测反馈与停稳检查

现场最近两次准备均进入后台后在 4 s 取景等待中拒绝，错误为
`NO_FRESH_STATIONARY_RGBD_JOINT_PAIR_WITHIN_30_MS`，尚未进入箱体恢复。
旧版该错误同时包含停稳、帧年龄及配对差等条件，没有保存子项数值，不能单凭错误码断定一定是 30 ms 配对超限。
只读 TCP 采样约 3 s、120 条，六关节位置范围为 0.004–0.007°；这不是同步 UDP/RGB-D 验收。

本次修复包括优先使用实测 UDP 速度的停稳判断、逐项取景进度、锁定后立即显示原始帧、
同一模型队列的任务进度、旧任务数据清空，以及失败诊断落盘。未知/无效速度不冒充实测速度。
219 项定向回归通过，覆盖编码器量化跳动、真实速度或位置超限、反馈间断、帧过期/未来时钟、
配对超限、会话变化、按钮即时反馈、失败可重试、旧掩码隔离和取消不等待推理。
Tk 实际像素位置回归及假设备截图检查通过；见 `capture_feedback_report.json` 和 `capture_feedback_pytest.xml`。

原工作台进程没有被中断或接管。重新打开软件后再点击准备，新版本才能显示以上诊断。
本次开发没有运动/阀门命令；修复后的现场冻结观测及真实抓放仍 **NOT_RUN**，不能由合成测试替代。

### 2026-11-12：承接区策略冲突与保存任务复核

现场任务 `4cde3b86824046f99bc8085d419deb83` 已完成新版本的冻结观测：停稳窗口约 0.405 s、
实测最大速度 0.03°/s、位置范围 0.006°、RGB-D 年龄约 46 ms、关节配对差约 3.83 ms。
恢复 1 个箱体、生成 32 个接触候选后，全部在承接配置检查处退出，尚未进入带载终态碰撞检查。
本次将默认配置、校验、实机规划和界面统一恢复为用户明确要求的承接区资格核验延期策略，
显式实测策略仍保留；延期记录不声明支撑或现场抓放已验证。

使用该任务原始 RGB-D、SAM 掩码和 q_start 离线复核时，还定位到 OpenCV 矩形边长的
float32 归一化引入了约 2.04e-8 的旋转正交误差，超过原生 1e-8 刚体检查阈值。
已将由测量生成坐标轴的归一化改为 float64；不修改原标定、不修补输入变换、不放宽原生检查。
同帧重新恢复后正交误差约 1.51e-15，箱角最大变化约 5.3e-11 m；原任务文件保留原样。

在用户后续确认清空之前，32 个候选均进入原生带载终态检查并全部拒绝：`base_link` 与未知区域
`rgbd_unknown_18_18_0` 的间隙约 1.63 mm，小于要求的 2.4 mm。
该未知柱在 base_link 下范围为 X=[−0.08,−0.04] m、Y=[−0.08,−0.04] m、Z=[−0.15,1.33] m。
这是保守未知空间检查，不是已经观测到真实物体碰撞；界面现在用 `LOADED_Q_START_UNKNOWN_SPACE`
说明区域及所需信息。现场场景仍保留 1705 个未知区域物体、40 个观测物体和 6 个范围边界，
没有加入假承接面或沿用仿真设备。该结果保留为清空确认之前的诊断证据。

更新后重新打开工作台、重新准备观测和规划；旧任务不会直接恢复执行。
用户随后确认所有未观测区域已经清空，当前配置据此仅移除未知体素碰撞物，
实际观测及固定障碍保留；不再要求补填盲区测量才能开始规划。
开发诊断不签发执行许可、不发送硬件命令；实机抓放 **NOT_RUN**。

最终定向回归 **217 passed，0 failed，0 skipped**，覆盖延期策略的实际现场入口、明确实测策略仍拒绝缺失配置、
用户清空策略只移除未知物体而逐项保留实际障碍、明确占用策略、完整带载回程拒绝、float64 刚体精度、现场部分观测及执行/压力/停止回归。
报告见 `docs/evidence/eco65_real_site_20261112/receiver_policy_report.json` 和 `receiver_policy_pytest.xml`。

按最新用户清空确认，使用同次 RGB-D、原掩码和 q_capture 重新构建场景：移除 1705 个未知物体，
40 个观测障碍及 6 个工作范围边界与原记录逐项完全一致。32/32 带载起点原生检查通过。
另对第一个候选离线检查完整链路，其接近阶段 Pilz 未通过、OMPL 在 25 s 求解预算内未找到路径；
该结果只涉及此候选，不表示其余 31 个候选不可行，也不是可执行完整计划。
工作台规划仍按顺序继续搜索候选，每个候选保留独立原生记录。实际任务需重启应用后重新冻结观测、规划和预览，
仅操作者点击“执行单箱”才能启动；本轮没有实机运动或阀门指令。

### 2026-11-12 深夜：全链路离线贯通与原速发送

现场任务 `bb88010f39ae4abdbccfeac31472d687` 已完成冻结观测、检测和 SAM，但 32 个候选全部在接近段耗尽求解预算，
整体规划约 16 min 后拒绝。用该任务原始 RGB-D、原掩码、q_capture 和 q_start，用新工具
`tools/replay_single_carton_record.py` 离线复核（不导入设备、不签发许可、源记录哈希前后一致），定位并修复：

1. **箱型先验**：按任务 `7ccdb15e` 实测改为 170×128×101 mm，`prior_measurement_basis` 必填。
   可见面另行贴合到箱体正下方实测的水平支撑面（泡沫托盘顶面），只去掉支撑面以下的包络体积。
2. **场景体素**：目标自身平面、侧面与深度跳变飞点不再生成障碍；目标附近的实测点只取实测范围。
   在用户已确认未观测区域清空的策略下，远离目标的观测体素只把**朝向相机一侧**收紧到实测点 +3 mm，
   背面保留整格；显式 `OCCUPIED` 策略不收紧。
3. **两阶段候选搜索**：先对全部候选做带载起点、接近/接触/脱离终态的原生 IK 与碰撞预检；
   吸具或箱体与环境相撞的候选直接排除（与 IK 分支无关），终态全部通过的候选优先完整规划，
   接近段以预检得到的关节目标规划。IK 种子只用本次任务自己的解。
4. **Pilz LIN 降速重规划**：直线段因关节加速度越限失败时，依次以 0.5/0.25/0.1 倍速度重新原生规划，
   不退回自由空间搜索；每次请求单独保存。
5. **脱离方案**：沿法向直线外拉被前方托盘隔条阻挡时，依次尝试 45° 斜向（外 40 mm、上 40 mm）
   和先抬升（外 10 mm、上 50 mm），全部带完整附着箱体和全部检查。
6. **原速发送**：按用户要求，`time_scale` 由 10 改为 1。原生轨迹的节点速度已经顶满 0.10 rad/s 和 0.20 rad/s² 限值，
   五次插值在节点之间会略微超出，因此只在越限时按 ×1.1/1.25/1.5/2 逐级放慢到满足限值为止；仍越限则拒绝。
   实际使用的倍数逐段写入计划证据并在预览中显示。

复核结果（**离线，不可执行，不是实机验收**）：恢复箱体包络 0.200×0.151×0.109 m；预检 32 个候选中 18 个
因吸具与托盘相撞被排除，6 个终态全部通过。第一个终态通过的候选 11 得到完整四段计划：

| 段 | 规划器 | 发送缩放 | 发送点数 | 时长 |
|---|---|---|---|---|
| 接近 | Pilz PTP | ×1.25 | 8205 | 41.02 s |
| 接触 | Pilz LIN 0.25 倍 | ×2 | 682 | 3.41 s |
| 脱离（45° 方案） | Pilz LIN 0.25 倍 | ×2 | 1103 | 5.51 s |
| 带载返回 q_start | Pilz PTP | ×1.25 | 7929 | 39.64 s |

四段原生规划和最终发送路径碰撞检查均 PASS；接触 FK 6 杯密封、最大间隙 0、边缘余量 21.3 mm，被动杯唇未穿入。
承接区仍为 `RECEIVER_QUALIFICATION_DEFERRED_BY_USER`、支撑未确认。运动总时长约 90 s（另加真空等待）。

离线规划耗时约 22 min，其中大部分是每段原生输出的全模型稠密距离检查（接近段约 95 s）以及排在候选 11 前面、
已证实无解的候选消耗的 OMPL 预算；本机 CPU 同时被正在运行的工作台持续推理占用。这一耗时仍需继续优化。

**GPU 推理**：新建并行环境 `.venv-workbench-cuda`（torch 2.5.1+cu124，其余包与 `.venv-workbench` 完全一致，
原环境未改动）。RTX 3050 Ti 4 GB 上 DINO 约 0.8 s；SAM fp32 显存不足，fp16 约 0.32 s，掩码与现场 CPU 结果 IoU 0.9998；
同负载下 CPU 2 线程 SAM 约 20.7 s。现场配置仍为 CPU，尚未切换。

定向回归 **328 passed**，原生 optimized/reference 碰撞检查 PASS。实机冻结观测、规划、执行及抓放仍 **NOT_RUN**：
需要重启工作台加载新代码，重新准备观测、规划、预览，由操作者点击“执行单箱”。
报告见 `full_chain_replay_report.json` 和 `full_chain_pytest.xml`。

### 2026-11-13：现场检测切到远程 GPU 服务器

按用户要求，单箱配置的 `detector.backend` 改为 `remote_ssh`：Grounding DINO + SAM 在 GPU 服务器
（RTX 4090 49 GB）上运行，现场电脑只负责采集、几何恢复、场景、规划与执行。LiveVision 仍是唯一的模型持有者，
调度方式（当前帧 + 一个最新待处理帧）、冻结帧推理、同帧掩码绑定均不变；推理结果不授权任何运动或阀门命令。

- **连接**：SSH 密钥认证，严格校验主机密钥，不在服务器开放端口。主机、端口、用户、密钥写在被忽略的
  `outputs/workbench/remote_detector.local.json`，仓库只保存 Python、目录、设备与超时。
- **一致性**：本机和服务器共用 `hf_detector_core.py`（推理逻辑与原本地实现相同）。每次连接都上传核心与服务端脚本，
  服务器报告的两份代码 SHA-256 以及全部模型文件 SHA-256 必须与现场电脑一致，否则拒绝推理。
  图像以无损 PNG 上传并校验摘要，掩码以位压缩 npz 返回、禁止 pickle，形状、数量、数值逐项检查。
- **故障**：单次请求超过 `request_timeout_s`（20 s）、连接断开、服务端崩溃或结果格式错误时直接报错，
  检测窗口显示故障，“重试模型”会重新连接并重新校验；**不静默回退**到本机 CPU 或其他后端。
- **服务器环境**：`/root/eco65-gpu-infer-venv`，按 `tools/remote_detector/closure.txt` 离线 `--require-hashes` 安装，
  版本与现场 `.venv-workbench-cuda` 完全一致（torch 2.5.1+cu124、transformers 4.44.2）。部署步骤见 `tools/remote_detector/README.md`。

用保存的现场帧 bb88010f 自检（`tools/remote_detector/selftest.py`，**不是现场验收**）：连接、校验、加载 6.5 s；
之后每帧检测往返约 0.30 s、分割约 0.18 s（服务器内推理约 0.19 s / 0.11 s）。检测框与现场 CPU 结果相差 0.01 像素、
分数 0.4652 对 0.4656，掩码 IoU 1.0。此前现场 CPU 的同一任务感知约 65 s；切换后现场电脑 CPU 不再被持续推理占用，
对原生规划耗时也有利。

`tools/replay_single_carton_record.py --detector config` 可在保存记录上用当前配置的后端重新检测分割，再跑几何、场景和规划。

用远程 GPU 重新检测分割后，在同一保存记录上跑完整离线链路（`--detector config`，**不可执行、不是实机验收**）：
检测 + 分割约 1.1 s（含首帧预热），几何 + 场景约 20.8 s，规划约 17 min（上一轮本机 CPU 同时推理时约 22 min）。
恢复的箱体包络、候选编号（候选 11，6 杯密封）、四段规划器、发送缩放和时长都与上一轮相同，四段原生规划及最终发送路径检查全部 PASS，
运动总时长约 90 s。定向回归 **335 passed**。现场实际取景、规划、执行仍 **NOT_RUN**。
报告见 `gpu_detector_selftest.json`、`gpu_full_chain_replay_report.json` 和 `gpu_detector_pytest.xml`。

### 2026-11-13 晚：规划提速（A～D）

现场任务 `2814e675` 用远程 GPU 检测，感知约 20 s，但规划约 23 min 后 32 个候选全部被拒。逐项统计原生调用耗时，
慢在四处：OMPL 预算耗尽 46%、最终发送路径稠密检查 38%、Pilz 直连规划 14%，其余不到 2%。按用户要求做了以下四项，
**任何间隙、余量、检查密度、接触和密封规则都没有改**，原生规划程序也没有改：

- **A 原位包络先检**：规划前先检查箱体在原位时的完整碰撞包络。它与吸取候选无关，若与非支撑实测物体确定相交（深度 > 1 mm），
  或超出现场工作范围，立即报告 `TARGET_PAYLOAD_INTERSECTS_AT_REST` 和具体物体，不做任何路径规划。
  脱离终态或脱离起点的箱体与环境冲突超过逆解容差时，整个目标停止搜索（`TARGET_PAYLOAD_BLOCKED_AT_REST`）。
- **B 多起点逆解**：预检逆解除 q_start 和本次任务自己的解外，再用 64 个固定伪随机起点（每次运行相同），
  按与 q_start 的距离排序，最多检查 3 个不同分支。每个位姿只写一个记录文件，含全部起点和回复。
- **C 先规划、后稠密检查**：四段都规划出来，且起点、终点都合格之后，才按检查量从小到大做最终发送路径检查。
  预检得到接近终点关节角的候选，先从该关节角规划接触和脱离，再在两个进程上同时规划接近和带载返回。
- **D 并行检查**：最终发送路径按连续区段拆给主进程和 `native_check_workers`（默认 6）个常驻原生进程，相邻区段共享边界状态，
  每个状态仍被检查且只检查一次。辅助进程在后台启动，没就绪时只是并行度降低，不会降低检查要求。
  规划失败汇总区分阶段和失败类型，例如 `approach:NATIVE_SOLVER_BUDGET_EXHAUSTED` 与 `return:SENT_PATH_REJECTED`。

离线复核结果（**不可执行、不是实机验收**）：

| 记录 | 改前 | 改后 |
|---|---|---|
| `2814e675`（原位包络与实测物体相交 20.5 mm） | 规划约 23 min 后全部拒绝 | 0.14 s 直接给出原因和物体编号 |
| `bb88010f`（可行） | 规划约 17 min 得到完整计划 | 约 11.6 min 得到完整计划 |

bb88010f 这次多起点逆解找到 11 个终态全部通过的候选（改前 6 个），最终用候选 18（4 杯密封、45° 脱离），
四段发送路径检查共约 3 min（改前约 13.5 min），运动总时长约 80 s。剩余时间主要是 Pilz 规划器自带的输出检查
（每个 PTP 段约 1 min、单进程，合计约 4.9 min）和不可行候选耗尽 OMPL 预算（约 4.7 min）。
定向回归 **352 passed**（运行时工作区里还有另一会话未提交的执行侧改动）；报告见 `planning_speed_ad_report.json`。

### 2026-11-13 晚：多候选同时规划，去掉重复的规划器输出检查

按用户要求做两项改动，**间隙、余量、检查密度、接触与密封规则均不变**：

- **多候选同时规划**（`parallel_candidate_lanes`，默认 7）：候选按优先级轮流固定分配给原生进程（第 k 个给第 k mod N 个），
  每个进程按顺序只规划分给自己的候选。主线程严格按优先级逐个做发送路径检查，并占用全部进程；
  选中的仍是"优先级最高、规划和检查都通过"的候选，与逐个规划完全相同。
  OMPL 随机种子每个进程只设一次，结果取决于该进程处理过的请求顺序；固定分配保证每个进程的请求顺序可复现。
  检查期间暂停新的候选规划；脱离或返回段的发送路径被拒时，该候选回到原进程换下一个脱离方案重规划。
  进程出错或被取消后会关闭，不再分配请求；任何退出都会停止并等待全部规划线程结束。
- **去掉重复检查**：原生规划程序在规划成功后，会对自身返回的路点按关节线性插值做一次稠密间隙检查。
  这与我们随后对**实际发送的五次插值路径**做的检查是同一个函数（`clearance->checkPath`）、同一个 `output` 阶段和分辨率；
  发送路径包含全部返回路点且更密，所以前者是重复检查。新增请求字段 `defer_output_check_to_sent_path`：
  只有实机单箱范围（`PHYSICAL_SINGLE_CARTON`、strict 档、非 planning_only）才允许，其他范围直接报错
  `OUTPUT_CHECK_DEFERRAL_SCOPE_INVALID`；回复状态为 `DEFERRED_TO_CALLER_SENT_PATH_CHECK`。
  Python 只在规划程序声明能力 `single_carton_output_check_deferral` 时才发送这个字段，并只在发了字段时接受推迟状态；
  每段签发前必须有发送路径检查 PASS，否则 `SENT_PATH_CHECK_MISSING`。不带这个字段时，规划程序行为与原来完全相同，
  旧版工作台照常使用。`tools/check_output_check_deferral_scope.py` 用真实规划程序验证这一范围限制。

规划程序已重新编译并安装到 `install/moveit`，旧二进制备份在 `outputs/setup/worker-backup-20261113/`。

bb88010f 离线复核（**不可执行、不是实机验收**）：规划 695 s → **338～361 s**（两次独立运行）；选中的候选（18）、四段规划器、点数、时长、
失败统计与逐个规划完全相同。剩余时间约 51 s 预检、约 91 s 并行规划、约 196 s 发送路径检查（接近段 73 s、返回段 107 s）。
本机为 12 核 16 线程的 i5-12500H，发送路径检查已用 7 个进程。定向回归 **397 passed**（运行时工作区里也有另一会话未提交的执行侧改动），原生 optimized/reference 碰撞检查及组件检查 PASS。报告见 `parallel_planning_report.json`、`output_check_deferral_scope.json`。

### 2026-11-13 夜：用户确认的箱旁误检，先跑通全流程

现场任务 `1980356201804419a9e66e4063b9d732` 在规划前报 `TARGET_PAYLOAD_INTERSECTS_AT_REST`：箱体原位的完整包络与 4 个实测障碍相交（最大 18.7 mm）。
`tools/visualize_single_carton_rest_check.py <task_id>` 生成的诊断图显示：真正落在包络内的障碍点只有 72 个，
都在箱体左下角和右侧边缘、SAM 掩码外 2～5 像素、高出托盘面 0～10 mm（右上另有 6 个约 80 mm 高的点）。
场景把每个 4 cm 网格的点合成一个轴对齐方块，与下方托盘格子里的点连在一起，相交深度因此被放大。
（此前对同位置任务 2814e675 说"托盘隔条高出约 2 cm"是看了合成方块的范围，并非实测点本身。）

用户看图后确认：**箱子旁边的物体都属于误检，原因稍后再查，先把全流程跑通。** 据此新增显式现场配置：

- `target_envelope_points`：默认 `OBSTACLE`（原行为）。现场配置改为 `TARGET_USER_CONFIRMED`，必须填 `target_envelope_points_basis`
  （记录用户确认及任务号）和 `target_envelope_points_margin_m`（0～0.02 m，现填 0.008）。
  落在目标完整包络内、及向外 8 mm 以内的未归属实测点归为目标本身，不作障碍；**不向包络底面以下扩展**，箱子站着的托盘面仍是实测支撑。
  包络外的实测障碍、未重建邻箱、固定障碍、工作范围边界照常保留。`site-scene.json` 记录策略、依据和每个目标被归入的点数，
  并标注 `USER_FIELD_CONFIRMATION_FALSE_OBSTACLES_NOT_SENSOR_OBSERVATION`。8 mm 覆盖障碍方块的 3 mm 测量外扩与带载起点要求的 2.4 mm 间隙。
- 目标附近的障碍若仍与包络相交，按 1 cm 子格只包住各自的实测点重新生成（每个实测点仍被覆盖），不再用整格方块填满空角。

用该任务原始 RGB-D、掩码和 q_start 离线复核（**不可执行、不是实机验收**）：504 个点归为目标，原位包络检查通过；
规划 251 s 得到完整四段计划（候选 7、6 杯密封、45° 脱离），四段原生规划及发送路径检查均 PASS，运动约 80 s。
定向回归 **405 passed**；报告见 `false_obstacle_policy_report.json`。误检根因（掩码边缘、箱体侧边点归属）仍待排查。

### 2026-11-13 夜：控制器带载负载设为 3.5 kg

执行准备报“控制器负载未核对一致”：控制器当前工具为空载测试用的 `Empty3kg`（3.0 kg），单箱要求 3.5 kg（吸具 1.5 kg + 箱子 2 kg）。
用户授权一次性 SDK 写入。工作台关闭后运行 `tools/set_controller_payload_once.py --expected-tool Empty3kg --apply`：
复制当前工具（位姿、质心均为 0，保持不变）新建 `Load3p5kg`，负载 3.5 kg，并选为当前工具；`Arm_Tip`、`Empty3kg` 原样保留。
写入前后均停稳、`idle`、无报警，读回一致，**未发送任何运动指令**。记录：`outputs/controller_configuration/payload-3p5kg-20261113-222907/record.json`。
该脚本在其他进程连着控制器（如工作台）或占用反馈 UDP 端口时拒绝运行。
注意：空载受控入口仍按 3 kg 核对，使用它之前需在控制器中切回 `Empty3kg`。

### 2026-11-13 夜：按用户要求关闭执行前画面复核

现场任务 `6b648ffcdb35403cb9d992e2ed8554be` 规划成功（232 s，四段全部 PASS），点“执行单箱”后在执行前复核报
`TARGET_OR_SCENE_CHANGED_REPLAN`，未运动。用同一位置、场景未动、相隔数分钟的真实帧对比：全图约 41% 的像素深度变化超过 5 mm
（1 m 以外远处背景 72%～87%，为 D435i 远距离深度噪声；全场景要求 ≤1%），工作范围内也有 0.5%～0.75%，
最大连续变化区 131～319 像素（局部变化要求 <9）。即全场景比较在现场静止场景下必然失败。

用户要求取消执行前复核。新增单箱配置 `pre_execute_visual_recheck`：
- `ENABLED`（缺省，原行为）：停稳重新取景，全场景及目标局部比较。
- `TARGET_ONLY`：重新取景，核对会话、起点关节（0.01°）、相机身份及目标局部深度 / 颜色，跳过全场景比较。
  同样 4 组真实静止帧上目标局部比较均 PASS：深度变化 >4 mm 的像素 2.5%～2.9%（限 5%），颜色 0%。
- `DISABLED_BY_USER`（现场配置，依据记录本任务号与用户指令）：不重新取景。

后两者必须填写 `pre_execute_visual_recheck_basis`，事件记录 `pre_execute_recheck` 写明状态和依据。任何档位都保留：
任务记录可写、观测会话未失效、文件版本绑定，以及 `Cycle.start()` 的实时关节检查（数据 ≤0.1 s、已使能、无报警、与 q_start 相差 ≤0.01°）。
**关闭后，规划完成到执行之间如果箱子或场景被改动，程序无法发现，须由操作者确认目标与场景未变。**
启用复核时，新取的帧在比较前先保存为 `pre_execute_observation`，失败时也可复查。
定向回归 **422 passed**。

### 2026-11-13 夜：按用户要求取消起点关节核对

现场任务 `71ce26a3e9cf458e906b065bcb8275e7` 规划成功、画面复核已关闭，点执行后报 `START_CHANGED_REPLAN`，未运动。
原规则要求执行时实时关节与规划锁定的 q_start 相差 ≤0.01°；而机械臂静止时编码器读数本身在 0.001～0.006° 之间跳
（所有保存的停稳窗口共 1939 次非零变化，最大 0.006°），规划又需约 4 分钟，超限必然发生；机械臂并未被移动。

用户选择取消起点核对。新增单箱配置 `start_joint_check`：`ENABLED`（缺省，0.01°）或 `DISABLED_BY_USER`（须填 `start_joint_check_basis`）。
现场配置为后者，依据记录本任务号与用户指令。实现上：
- 规划时把这项设置绑定进**第一段**轨迹包（随包摘要签发，改动即失效），后续三段不带；
- `Cycle.start()` 每次都记录 `start_joint_check` 事件（实时关节、q_start、最大差值、是否限制）；
- 运动引擎只对包内带有 `START_JOINT_CHECK_DISABLED_BY_USER` 及依据的第一段放行起点差值；
  空载受控入口和未绑定的轨迹仍按 0.01°，后续段仍按 0.5° 到位续接规则。

始终保留：反馈 ≤0.1 s、已使能、无报警、关节速度 ≤0.5°/s（静止）；运动中跟踪误差、到位、反馈过期、停止监控不变。
**若规划后机械臂被移动过，第一段的第一个指令会从当前位置跳向规划起点，由操作者负责确认机械臂未动。**
定向回归 **436 passed**。

### 2026-11-16：实时化第 1 步，基线测量（只加计时，不改行为）

按 AGENTS.md 11-16 节第 7 条，本步只加计时。所有检查、阈值和判定都不变，也没有做任何优化。
报告见 `docs/evidence/realtime_20261116_baseline/report.json`。

**开关**：`ECO65_TIMING=1` 打开 Python 侧计时，同时给之后启动的原生 worker 设 `M710_NATIVE_TIMING=1`。两者默认都关闭。
关闭时，每个包装只执行原调用，不记录任何东西，记录文件、回复和判定都与改前相同。
打开时，低频分段先存在内存里；高频分段（监视 tick、RPC、管道、逐文件重哈希、Python GC 停顿）累加到固定大小的直方图。
每个阶段结束后，由后台线程写一次 `timing-<阶段>.json`（observe / prepare_plan / execute，执行子进程另写 `submit-timing.json`）。
原生回复里的 `native_timing` 在交给调用方之前就被去掉。热路径上没有同步写盘。时钟：Python 用 `time.monotonic`，C++ 用 `steady_clock`。

- **原生 worker**：按 init（模型、管线、策略校验）、world 比较与导入、场景 diff、Clearance 与工作区重建、IK、Pilz、OMPL、输出检查、
  validate、checkPath、请求解析和回复序列化分段计时。工作区按阶段累计粗筛（树节点数、AABB 测试数与跳过数）和 FCL 精确距离查询的次数与耗时。
  每次完整的单状态精确检查都计入对数直方图，按阶段和通过/拒绝分开；Python 侧再按 approach / contact / detach / return / loaded-start 标注。
- **规划**：原生调用往返与 JSON 大小、`context()` 中的 `digest(world)`、每次写盘（序列化和写入分开）、`binding()` 逐文件重哈希
  （文件大小与耗时）、`Authority.register` 的摘要、`complete-plan.json`、主 worker 与检查池的启动、预检、各候选通道、主线程等待与发送路径检查。
- **视觉**：freeze 的停稳等待与取帧配对、冻结帧排队、检测和 SAM（远程拆成 PNG 编码、往返中的服务器推理与传输协议、掩码解码）、
  逐箱 reconstruct、`build_scene` 各段（体素角点投影、逐体素自由空间循环、目标点归属、两次 `self_filter.contains`、体素列合并等），以及各次落盘。
- **调度**：execute 入口到首个点发出；每段 submit 的各步（binding 重哈希、authority claim 摘要、管道传输、
  `trajectory-package.json` 序列化与写入、控制器负载查询）；`Cycle.tick` 每次的 RPC 次数与耗时；段间交接拆成规则要求的停留和其余部分。
- **新工具**：`tools/measure_scheduling_fake_io.py` 使用真实的 `Cycle`、真实启动的执行子进程（Supervisor、Authority、记录线程）和真实的 `binding()`，
  只把 SDK 传输和真空串口换成内存 fake（`tools/fake_io_transport.py`）。`tools/summarize_eco65_timing.py` 负责汇总各计时文件。

**测量干扰（已修正）**：第一版把每个分段都保存成对象，计时打开时 5 次 fake IO 周期里有 4 次在 CONTACT 段报
`LIVE_ROBOT_STALE_DISCONNECTED_OR_FAULT` 停止。原因是持有 68 MB 源快照的进程里 gen-2 GC 停顿约 0.12 s，超过了原有的 0.1 s 反馈年龄规则。
这是 fake IO 上的安全停止，没有涉及硬件。改为固定大小的聚合后，计时开和关各 5 次全部完成，结果为 `FAKE_DEVICE_CYCLE_COMPLETE`。

**行为零变化**（远程 GPU 服务器，现有 Humble chroot 与 `/root/v05-gpu-venv`）：
- 原生检查：`m710_clearance_test optimized` 和 `reference` 改前改后都 PASS；去掉计时字段后，两次输出完全一致。
- 原生组件检查：`tools/check_eco65_single_carton_native.py` 改后 PASS。改前代码加改前二进制，与改后计时关、改后计时开相比，5 个记录文件逐项一致。
- 定向 pytest：改前、改后计时关、改后计时开都是 **435 passed，1 failed，0 skipped**。
  失败的是 `test_exact_prior_face_keeps_a_bounded_envelope_that_covers_the_prior`，在本服务器的改前代码上就同样失败（`recover_partial` 返回 140×186×108 mm，数值库版本与现场 `.venv` 不同），不是本步引入的，也没有修改。
- pytest 和组件逐项对比跑在倒数第二个修订上。最后一个修订只改了计时打开时的高频分段聚合和 GC 停顿记录，计时关闭时的路径与原代码等价。
  按用户要求，最后一个修订没有重跑全量检查，只用 10 次 fake IO 周期验证过。

**三个口径的基线**：
- **规划**（`prepare_plan` 入口到 `PLAN_READY`）：**NOT_RUN**，原因是仓库、本机和服务器上都没有保存的现场记录（见下文）。
  报告中给出了 232–361 s 分解与各字段的对应关系：预检对应 `search.screen_candidate`，并行规划对应 `main.wait_planned_candidate` 和
  `lane.plan_candidate`，发送路径检查对应 `sent_check` 以及按段的 `<stage>:output` 单状态直方图。
  合成组件检查（一次小 PTP 加 491 个发送状态，**不是** prepare_plan）：单状态精确检查均值约 2.1 ms，p99 约 2.8 ms；
  validate 请求约 0.33 MB，往返 3.51 s，其中 3.08 s 是 checkPath。
- **视觉**（observe 入口到 `TARGET_READY`）：**NOT_RUN**，原因是没有冻结帧、没有相机，远程检测也未连接。插桩已完成。
- **调度**（fake IO，合成 1.5 s 段，5 次）：execute 入口到首个点发出 **3.25–3.88 s**。
  每次 `binding()` 重哈希 807 个文件约 1.86 s，其中检测模型两个目录（1.31 GB）约 1.67 s。执行路径每个周期调用 5 次
  （execute 入口 1 次，每段 submit 各 1 次），所以第一段要等两次。每段从状态进入到控制器受理约 1.9 s，几乎都是这次重哈希，期间 Cycle 监视不 tick
  （执行进程仍在监控运动）。规则要求的停留另算：到位停留 0.4 s，压力停留 1 s 加上等待第一条合格心跳的时间。
  子进程侧 `trajectory-package.json` 序列化 0.04–0.06 s，管道约 5 ms。每次 tick 有 3 次 RPC，通常每次 <1 ms。
- **原有风险（未修）**：计时关闭时，持有快照的进程 gen-2 GC 停顿仍有 0.04–0.135 s。若恰好落在 `Cycle.tick` 校验 0.1 s 反馈年龄之前，会触发安全停止。

**保存记录**：仓库的 `outputs/` 被忽略，没有任何任务目录；`docs/evidence/` 下只有报告，没有 `observation.npz` 或 `segmentation.npz`。
本机和 GPU 服务器上也都没有。文档提到的 bb88010f、6b648ffc、19803562、71ce26a3、4cde3b86、2814e675、7ccdb15e 均不在这里，
因此同一记录回放的改前改后对比 **NOT_RUN**。用户 2026-11-16 确认：现场电脑上的任务记录和现场本地配置文件都已删除。
记录是原始传感器数据，不重建；这些任务的回放对比和 232–361 s 分解核对因此无法再做。
回放所需的配置可以从仓库取得：`single_carton.example.json` 和 `real_site.example.json` 已含文档记录的现场设定，
`tests/fixtures/eco65_installation_cad_reference.json` 是经用户同意保存的现场 `installation.local.json` 原字节副本（本次组件检查即用它）；
现场未写入仓库的改动已无法找回。

**下一次现场基线的做法**：用 `ECO65_TIMING=1` 启动单箱工作台，只做“准备观测”和“规划所选箱”（规划不发运动或阀门命令），
每个任务目录会生成在现场电脑上测得的 `timing-observe.json` 和 `timing-prepare_plan.json`。计时打开的会话里不要点“执行单箱”
（计时与实机执行同时打开的安全性尚未建立），执行前先关闭计时重启。保留任务目录并上传，即可在同一记录上做 0783e86 与当前提交的
改前改后回放，并补齐规划和视觉基线。

**环境**：没有改内核，也没有动系统 ROS / MoveIt。在现有的 `/root/v05-gpu-venv` 里离线新增了 7 个包，没有升级任何已有包，
新增包的版本和 wheel SHA-256 记在报告 `environment` 中（pytest 8.4.2、pyserial 3.5 及其依赖）。
Python 跑在主机上，原生 worker 通过仓库外的测试用 `env` 包装在现有 chroot 中启动。所有数字都来自共享 GPU 服务器（负载约 20），
不是现场 i5-12500H。

**未做或未验证**：现场记录回放、规划与视觉基线及成功率、真实场景下按 approach/contact/detach/return 分段的单状态分布、
现场电脑上的耗时、真实 SDK/UDP/串口心跳节奏与控制器负载查询延迟、计时打开时的实机执行（安全性未建立），以及任何实机运动、阀门命令或验收，
均为 **NOT_RUN**。

### 2026-11-16：实时化第 2 步，量具与统一截止时间

按 AGENTS.md 11-16 节 §3d 实现，未发现冲突。报告见 `docs/evidence/realtime_20261116_deadline/report.json`。

**量具** `tools/bench_planning_latency.py`：
- `--discover` 用 `ECO65_TIMING=1` 部分回放 `outputs/single_carton/` 和 `outputs/realtime-field-*/` 下完整输入；也可用 `--discover-root DIR` 指定发现根。完整入口基线使用 `--timing` 读已有 `timing-*.json`，回放不等于 prepare_plan 入口计时。
- 按规划、视觉、调度三个口径分别给出 p50 / p95 / max（最近秩，不插值）、成功率、逐环节分解，以及超出预算的环节。
- 没有输入时报 `NO_SAMPLES`，不编数字。不连接设备，不改记录。

**预算表** `configs/workbench/planning_budget.json`：
- 规划总预算 2.0 s，分成 9 个环节，每个环节标明由哪些计时分段测量。
- 状态为 `ALLOCATION_AND_REPORTING_ONLY_NOT_ENFORCED`，只用于分配和报告，不强制执行。
- 视觉、调度口径只测量，不设目标。没有现场基线，第一次现场计时后需要修订。

**统一截止时间**：单箱配置新增可选项 `planning_deadline_s`（0 < s ≤ 3600）。**不填时，所有请求、超时和收尾都与原来完全相同**；示例配置不填。
填写后：
- `prepare_plan` 入口生成绝对截止时间（`time.monotonic()`），传给 `plan_cycle`。
- 每个原生请求的 `request_budget_s` 取原值与剩余时间（减去 0.1 s 回复余量）中较小的一个；同时附带 `absolute_deadline_monotonic_s` 和时钟参考。
- Pilz / OMPL 的 25 s 求解时间、IK 的 110 s，以及 120 / 180 / 240 / 600 s 的 IPC 和检查池等待，都由截止时间截短。
- worker 只在 `PHYSICAL_SINGLE_CARTON` 范围接受绝对截止时间，用它收紧本请求的 `NativeDeadline`。
  时钟参考晚于收到时刻，或截止时间已过 60 s 以上，按 `DEADLINE_CLOCK_DOMAIN_MISMATCH` 拒绝（两边都是 Linux CLOCK_MONOTONIC）。
- 到期时调用方立即返回。没有回复的 worker 不再分配请求，它的回复在后台收走。
- `search_box` 在辅助线程运行，所以不可抢占的 Python 步骤不会拖住返回；辅助线程到期后不再发出请求，也不签发许可。
- 截止时间模式下，worker 在后台关闭；上一次规划遗留的检查池 worker 不会进入下一次的检查池。

**归类**：到期抛出 `PlanningBudgetExhausted`。它不是 `ValueError`，候选和目标的失败处理都不会把它记成不可行；
它也不同于 IPC 失败。worker 返回的 `NATIVE_ABSOLUTE_DEADLINE_EXPIRED`，以及由截止时间截短后出现的 `NATIVE_SOLVER_BUDGET_EXHAUSTED`，都归为预算耗尽。
原有 25 s 单次上限造成的求解耗尽，仍按原来那样记为该候选的结论。
`planning-failures.json` 改为 `{failures, planning_budget}`，逐目标给出状态、候选数、已搜索（已有结论）和未搜索数。**未搜索的不算不可行。**

**未设置时行为不变**：
- `m710_clearance_test optimized` 和 `reference` 都 PASS。
- 原生组件检查 PASS。与第 1 步改前的记录相比，只有 `config.py` 的绑定哈希和提交号不同（本步改了 `config.py`），状态、关节值、点数、检查结果都一致。
- 合成场景 search_box（候选 0、1、2，7 条车道）：改前代码加第 1 步 worker，与本步代码加新 worker 相比，24 个记录文件逐项一致。
- 定向 pytest **465 passed，1 failed，0 skipped**。失败的仍是那一项原有失败；比第 1 步多出的 30 项是本步新增的测试。

**设置很小的值**：
- fake worker：24 项测试连续 3 次全部通过。慢原生请求（0.15 / 0.3 / 0.6 s）、无回复 worker、并行车道，都在截止时间 + 50 ms 内返回，归类和计数正确。
- 真实 worker、合成场景，截止时间取 0.5 – 30 s 共 16 个值：15 个在 +27 ms 内返回。30 s 那次晚了 **122 ms**：
  7 条车道被截短的 OMPL 求解同时在截止前 0.1 s 结束，各自序列化约 270 kB 的记录（`json.dumps` 持有 GIL），和主线程的归类争用 GIL。
- 另测到 `contact_candidates`（约 1 s 纯 Python）里的 numpy 调用最长占用 GIL 83 ms；截止时间落在这一步时，返回会相应延后。
  这两处都没有为了满足 50 ms 去改候选生成或记录内容；第 4 步的异步证据和第 7 步的复合原生请求会把它们移出截止路径。
- 第一次运行出现过晚 0.965 s：上一次规划的检查池 worker 在下一次规划期间才完成初始化，持有池锁时关闭（5 s）。截止时间路径上已修复。

**量具结果**：规划和视觉都是 `NO_SAMPLES`，因为现场记录已全部删除。调度（第 1 步的 5 次 fake IO）：p50 3.83 s，p95 3.88 s，成功率 5/5。

**测到的其他问题（未修，留给第 4 步）**：
- worker 不响应 SIGTERM，每次关闭要等 5 s 才 SIGKILL。不设截止时间时，`plan_cycle` 在 `PLAN_READY` 之前逐个关闭主 worker 和检查池，
  按示例配置约 5 s × 7 = 35 s。
- worker 冷启动 3.8 s；不设截止时间时，检查池存在上一次 worker 进入下一次检查池的竞争。
- 找到完整计划后的收尾（binding 重哈希约 1.86 s、签发、写记录）不受截止时间中断，耗时记入预算表的 finalize 环节。

**未做或未验证**：现场记录上的量具结果、规划与视觉基线；真实现场场景下的截止时间行为；2.0 s 截止时间下的成功率
（worker 冷启动就要 3.8 s，第 4–8 步之前没有意义）；现场电脑上的耗时；任何实机运动、阀门命令或验收，均为 **NOT_RUN**。

### 2026-11-16：实时化第 3 步，接口冻结

只写文档，不改代码。`docs/native_boundary.md` 给出五个边界的契约：A 规划 worker、B 轨迹准备、C 现场场景构建、D 执行进程、E 连续作业层。
每份契约列出字段与单位、错误码、取消与截止时间语义、线程与重入、Python 保留部分，以及按 AGENTS.md 不得改变的字段和判据；第 F 节把每组字段对应到代码中的文件和函数。

跨语言通道只选一种：现有 worker 管道上的二进制帧，大块数据走共享内存；不用 pybind11（保留进程隔离、按进程并行，且开发服务器上 worker 在 chroot 中运行）。旧 JSONL 协议保留为 PYTHON 实现的通道。
模块开关 `vision_module`、`planning_module`、`scheduling_module` 取 PYTHON | NATIVE，缺省 PYTHON；机制开关（`resident_workers`、`scene_handles`、`async_evidence`、`path_endpoint_reuse`、`binding_hash_cache`、`collision_check_mode`、`sent_path_audit`、`planning_deadline_s`）缺省都保持现行为。

报告见 `docs/evidence/realtime_20261116_boundary/report.json`。本步无代码改动，测试未运行；共享内存传输只写入契约、尚未实现；契约 E 对应第 13 步，代码尚不存在。

### 2026-11-16：实时化第 4 步，低风险五项

按 `docs/native_boundary.md` 契约 A 实现五项机制，各有一个开关，**缺省全部关闭，保持现行为**；示例配置都不打开。报告见 `docs/evidence/realtime_20261116_low_risk/report.json`。

1. `resident_workers`：入口启动后在后台拉起并初始化主 worker 和检查池，任务之间不关闭。每个 worker 在初始化后和每个任务结束后都执行 `sc_task_reset`：清空世界物体、场景句柄、计数器和任务会话，重建 OMPL 管线并重新设置固定随机种子。取消和超时改为按请求编号生效：worker 的读取线程把正在运行请求的 `NativeDeadline` 置为到期，worker 回复后进程继续可用。5 s 内不回复、初始化或重置失败的 worker 退役，不再分配请求，并在后台补充。
2. `scene_handles`：每次观测只对 world 做一次 digest。每个 worker 上传一次（`sc_scene_upload`），之后的请求只带句柄；worker 把保存的 world 放回请求，各项策略看到的内容不变。
3. `async_evidence`：请求仍在发出前同步落盘。回复、分段与发送路径证据、observation 的 npz、`site-scene.json`、`geometry.json`、`complete-plan.json` 由一个按顺序写入的后台线程完成。`plan_cycle` 返回前先 flush（`PLAN_READY` 必须在计划证据落盘之后），execute 前再 flush 一次。任何写入失败都会拒绝 `PLAN_READY` 和执行。
4. `path_endpoint_reuse`：`checkPath` 原本逐边采样并包含两个端点，相邻两边共享的端点会被检查两次。打开后，与前一个已通过的采样点逐位相同的点不再重复检查；被检查的状态集合和每条边的采样规则不变，与空载入口已有的规则相同。只在现场单箱范围生效。
5. `binding_hash_cache`：文件的设备号、inode、大小、mtime_ns、ctime_ns 都没变时，复用上次的内容哈希；有任何变化就完整重算；0.1 s 内刚修改过的文件始终重算（时间戳精度）。计划和执行日志逐文件标注 REUSED / REHASHED。

**验收**：
- 合成可达场景 A、B（同一箱体，两个 q_start），真实 worker，生成完整四段计划。现场记录已删除，用这两个场景代替。
- 开关全开时，候选编号、四段规划器、发送点数、时长、检查状态数、脱离方案、首末关节和每条失败原因，都与全关时逐项一致：A 选中候选 0，B 选中候选 4。
- 同一驻留 planner 连续规划 A 两次，结果逐项一致；先规划 A 再规划 B，与新开 planner 单独规划 B 的结果逐项一致，说明任务间没有残留、随机种子已重置。
- `m710_clearance_test optimized` 和 `reference` 都 PASS。原生组件检查 PASS，与第 1 步相比，只有本步改动的源文件哈希和提交号不同。
- 定向 pytest **501 passed，1 failed，0 skipped**。失败的仍是那一项原有失败；新增 36 项测试。

**三个口径的改前改后**：
- 规划（合成场景，`plan_cycle` 总时长）：A 129.8 s → 116.6 s，B 166.8 s → 136.8 s。
- 调度（fake IO，`binding_hash_cache`）：点击执行到首点发出 3.25–3.88 s → **0.12–0.15 s**；每段从状态进入到控制器受理约 1.9 s → 0.06–0.17 s。
- 视觉：无冻结帧，**NOT_RUN**。

**提交**：五项各一个提交。共享骨架放在最先用到它的那个提交里：开关校验和计划字段在 hash cache 提交；`plan_cycle` 的 worker 生命周期重构在 async evidence 提交；场景上传和句柄展开的原生代码与任务重置在同一代码块里，放在 resident 提交，由 scene handles 提交启用。中间提交只做了 Python 编译检查，没有逐个做原生构建。测试、工具、报告和本节放在第六个提交。

**未做或未验证**：现场记录上的回放和规划 p95；视觉耗时；完整工作台 UI 下的 `resident_workers`（只验证了 `plan_cycle` 和 `TaskManager` 的启动钩子）；实机运动、阀门命令或验收，均为 **NOT_RUN**。

### 2026-11-16：实时化第 5 步，两级碰撞检查

新增开关 `collision_check_mode`，取值 `EXACT` 或 `TWO_LEVEL`，**缺省 `EXACT`，保持现行为**；示例配置不改。`TWO_LEVEL` 只对现场单箱请求生效，其他范围返回 `COLLISION_CHECK_MODE_SCOPE_INVALID`。worker 没有 `two_level_collision` 能力时，planner 在发出任何请求之前就拒绝。报告见 `docs/evidence/realtime_20261116_two_level/report.json`。

1. **代理层**：只用来排除物体对，从不拒绝。包括：
   - 每个物体的包围球：以局部 AABB 中心为球心，取凸体各顶点到球心的最大距离为半径；非凸形状取 AABB 半对角线；再按相对 1e-9 加绝对 1e-9 m 放大。
   - 刚体组：由固定关节连起来的物体，用一个组球。
   - 静态物体的层次包围。
   - 相对位姿不变的物体对，每个场景只判一次。

   代理距离必须大于该对的限值加 1 mm（search 阶段还要加带载余量），才排除这一对。
2. **精确层**：没被代理排除的物体对，按原来的物体对编号顺序，走不变的保守 AABB 检查和精确 `fcl::distance`，限值相同。所以第一个失败的物体对和失败原因与 `EXACT` 完全相同。
3. 机器人凸体几何按进程缓存；碰撞变换没有更新标记时，不再复制 `RobotState`。

**验收**：
- `m710_clearance_test optimized`、`reference` 都 PASS。新增的 `two_level` 模式也 PASS：3 种布局的 4500 个状态（1831 个有效，2669 个无效）上判定逐个相同；300 个分离位姿上，包围球给出的都是保守下界。
- 新工具 `tools/check_collision_equivalence.py` 把第 4 步全关合成计划 A、B 的全部 validate 请求重新发给 worker，共 316 条记录，用 `EXACT` 和 `TWO_LEVEL` 各检查一遍。检查的状态包括：
  - 原有的端点和发送路径探测状态；
  - 每个状态一个 ±0.02 rad 的扰动副本；
  - 每条记录 200 个均匀随机状态。

  共 520,340 次检查：**反例（`TWO_LEVEL` 通过而 `EXACT` 失败）0，多拒 0，首个失败差异 0**。
- 合成场景 A、B 用 `TWO_LEVEL` 重新规划，候选、四段规划器、点数、时长、检查状态数、首末关节和每条失败原因都与第 4 步的 `EXACT` 结果逐项一致：A 选中候选 0，B 选中候选 4。
- 原生组件检查 PASS。与第 1 步相比，只多了新的证据计数（`collision_check_mode`、代理与精确计数），以及源文件哈希和提交号不同。
- 定向 pytest **510 passed，1 failed，0 skipped**。失败的仍是原有那一项；新增 9 项测试。

**耗时（发送路径 output 阶段，单状态中位数，`EXACT` → `TWO_LEVEL`）**：

| 阶段 | 中位数 |
|---|---|
| 接近 | 1.90 → 0.55 ms |
| 接触 | 1.57 → **0.46 ms** |
| 脱离 | 1.59 → **0.49 ms** |
| 返回 | 1.62 → 0.49 ms |

- 接触和脱离 ≤ 0.5 ms 的目标达到。
- 精确 FCL 只占物体对检查的约 1e-5 到 2e-4；代理层排除约 99.7% 到 99.9% 的物体对。
- 需要至少一次精确计算的状态比例因阶段而异：接触 output 为 1.0，返回 output 为 0.19。
- 合成场景规划总时长：A 129.8 s → 66.6 s，B 166.8 s → 81.0 s。各只跑了一次，不是 p95。
- 调度未改动；视觉没有冻结帧，**NOT_RUN**。

**未做或未验证**：
- 现场记录上的等价检查和规划 p95：现场记录已删除，改用合成场景的记录和随机状态。
- 视觉耗时。
- 任何示例配置都没有打开 `TWO_LEVEL`。
- 实机运动、阀门命令或验收，均为 **NOT_RUN**。

### 2026-11-16：实时化第 6 步，发送路径按距离自适应审计

新增开关 `sent_path_audit`，取值 `SAMPLED` 或 `ADAPTIVE`，**缺省 `SAMPLED`，保持现行为**；示例配置不改。推导和适用范围见 `docs/sent_path_adaptive_audit.md`，报告见 `docs/evidence/realtime_20261116_adaptive_audit/report.json`。

**做法**：ADAPTIVE 走与 SAMPLED **完全相同的采样点序列**。
- 每个精确检查通过的采样点作为锚点，计算一组约束：
  - 每对运动刚体组一个；
  - 每个运动组对全部静止物体一个；
  - 每个连杆包围盒和载荷角点对现场工作范围一个。
- 余量取 `距离下界 − 物体对限值`，截断在 0.05 m。距离下界取包围球距离、保守 AABB 距离、本点精确 FCL 距离三者中的最大值。系数是各关节到该组最远点的力臂上界。
- 之后的采样点，只有当所有约束在该点都满足 `余量 − Σ系数·|Δq| ≥ 1 µm` 时才跳过；其余采样点一律做精确检查。

所以凡是 SAMPLED 会拒绝的采样点，ADAPTIVE 不可能跳过，判定与首个失败都和 SAMPLED 相同。

适用范围按条件判断，不按阶段名：没有接触许可、也没有支撑物的段才用 ADAPTIVE。接触段和带支撑段仍用 SAMPLED，worker 对这类请求返回 `SENT_PATH_AUDIT_SCOPE_INVALID`。合成场景中箱体下方没有支撑物，所以脱离段也符合条件。

每段证据记录方法、采样点数、精确检查数、跳过数和最小距离下界。`continuous_swept_proof` 按实际保证如实填写：通过时为 `BOUNDED_DISPLACEMENT_1_4_MM`，SAMPLED 与 ADAPTIVE 相同；拒绝时为 null。

**验收**：
- `m710_clearance_test adaptive` PASS：
  - 12000 个物体位移都不超过力臂上界；
  - 10342 个被证明可跳过的采样点全部通过精确检查；
  - 600 条随机路径，判定和首个失败逐项相同，检查数从 4,018,259 降到 29,641；
  - 擦碰和穿入的柱子，两种方法在同一采样点拒绝。
- `optimized`、`reference`、`two_level` 仍 PASS。
- 保存记录逐段复核：用 `tools/check_adaptive_audit.py` 把第 4 步合成计划 A、B 中所有符合条件的发送路径请求，各用 SAMPLED 和 ADAPTIVE 发一次。变体包括原样、加入带种子的随机障碍、宽松和收紧的工作范围。
  - **EXACT**：228 条全部一致；116 条 ADAPTIVE 通过，用 SAMPLED 复核也全部通过。
  - **TWO_LEVEL**：152 条全部一致。
- 人为构造的障碍：沿工具轴二分到间隙阈值。
  - 再近 0.5 mm（擦碰，杯唇对障碍 2.398 mm < 2.4 mm）和再近 12 mm（穿入），两种方法都在同一采样点拒绝；
  - 再远 2 mm 时两种方法都通过。
- 合成场景重新规划，候选、四段规划器、点数、时长、检查状态数、首末关节和失败原因都与 SAMPLED 逐项一致（A 选中候选 0，B 选中候选 4）：
  - ADAPTIVE + EXACT：A 129.8 s → 108.5 s，B 166.8 s → 105.0 s；
  - ADAPTIVE + TWO_LEVEL：A 62.5 s，B 65.7 s。
- 原生组件检查 PASS。与第 1 步相比，只有新增证据计数、源文件哈希和提交号不同。
- 定向 pytest **526 passed，1 failed，0 skipped**。失败的仍是原有那一项。

**检查次数与耗时（EXACT，原样记录，SAMPLED → ADAPTIVE）**：

| 阶段 | 精确检查数 | 检查耗时 | 请求总时长 |
|---|---|---|---|
| 接近（14 条） | 91,236 → 131 | 132.5 s → 0.25 s | 141.0 s → 6.2 s |
| 脱离（14 条） | 131,082 → 89 | 188.8 s → 0.17 s | 198.3 s → 6.3 s |
| 返回（10 条） | 59,445 → 49 | 85.1 s → 0.09 s | 90.8 s → 4.3 s |

剩下的请求时长主要是每个 validate 请求重新导入场景、构建碰撞工作区的固定开销，每个请求约 0.3–0.4 s。

**量具（规划口径，合成场景）**：
- 全部机制打开（第 4 步五项、TWO_LEVEL、ADAPTIVE），4 次 `plan_cycle`：p50 76.7 s，p95 105.2 s，**离 2.0 s 还差约 103 s**。
- 差在以下环节（p95）：
  - 终态预检 40.9 s：每次规划约 2500 次原生往返，主要是多种子 IK；
  - 候选规划 21.6 s：其中 Python `prepare` 每次约 0.5 s，累计 38–55 s 车道时间；
  - 发送路径检查 10.6 s：主要是每个请求的固定开销；
  - 原位检查与候选生成 1.6 s，收尾 1.4 s。
- 驻留 planner 背靠背规划第二个任务时，要等上一个任务的 worker 重置，多花 25–28 s。现场两次任务之间有执行时间，通常能覆盖。
- 视觉和调度未测（本步未改动）。

**未做或未验证**：
- 现场记录上的复核与规划 p95：现场记录已删除，改用合成记录、随机障碍和构造障碍。
- 任何示例配置都没有打开 ADAPTIVE。
- 在截止时间下，ADAPTIVE 可能在 SAMPLED 会超时的地方完成。这属于预算差异，不是几何判定差异。
- 实机运动、阀门命令或验收，均为 **NOT_RUN**。

### 2026-11-17：实时化第 7 步，复合请求、二进制数据面、prepare 下沉

新增开关 `planning_module`，取值 `PYTHON` 或 `NATIVE`，**缺省 `PYTHON`，旧协议和旧流程不变**；示例配置不改。worker 没有声明 `composite_requests`、`native_prepare`、`attempt_journal` 能力时，NATIVE 在发出任何请求之前就被拒绝。契约见 `docs/native_boundary.md`，报告见 `docs/evidence/realtime_20261116_native_planning/report.json`。

**做法**：
1. **prepare 下沉**：`native_prepare.h` 在 worker 中实现五次插值、位置 / 速度 / 加速度极值检查、5 ms 发送网格和检查路径，按 scipy / numpy 的运算顺序逐步计算。另有单独的 `sc_prepare` 操作。`SEND_SLOWDOWN_STEPS` 的逐级放慢规则不变。
2. **复合请求**（只在 `PHYSICAL_SINGLE_CARTON` 范围；不复用仿真链路的 `eco65_transition` 和 `process_policy` 契约）：
   - `sc_endpoint_screen`：一个目标的全部候选一次完成。内容包括带载起点校验、多种子 IK（本任务解及 J6 四分之一转变体，加 64 个固定种子）、最多 3 个分支的接近 / 接触 / 脱离终态校验，以及工具或载荷被挡、目标级被挡的判定。
   - `sc_plan_candidate`：每个候选分两段。
     - `CONTACT`：接近（终态预检已给出接近位形时跳过），接触直线及 0.5 / 0.25 / 0.1 降速重试。
     - `DETACH_AND_VERIFY`：三种脱离方案依次尝试（含降速重试和目标被挡判定）、接近、带载返回（先直连再 OMPL）、prepare、未检查段按路径长短依次做发送路径检查，被拒时换下一种脱离方案。
   - 两段之间的密封、附着、承接和脱离目标由 Python 计算。
3. **结论来源**：worker 记录每个子请求和结果；Python 用回放客户端运行**原样不变**的 `screen_candidate`、`plan_candidate`。
   - Python 发出的每个请求都必须与记录一致，否则报 `NATIVE_FLOW_DIVERGED`，不回退。
   - TargetBlocked 判定、CLEAR 候选优先、"按优先级第一个规划和检查都通过的候选" 都由原代码给出。
4. **并行**：每个 worker 一条车道，候选按固定轮转分配，按优先级收结果，首个通过即停止其余车道。
5. **数据面**：NATIVE 客户端在 init 确认 `binary_protocol=2` 后改用二进制帧，轨迹和路径以 float64 块传输，不再以 JSON 传递。
   - 取消帧为 kind 4。
   - `Authority` 在签发和核对两端用同一函数，对规范二进制形式计算 SHA-256。
   - 共享内存未实现。
6. **证据**：复合请求在发出前落盘。worker 把每个子请求（IK、Pilz、OMPL、校验）的开始和结束追加写入自己的日志 `$M710_WORKER_JOURNAL_DIR/m710_worker_journal_<pid>.jsonl`，超时或崩溃后仍可查。

**验收**：
- 合成场景 A、B，新旧两条流程的候选、四段规划器、发送点数、时长、检查状态数、脱离方案、首末关节和每条失败原因，在 1e-12 内逐项一致（A 选中候选 0，B 选中候选 4）。两种配置都验证了：
  - 缺省（EXACT + SAMPLED）；
  - TWO_LEVEL + ADAPTIVE。
- prepare 逐点比较：60 个原生规划结果，每个都在 5 级放慢和两种压缩时间轴下比较，另加构造的错误输入，共 424 例。
  - 越限拒绝 292 例，错误串全部一致。
  - 准备成功的 132 例，点数、细分数、检查状态数全部相同。
  - **q 与检查路径最大相差 3.7e-14**，满足 1e-12。
  - **v 最大相差 5.4e-12，a 最大相差 8.4e-10，未达到 1e-12**。原因：scipy 在数组上计算 `dx**s`，这台 AVX-512 服务器上 numpy 的 SIMD `pow` 与 libm 约 27% 的值相差 1 ulp（已实测），Python 自身的系数因此随 CPU 变化；幂基导数求值中的相消把这 1 ulp 放大到 v、a。Python 的 prepare 没有改动。
- 二进制帧与 JSON 行：同一条 1094 状态的发送路径请求，两种格式的回复除计时字段外完全相同。驻留 worker 的二进制取消帧在 0.25 s 内以 `cancelled_by_request` 返回，worker 之后仍可用。
- `tools/check_output_check_deferral_scope.py` PASS。
- `m710_clearance_test` 的 optimized、reference、two_level、adaptive 都 PASS；原生组件检查 PASS。
- 定向 pytest **540 passed，1 failed，0 skipped**。失败的仍是原有那一项；新增 14 项测试。

**往返次数与传输字节（合成场景，每次 `plan_cycle`）**：

| 配置 | 场景 | 往返次数 | 发送字节 | 接收字节 | 时长 |
|---|---|---|---|---|---|
| 缺省 | A | 2535 → 23 | 136.5 MB → 94.0 MB | 2.7 MB → 30.2 MB | 126.0 s → 238.0 s |
| 缺省 | B | 2595 → 31 | 158.7 MB → 100.6 MB | 3.2 MB → 42.1 MB | 150.7 s → 386.2 s |
| TWO_LEVEL + ADAPTIVE | A | 2530 → 23 | 135.2 MB → 94.0 MB | 2.5 MB → 76.7 MB | 51.8 s → 47.6 s |
| TWO_LEVEL + ADAPTIVE | B | 2601 → 33 | 160.4 MB → 102.2 MB | 3.7 MB → 109.4 MB | 75.5 s → 66.1 s |

接收字节变多，是因为复合请求的回复里带了每个子请求的完整结果（含规划点），供 Python 回放。

**三个口径**：
- **规划**：
  - TWO_LEVEL + ADAPTIVE 下 NATIVE 比 PYTHON 快 8–12%。
  - **缺省配置下 NATIVE 反而慢约一倍**。原因是发送路径检查：PYTHON 把每段分给 6 个检查 worker 并行；NATIVE 在每条车道的单个 worker 内依次做全部分块，而 7 条车道同时运行，抢占 CPU。排名 1 的候选，脱离段复合请求 165.5 s，其中约 90% 是发送路径检查。开启 ADAPTIVE 后检查只需毫秒级，这一差距消失。
  - 终态预检复合请求：45.5 s（缺省）、14.7 s（TWO_LEVEL）。其中 2305 次 IK 只占约 1 s，其余是 132 次逐状态校验，每次都重建场景和碰撞工作区。
  - 离 2.0 s 仍远。
- 调度：除包摘要在 NATIVE 下改为规范二进制外未改动。
- 视觉：**NOT_RUN**。

**提交**：三个提交，分别是 prepare 下沉、二进制数据面、复合请求与 `planning_module`；测试、工具、报告和本节放在最后一个提交中。中间提交只做了 Python 编译检查，原生构建与全部检查在最终状态上进行。

**未做或未验证**：
- 现场记录上的等价检查：现场记录已删除，改用合成场景的记录。
- v、a 的 1e-12：未达到，原因见上。
- 共享内存。
- 单车道时，NATIVE 把接近和返回放在同一个 worker 上依次规划，PYTHON 顺序流程用两个 worker；若需要 OMPL，结果可能不同。
- 缺省配置下 NATIVE 的车道内发送路径检查未并行。
- 任何示例配置都没有打开 NATIVE。
- 实机运动、阀门命令或验收，均为 **NOT_RUN**。

## 2026-11-17：第 1—7 步审查 A–F 修复

推送前发现并合入并行提交 `6477f32c19bd2bf8aac91ba88fc5ea1522a5f67c`。其事故执行锁、40 mm 工具—机器人间隙和腕部限制完整保留；这些策略来自该提交，不是 A–F 修复对原 2.4 mm 判据的改写。报告分别保存合并前与合并后验证，历史数字不直接冒充最终合并版本验收。

从目标分支实际 HEAD `abe36ae01abdeb9010f4012eaa76689380a437c8` 开始，在独立 worktree 实施；没有覆盖原工作区的未提交内容。机器可读证据见 [修复报告](evidence/realtime_20261117_review_fixes/report.json)。本轮没有连接机器人、相机或串口，实机验收统一 `NOT_RUN`。

A：execute 在本次复验 NPZ、绑定和任务记录提交后，再对观测、规划及 journal 做可取消的写入屏障；写失败、线程失效或超时拒绝启动。运行中记录失效继续使用既有停止和持箱语义。回归使用真实 execute/save_observation/EvidenceWriter，注入磁盘错误。

B：原生读取端按 JSON 结构识别取消，保留二进制取消；回调贯穿 NATIVE 模板、场景上传及复合请求。错误、重复、迟到 ID 不产生污染后续请求的回复。客户端及失败记录区分调用结果失效、取消发出、worker 确认结束；无确认仍退役。实际新旧 native worker 对照见报告。

C：GC 回调只向有界队列追加，take 时归并；不等待 aggregate 的锁，不关闭 GC。计时聚合键和 GC 事件都有上限；后台计时写失败可从返回线程的 error 观察。

D：一个绝对 deadline 覆盖整个 prepare_plan。每个任务拥有独立可变状态、代次、临时计划和暂存许可；必要写入与 Cycle.ready 完成且预算、session、代次仍有效才提交。旧任务不能撤销新任务许可、发布迟到计划或交还未确认可用的 worker。清理可后台继续，状态在 last_task 和 planning-task-lifecycle.json；清理时间不伪装成调用者已等待的时间。假阻塞场景按 deadline + 50 ms 检验，真实原生试验逐次保留超时量；不宣称硬实时。

E：deadline 回放正确传递候选筛选。规划成功口径为 prepare_plan 入口至 PLAN_READY，失败保留入口至返回；局部回放明确为部分口径，不用于判定完整入口达标。嵌套/并行时间按区间并集统计，10 秒区间中的 2 秒收尾不重复加。调度拆出首点与四个交接点超额等待，保留原到位/压力时标并避免重复扣减；缺字段不补造。失败、取消、超时和无样本均保留。

F：补齐原生 prepare 的限值检查；内部 START/END 日志打开、写入和 flush 失败拒绝成功；完整检查路径用既有规范二进制 SHA-256 绑定。ADAPTIVE 字段明确只报告动态约束精确锚点，整段最小距离为 NOT_COMPUTED；实际碰撞判据不变。

本轮保留的限制：已有 `test_exact_prior_face_keeps_a_bounded_envelope_that_covers_the_prior` 在原始 HEAD 与修改后均失败，未更改几何断言或包络；原生 prepare 的加速度等价性仍有超过 `1e-12` 的样本。fake IO 调度运行的失败和不完整样本也保留，不能当作现场验收。完整数据和逐项测试状态以报告为准。这次修复不表示前七步全部验收完成；真实记录等价、单车道 OMPL 等价、完整二进制轨迹布局、代理资产交付、共享内存和未达标数值精度仍是待办。

合并后定向 pytest：611 通过、1 项上述既有几何失败；四种 clearance、实际取消协议、单段 native 组件和范围隔离检查均通过。另一次 lifecycle 补测为 18 通过、1 项 finalize 时限失败：100 ms 预算在约 184.5 ms 返回，超过 150 ms 门槛；该用例单独复核通过，原失败仍保留，deadline 时限标为未稳定达标。该次与编译/其他定向测试并行，不能据此断言具体根因或扩大预算。

下一轮碰撞工作区复用仅拟定范围，本轮未实施：

- 在现有 worker 的 Clearance/ ClearanceWorkspace 构造边界增加构建计数和完整上下文身份，先测每个任务的构建次数 N 与不同身份数 K；每个 worker 保有独立可变状态，不跨进程共享 FCL 对象。
- 身份至少包含模型/工具和碰撞资产哈希、场景版本及完整几何、目标身份及包络、附着变换、阶段接触权限、物体对规则/间隙、工作范围、碰撞模式和相关配置版本。只按 world handle 命中不合法。
- 任一上述字段变化、场景重传、task reset、worker 重启或撤销必须失效；FK 与各查询计数、deadline、取消状态不能从旧请求继承。先考虑同任务同完整上下文复用，再单独论证跨任务只读几何复用。
- 对照无复用基线，逐请求比较判定、失败对/阶段、发送路径、候选选择、原始间隙及许可绑定；覆盖模型、场景、附着、接触权限、包络和工作范围逐项变更，以及取消/reset/并行车道。继续运行四种 clearance 回归和范围隔离检查。
- 预期把重复构建从 N 减到 K，减少 N−K 次。审查中的 132 次校验是历史例子，不是本轮实测：若它们确属同一完整身份，理论上可由 132 次减到 1 次；若身份不同则只能减到实际 K。先用修正后的量具测量，不能预先宣称 131 次或固定加速比已经实现。
## 2026-11-14 现场事故：接近段吸具撞击 J6，TCP 连接件断裂

任务 `d99b1a8f5d71445395c158b3c353ca42`：接近段（约 32 s）第 15 s 左右吸具撞到 J6 附近，TCP 连接件断裂；随后接触段完成，吸附压力超时停止。
发送点与规划点逐点一致，控制器全程无报错。用同一原生检查复查实际执行的 350 个姿态，**在模型中全部合格**：
小臂 `link_3` 与吸具在 9～26 s 内仅 13～28 mm（2.4 mm 要求），最近的是光电传感器 `part_027`（E3Z-LS81，2 m 线缆）及其支架；
**传感器线缆、出线口和接头 `part_037` 上的真空气管不在 CAD 中**。该接近段手腕翻转：J5 从 +87° 经 0° 到 −58°，J4 转 86°，
起因是 `e2d31a2` 的多起点逆解选了关节空间最近、但在手腕另一侧的解，且未加分支约束。画面复核和起点核对的关闭与本次无关（起点差 0.008°）。
分析记录：`outputs/incident-20261114-d99b1a8f/`，报告 `docs/evidence/eco65_real_site_20261112/incident_20261114_report.json`。

按用户要求做了三项修复（2026-11-17）：

1. **执行硬锁** `execution_lock`：现场配置 `locked=true` 并记录依据。“执行单箱”在任何取景前拒绝（`EXECUTION_LOCKED_BY_USER`，写入事件），
   执行准备显示锁定原因；锁定状态写入计划和**每段**轨迹包，运动引擎对带锁标记的包一律拒绝（格式不对也拒绝）。规划、预览照常，
   停止通道、停止按钮不受影响。解锁只能显式改配置为 `locked=false` 并重启。
2. **吸具对机械臂间隙 40 mm** `tool_robot_clearance`：原生检查新增仅限实机单箱范围的部件对间隙，吸具零件与非吸具机械臂连杆之间要求 40 mm。
   豁免：`link_6`（吸具固定安装面），以及与 J6 同轴、距离恒定的转接件 `part_041_region_1/2` 对 `link_5`（28.9 / 36.9 mm）。
   其余吸具零件对腕部在 J5、J6 全范围扫描中均 >40 mm（最小 `part_039`–`link_4` 44.5 mm）。原生规划程序已重编译安装，旧二进制备份在 `outputs/setup/worker-backup-20261113/`。
3. **手腕分支限制** `wrist_branch_limits`：相对冻结的 q_start，J5 不得变号、|J5| ≥ 10°（不进入奇异带），J4 转动 ≤ 90°，J6 转动 ≤ 180°。
   逆解阶段直接剔除违规分支；每段**全部发送状态**检查一次，签发前再对四段整体审计一次。

验证：事故实际执行的姿态在新规则下 326 个中 205 个被拒（首个在 8.3 s，小臂对吸具 39.3 mm），翻腕检查也拒绝；
用事故记录离线重规划，得到不翻腕的完整计划（候选 11，J5 87→58°，四段发送路径检查 PASS，约 476 s）。原生 optimized/reference 检查 PASS，定向回归 **463 passed**。
**执行仍锁定**：需先补全传感器线缆、气管、接头等实物几何，修复并核对连接件，再显式解锁，首次以慢速空载、有人守急停验证。


### 2026-11-17：按第 0–7 步审查记录进行现场机核验

已在隔离 worktree 重建 `abe36ae` 和基线 `0783e86`，保留主工程事故执行锁和相关修改。四种原生模式与组件检查 PASS；定向集首次 538 通过、3 项因隔离检出中的 LFS 指针失败，补齐本机资源后均复测通过，R15 在本机通过。新增两个采集/工具回归通过。

两条真实历史记录完成新旧默认流程对比：一条 32 项拒绝原因一致，另一条完整四段通过、选中候选 18、胜出原生 q/v/a/t 数组完全一致。真实轨迹 prepare 193 例在 `1e-12` 内一致，多障碍现场终态两级碰撞 1616 次无反例，接近段自适应审计 6 请求判定一致。全部关闭 PYTHON 与全部开启 NATIVE 的两组合成场景对比及连续任务历史检查通过；实际现场全部开关组合仍未验证。

新增 `tools/collect_realtime_field_records.py` 仅允许观测与规划，独立拒绝运动提交和真空序列，固定禁用执行按钮。新 20 条箱位/遮挡采集仍等待原设备会话正常退出及保存 GPU SSH 地址恢复。9 条历史数据已本地打包，服务器连接拒绝，尚未传输；没有用回放冒充新采集。未修订 2 s 目标或放宽容差、碰撞及监控规则。

详见 [本轮复核与采集记录](realtime_review_followup_2026-11-17.md) 和 `docs/evidence/realtime_review_20261117/report.json`。物理抓放、真实执行时延及新现场 p95 验收均 NOT_RUN。第 8 步检查点尚未通过。

## 2026-11-17 最新 HEAD 现场采集前检查

基于 `2bd36a9` 重新编译安装现场主目录 worker，optimized/reference/two_level/adaptive 全部 PASS，原生单段组件 PASS（491 个发送点；不是完整物理周期）。定向 pytest 568 通过、0 失败，采集保护测试另有 2 项通过。专用采集入口修复父类处理 close_done 销毁窗口后仍刷新执行按钮的问题，无设备 UI 冒烟通过。报告：`docs/evidence/realtime_20261117_field_preflight/report.json`。

当前普通工作台三类设备显示数据有效；须正常关闭其窗口释放设备，再从当前主目录启动下列入口。该入口启用计时，拒绝运动提交、任务执行及真空阀门命令，所有实验开关保持缺省关闭：

```bash
.venv/bin/python tools/collect_realtime_field_records.py
```

至少 20 个不同真实箱位/遮挡案例，每次只进行准备观测和规划，保留失败记录。输出：`outputs/realtime-field-20261117/<task_id>/`。采集结束正常关闭计时窗口。此检查时新采集数仍为 0，等待旧工作台关闭及操作者摆箱；没有物理抓放，验收为 NOT_RUN。旧隔离 worktree 和历史记录保留，不以旧固定审查版本替换当前 HEAD。

## 2026-11-17 两个现场箱位采集完成（用户本轮缩减样本数）

用户在确认“2号已摆好”时明确要求本轮只采两条，覆盖先前不少于 20 条的本轮采集数量。专用采集入口基于 `3bc95a1`，三类设备取得新有效数据后逐次准备观测和规划，未提交运动或阀门动作。采集完成已正常退出计时窗口，未自动打开普通执行入口。

| 箱位 | 任务 ID | 准备观测至 TARGET_READY | 规划入口至失败返回 | 结果 |
|---|---|---|---|---|
| 1 | `313f32ad66a240798df17905025edc89` | 21.014 s | 119.270 s | 13 终态阻挡、10 INTERPOLATION_LIMIT、9 搜索预算耗尽 |
| 2 | `6966ce4b0141495993727b6d72815637` | 19.848 s | 118.801 s | 11 终态阻挡、9 INTERPOLATION_LIMIT、12 搜索预算耗尽 |

两条均为真实 640×480@30fps RGB-D，恢复 1 个箱体；现场碰撞物体分别 39 / 37，仿真设备导入数均为 0。恢复中心相差约 6.63 cm。每条原 RGB-D、分割、几何、现场场景及两阶段计时完整保留在 `outputs/realtime-field-20261117/`；另一个仅准备观测的目录 `fba38e2500aa45d48144df3b5c2c25f4` 保留但不额外计作不同箱位。

两条均无完整可执行计划；119 秒左右是失败返回时间，不是 PLAN_READY 时延。21 个候选搜索预算耗尽不证明物理无解。两个样本不能确认有代表性的 p95，不修订预算或放宽限值。新输入的旧版/新版完整回放及 native 等价性检查仍待运行，物理抓放与部分遮挡实箱抓放验收均 NOT_RUN。摘要及输入 SHA-256：`docs/evidence/realtime_20261117_two_field_cases/report.json`。

## 2026-11-17 复审 R2-01：最终证据 barrier 后的启动边界

真实 EvidenceWriter/NPZ 阻塞期间使观测、会话或许可失效，旧代码 3 项失败；最终 barrier 后重新验证取消、观测代次及全部许可，并用后台观测锁排序代次更新与首次启动。许可仍在 submit 原子领取；停止信号在等待锁前发出。定向集最终 573 passed；首轮 2 个缺少新锁的 fake fixture 失败保留，已补齐初始化。optimized/reference 和原生组件均 PASS。见 `docs/evidence/realtime_20261117_review2/r2-01.json`。实机、2 s p95 与物理验收 NOT_RUN；执行锁与保护配置未改。

## 2026-11-17 两次失败规划的离线可视化

`tools/visualize_field_planning_failures.py` 从原记录导出两张概览图和离线自包含三维页面，不连接设备、不重新规划。页面保留每次全部 32 个候选、39/37 个原现场物体及目标、715 个碰撞实体和 12 杯，可切换实测起点、保存的终态和局部原生输出采样。带载输出按原请求的 flange-to-carton 附着矩阵显示完整包络，不将目标重复加入环境。两条记录分别有 40/36 份含点列的原生输出记录，可能包含同一路径的别名或重试，不称为独立完整通过路径。

静态图各选择一个真实终态阻挡例，并列出全部候选分类。箱位1所示为吸盘唇与支撑障碍相交/接触；原生负距离状态码不当作穿入深度。箱位2所示间隙 2.20 mm，小于要求 2.40 mm。这些位置不代表其他候选也在同处失败。原生局部轨迹未经整条发送路径审计，不能执行；搜索预算耗尽不证明物理不可行。

```bash
.venv/bin/python tools/visualize_field_planning_failures.py \
  outputs/realtime-field-20261117/313f32ad66a240798df17905025edc89 \
  outputs/realtime-field-20261117/6966ce4b0141495993727b6d72815637 \
  --output outputs/field-failures-20261117
xdg-open outputs/field-failures-20261117/index.html
```

Edge 软件渲染浏览器定向检查通过：两箱位、64 个候选及保存采样切换、附着矩阵、715 碰撞实体、12 杯；Python/browser FK 最大矩阵误差 1.11e-16。概览中文及布局已逐图检查，源记录 SHA-256 前后保持一致。此步骤未改规划或设备控制代码，未重跑规划/碰撞验收或实机动作。报告：`docs/evidence/realtime_20261117_failure_visualization/report.json`。生成的原始照片、CAD 页面和 PNG 仅保留 outputs，不提交 Git。

## 2026-11-17 复审 R2-02：复合原生腕部判据与取消传播

复合请求绑定当前腕部策略与冻结 q_start；C++ 在 IK 排序后过滤，并在 prepare 后、下一请求前执行同一 J5/J4/J6 判据。实际 C++ 复合输出驱动实际 Python 回放：修复前 14 failed/4 passed，修复后 18 passed，覆盖全部解拒绝、部分保留、接触解拒绝、四段路径中间越界及正常链路；拒绝路径也检查未消费调用，禁止吞掉分歧。CONTACT/DETACH_AND_VERIFY 的 scene handle 全部传取消回调，相关 21 项通过。必需定向集 591 passed，重编译 worker 后 optimized/reference 与原生组件 PASS。见 `docs/evidence/realtime_20261117_review2/r2-02.json`。几何响应为 fake，实机与完整现场等价 NOT_RUN；默认模块/开关、限值及执行锁未改。

## 2026-11-17 复审 R2-03：提交 I/O 与调用线程预算

提交 rename、失败撤回和记录互斥等待转入任务后台；调用线程的任务锁/许可锁等待使用同一绝对截止时间，只发布已写入记录且仍有效的任务。复现前 4 项失败，100 ms 预算与原 +50 ms 阈值保留；修复后新提交/锁/胜出计数和既有生命周期等联合 63 项通过，必需定向集 609 passed、碰撞双模式及原生组件 PASS。首次定向组的错误标签兼容性失败保留并恢复 BEFORE_DISPATCH。已有胜出候选的收尾超时记 SEARCH_SUCCEEDED_FINALIZATION_BUDGET_EXHAUSTED，胜出候选计入已搜索；迟到结果不能覆盖新许可。调用返回、请求结束、清理结束分别记录。另将观测代次递增本身置于同一锁，防止两个设备失效丢一次递增。见 `docs/evidence/realtime_20261117_review2/r2-03.json`；这是 fake IO 应用预算检查，不是操作系统硬实时保证，物理验收 NOT_RUN。

## 2026-11-17 复审 R2-04：关闭与预热/补池的资源归属

关闭在任务锁下更新 closed/代次；预热和 pool 创建结果发布前再次核对，拒收资源在锁外关闭。补池、初始启动和重复 close 均覆盖，清理异常可查询，wait_closed 供后台验证清理结束。5 个修复前失败均重现；resident 相关 41 项通过，扩充关闭/清理集 7 项通过；共同必需集 609 passed、optimized/reference/原生组件 PASS。见 `docs/evidence/realtime_20261117_review2/r2-04.json`。默认驻留开关未改，物理 NOT_RUN。

## 2026-11-17 复审 R2-05：GC 溢出统计不参与时间戳比较

8193 次 gc_pause 后带 since 的 write_later 原会同步 TypeError；溢出计数现作为本次 drain 的无时间戳 aggregate 单独追加，仍保持 8192 上限和原 GC 行为。overflow/重入/写失败可见性 3 项通过，共同必需集 609 passed，碰撞双模式及原生组件 PASS。见 `docs/evidence/realtime_20261117_review2/r2-05.json`；这是计时器正确性验证，物理 NOT_RUN。

## 2026-11-17 复审 R2-06：全样本口径与采集目录

完整/部分/缺失、无计时、成功/失败/取消/超时均按全部输入统计；部分或缺失计时不能给出全组达标。成功完整样本 p95 单列，失败返回耗时保留但不叫 PLAN_READY 时延；成功率基线仍需另行比较。原有及新增统计检查 13 项通过，新增发现目录和成功子集用例也纳入共同 609 项必需集，碰撞双模式及原生组件 PASS。见 `docs/evidence/realtime_20261117_review2/r2-06.json`。

保存现场完整入口计时（只读，不回放、不连接设备）：

```bash
.venv/bin/python tools/bench_planning_latency.py --timing outputs/realtime-field-20261117 --output outputs/review2-field-timing
```

另行离线部分回放：`--records TASK_DIR` 或 `--discover-root outputs/realtime-field-20261117`。该根目录包含仅观测任务时，观测数与规划数分别报告，不能追加为新的完整箱位案例。默认优化开关、2 s 目标及原验收阈值未改，物理 NOT_RUN。

### 2026-11-17 R2-03 离线回放计数补充

最终复核发现回放入口还有一处独立的 DONE 赋值，现同步记录 accepted 与 SEARCH_SUCCEEDED；真实回放入口的 fake 回归断言胜出候选已搜索且 unsearched=0。相关 10 项通过，原生产规划修复保持不变。后续固定提交统一验证结果见本轮总报告；物理 NOT_RUN。

## 2026-11-17 复审 R2 最终代码与独立验证

固定代码 `48043b4e84a6c2e4f52b850590e2ccabbee29670`：本地完整定向集 656 passed；GPU 使用已有依赖环境的最终完整组 655 passed、1 个既有 prior 几何失败，无跳过/环境错误。本地与 GPU 的 optimized/reference/two_level/adaptive、实际 C++ limits/journal/path 契约、单箱原生组件均 PASS。GPU 首轮 167.733 ms 返回超过原 100 ms + 50 ms 门槛，虽最终组通过仍保留 NOT_STABLY_PASSED。

两份真实保存帧各 32 候选的终态预检 PYTHON/NATIVE 一致，2413/2379 次回放调用均 unused=0；这是终态预检，没有完整四段规划或许可。本地 27 条保存轨迹的 193 个 prepare 案例在原 1e-12 门槛下通过；GPU 同一输入仅 160/193 一致，33 个数值不合格，最大加速度差 1.83836e-8；旧服务器样例的 9.31583e-12 失败亦重现。两端输入/构建/环境及失败分别保留，未放宽阈值。

R2-01～R2-06 与三个集成补充项已实现；执行锁、40 mm 间隙、腕部限制及默认模块/优化开关未改。本轮未连接现场设备、未采集、未运动或写阀。steps_1_to_7_accepted=false、完整调度 NO_COMPLETE_SAMPLES、新 20 输入未完成、2 s 完整规划目标未证明、物理 NOT_RUN，跨请求工作区复用未开始。详见 [复审修复总报告](realtime_review2_fixes_2026-11-17.md) 与 [结构化证据](evidence/realtime_20261117_review2/report.json)。

## 2026-11-18 两个现场箱位的姿态与高度诊断

用户提出接近和脱垛时软偏好“大臂向上接近竖直、小臂接近水平”，不使用固定关节角或必须满足的姿态命令。本次先核对原生 IK 保存记录，加入只读诊断工具 `tools/diagnose_field_postures.py`；没有修改生产规划的候选/分支顺序，也没有上线新的偏好代价。当前仍按离冻结 q_start 最近的分支排序、过滤腕部限制，至多检查三个分支。姿态软偏好应以实际连杆方向衡量，同时考虑连续性；它不能使违反现行腕部限制、碰撞或完整带载路径检查的解成为可执行方案。

两条记录都只有一个用于吸取的近似竖直观测面，中心高度分别为 base_link 下 405.95 / 405.70 mm，接近 TCP 高度范围均约 359.5～450.0 mm。没有顶吸候选，不能把失败归因为“顶吸太高”。相同接近 TCP 位置和方向已有更接近偏好的逆解，因此“正吸高度太低导致没有这种逆解”也不成立。这里仅证实逆解存在，不证明路径可行；TCP 高度也不能直接当作肘或腕的高度。

下表是三维查看器默认显示的候选 3，前两种分支为完全相同的 TCP 目标（z 约 382.4 mm）。角度来自 URDF 关节原点向量：大臂为 link_2→link_3 与 base +Z 的夹角，小臂为 link_3→link_4 与 base XY 平面的夹角；这是方向诊断，不冒充 CAD 中心线测量。

| 记录 | 被拒绝终态：大臂 / 小臂偏离 | 更接近偏好的原始逆解 | 当前腕部拒绝原因 |
|---|---|---|---|
| 313f32ad，箱位 1 | 122.1° / 75.9° | 7.3° / 14.8° | J5 从起点 +85.8° 变为 -60.8° |
| 6966ce4b，箱位 2 | 121.8° / 76.2° | 3.6° / 14.8° | J5 从起点 +85.8° 变为 -59.9° |

另有 J5 同侧、大臂较竖直的分支，小臂偏离水平约 39.5° / 38.6°，但相对起点 J4 转动 149.3° / 147.9°，超过现有 90° 上限；箱位 1 的该原始解还带有 J6 绕转，未人为修改或折算。两份记录逐目标去重后的原始 IK 共 225 / 219 个，腕部过滤后仅 29 / 30 个；在已记录的保留分支中，按上述两个方向偏角之和最小者，大臂仍偏离向上 104.1° / 104.6°。这说明仅对现有合格分支增加软排序不能消除目前的姿态问题，不等于穷尽全部可能的 IK 解。

保存的脱垛局部原生输出也呈现这个姿态问题：箱位 1 的末采样大臂偏离向上 94.2°～101.8°，箱位 2 为 94.9°～105.0°。分别读到 20 / 18 份输出，包含别名或重试，不能当作 20 / 18 条完整通过路径。本轮没有验证替代逆解能沿脱垛和带载回程保持偏好。

以原场景、原碰撞规则对两组候选 3 的三个分支各作一次原生静态查询：箱位 1 均报告 `part_006_lip` 与原 RGB-D 支撑障碍接触/相交，箱位 2 均报告该唇与 `rgbd_observed_7_18_10` 间隙约 2.19672 mm，小于 2.40 mm。工具的世界位姿相同，换肘部分支没有消除这个端点阻挡。负距离 -1 是接触/相交状态码，不是穿入深度。查询返回第一个失败，不证明其他碰撞对通过，也不证明整条接近、脱垛或带箱返回路径通过。其余候选的插值加速度限值及搜索预算失败仍保留，不能统一改称高度问题。

```bash
.venv-workbench/bin/python tools/diagnose_field_postures.py \
  outputs/realtime-field-20261117/313f32ad66a240798df17905025edc89 \
  outputs/realtime-field-20261117/6966ce4b0141495993727b6d72815637 \
  --wrist-policy-report docs/evidence/realtime_20261118_posture_diagnosis/report.json \
  --output outputs/field-posture-historical-recheck --validate
xdg-open outputs/field-posture-historical-recheck/posture-comparison.png
```

定向核验：444 个保存逆解的 Python FK 全部满足原 2e-5 m / 2e-4 rad 容差（最大误差 1.372e-6 m / 6.209e-7 rad）；两条记录的腕部过滤结果与归档完全一致；6 次原生静态查询完成；源文件 SHA-256 前后不变，中文对比图已检查。摘要：[姿态诊断证据](evidence/realtime_20261118_posture_diagnosis/report.json)。这不是生产规划改动，未重跑完整规划回归，未修改腕部阈值、40 mm 间隙或执行锁；未运行顶吸实测、替代分支的完整路径及实机抓放，物理验收 NOT_RUN。

## 2026-11-18 偏好逆解的 CAD 三维对比与腕部分支解释

可视化导出器新增可选 `--posture-report`，将上述两箱位候选 3 的原始替代逆解加入完整 CAD 查看器。默认显示 A（更接近偏好、J5 负侧），可直接切换 B（J5 正侧、J4 转动较大）、实测起点、原拒绝终态；显示 J4/J5/J6 转轴及当前关节角。原 64 个候选和保存采样仍保留，全部 715 碰撞实体及 12 杯不变。切换只显示离散姿态，不插值生成或暗示一条已验证的运动路径。A/B 都被现行腕部规则拒绝，原吸取点仍存在已记录的工具/环境阻挡；不能执行。

```bash
.venv-workbench/bin/python tools/visualize_field_planning_failures.py \
  outputs/realtime-field-20261117/313f32ad66a240798df17905025edc89 \
  outputs/realtime-field-20261117/6966ce4b0141495993727b6d72815637 \
  --posture-report outputs/field-posture-20261118/report.json \
  --output outputs/field-posture-viewer-20261118
xdg-open outputs/field-posture-viewer-20261118/index.html
```

“需要翻 J5”只描述这个已保存的 A 分支，不代表大臂竖直必然要求 J5 翻侧。这里的正/负是关节相对于零位的两侧，不是吸盘面指向相反方向。固定同一 TCP 位置、面法向和面内朝向时，A/B 通过肩肘和腕部共同变化保持末端姿态。以箱位 2 为例：

| 原始逆解 | J2+J3+J4 | J5 | J6 | 工具目标 |
|---|---:|---:|---:|---|
| A | -177.88765° | -59.87551° | -181.31029° | 同一个候选 3 接近位姿 |
| B | +2.11259° | +59.87551° | -1.31004° | 同一个候选 3 接近位姿 |

两组 J2+J3+J4 约相差 180°，J5 符号相反，J6 也约相差 180°，因此不是独自改变 J5 还能保持吸具不动。这里按已保存的原始角显示，不把箱位 1 的 J6 绕转改写成另一条轨迹。若从起点 J5=+85.781°连续到 A 的负值，关节值必然经过 0；该模型在 J5=0 时 J4/J6 转轴平行，当前防翻腕/奇异区规则禁止这类跨越。零位轴关系仅作离线 FK 计算，未生成零位运动指令，也未验证跨越路径。

J4 的约 148°是箱位 2 的绝对关节差值，不是指定动作幅度，也不是全局最小转角的证明。该 ECO65 模型 J2/J3/J4 轴平行；在 B 这一固定 J1、J5、J6 分支中，工具朝向要求 J2+J3+J4≈+2.11259°。较直的大臂构型给出 J2+J3≈-129.94774°，故 J4≈132.06033°；相对实测起点 -15.809°，变化为 147.86933°。箱位 1 对应值为 149.28999°。这解释了具体分支为何被 90°旅行限值拒绝，不能推广为所有目标位姿或所有逆解都必须转这么多。

定向检查：4 个新增姿态与原始 IK 回复逐值一致，并与原拒绝终态满足同一 TCP 位姿容差；J2/J3/J4 平行轴和 J5=0 时 J4/J6 轴关系由现有 URDF/FK 核对。浏览器覆盖两箱位 A/B/起点/原终态按钮、全部 64 候选和保存采样；4 个替代姿态的浏览器/Python TCP 矩阵最大误差 1.596e-16。两张 CAD 截图已检查。证据见 `docs/evidence/realtime_20261118_posture_viewer/report.json`；生产规划、腕部限值与执行锁未改，未重跑完整规划/碰撞回归，实机 NOT_RUN。

## 2026-11-18 复审续修：返回路径与验收工具

从实际 HEAD `2d5b5b5` 保留已完成的 R2 六项修复，新增 `b64ed90`：超时证据复用既有任务线程，完整 prepare_plan 的拒绝和计时复用任务 journal，避免在已过期调用者上等待新线程启动；回执失败及 journal 接收后死亡可查询。实际线程启动延迟 250 ms 的反例原返回约 351–352 ms、完整入口约 603 ms，保留 100 ms + 50 ms 原门槛，修复后的启动门/计时定向组 22 passed。

`f1d2a98` 使 native prepare 比较失败返回 1，保留判定分歧及缺失数值统计，并在 worker 异常时关闭 client；`8041a3c` 加入只读插值系数诊断及工具回归（4 passed）。没有修改 Python 参考或 native 数值算法，也没有放宽 1e-12。

同一固定代码 SHA `8041a3c687f5e0b72d7e5c02cd0668d647c2d09b` 在新 GPU 端口对应的已有隔离环境运行：完整定向集 663 passed / 2 failed / 0 errors / 0 skipped；保留既有 prior 几何失败，以及一次在 SCREENING 到期、未进入注入 plan 请求的 unanswered-request 用例失败。后者原用例单独复测通过且确实进入阻塞 plan，但不覆盖完整组失败。四种碰撞模式、limits/journal/path、实际四格式取消协议、单箱原生组件与 deferral 范围均通过。

当前源码对两份保存现场帧各 32 个候选完成 PYTHON/NATIVE 端点预检等价；分别消费 2412 / 2405 次回放调用，unused=0，源记录哈希未变，许可数为 0。首次 chroot 外目录不可见导致的 journal 拒绝已保留；改用共享 checkout 内新目录完成比较。当前环境的调用数单独记录，不作为跨环境一致性、完整路径或现场验收依据。

27 条保存轨迹的 193 案例仍为 160 一致、33 数值失败，最大加速度差 1.83836e-8；旧服务器组件仍为 8/11 一致、最大差 9.31583e-12。只读诊断将最大差定位到约 1.584 ms 末区间的数组/标量幂舍入及系数相消；诊断副本重现 C++ 系数和加速度差，不计作通过。

执行锁、40 mm 间隙、腕部限制及默认模块/优化开关未改；无新设备采集或实机动作。steps_1_to_7_accepted=false、稳定 deadline 门槛与数值等价仍未验收，完整调度/新 20 输入/2 s 目标未完成，物理 NOT_RUN；本轮未实施工作区缓存。详见 [续修报告](realtime_review2_gpu_followup_2026-11-18.md) 和 [结构化证据](evidence/realtime_20261118_review_fixes/report.json)。

## 2026-11-18 旋转、上移与偏好构型重试

本轮按用户要求取消 J5 翻侧/零位带限制；随后用户明确回复“同时取消 J4 相对起点限幅，再离线试算”，因此 `max_j4_travel_deg` 改为显式 `null`。J6 相对起点 180°限幅、官方关节范围、0.10 rad/s / 0.20 rad/s²、2.4 mm 碰撞规则、40 mm 工具/机器人预留间隙、全部 715 碰撞实体/12 杯、压力门与事故执行锁均保留。本轮没有设备连接、运动或阀门动作。

配置仍为 `configs/workbench/single_carton.example.json`：

- `wrist_branch_limits`：`keep_j5_sign=false`、`j5_min_abs_deg=0`、`max_j4_travel_deg=null`；依据保存在 `basis`。历史数值限幅配置继续支持。
- `contact_search`：以此前查看器候选 3 的面内基准（`reference_face_roll_deg=90`）为参考，绕实际 flange/J6 轴旋转 180°；随后沿观测面上的向上方向搜索 0～60 mm、间隔 10 mm 的接触位置。最多 32 个候选，按高度组交错保留，避免较少密封杯的上移候选全部被截断。没有转动 CAD 安装、改 TCP 或改标定。
- `posture_preference`：基于源 URDF 的 link_2→link_3 向上方向和 link_3→link_4 水平方向软评分，并保留原始关节角的连续性代价；用于端点 IK 分支和候选的优先级，仍最多检查三个 IK 分支。不是固定关节命令或必须满足的姿态阈值。每次保存实际评分和候选顺序。

每个变换后的候选重新检查实际 CAD 密封轮廓、观测深度支持、3 mm 边缘余量及接触法向/间隙。只需实际覆盖的杯形成密封；其余杯按既有共同阀门、被动自闭规则处理，保留刚性件和唇部全部几何。绿色只表示**预计密封**，不能代替实测压力。带载仍使用原完整不确定性包络。

离线入口新增 `--frozen-scene`，复用保存记录的原 RGB-D、掩码、几何、现场障碍、q_capture 与 q_start，隔离本轮规划策略变化；源文件前后 SHA-256 核对。重试各使用 120 s 总预算，失败返回时间不称为 PLAN_READY 时延。默认模块保持 PYTHON，未启用原生加速或改变监控阈值。

```bash
ECO65_TIMING=1 .venv-workbench/bin/python tools/replay_single_carton_record.py \
  outputs/realtime-field-20261117/6966ce4b0141495993727b6d72815637 \
  --frozen-scene --planning-deadline-s 120 \
  --output outputs/posture-retry-new-case2
# 对箱位 1 使用原目录 313f32ad66a240798df17905025edc89，输出另一个新目录。
.venv-workbench/bin/python tools/visualize_field_planning_failures.py \
  outputs/field-posture-retry-20261118/j4-free/case-1 \
  outputs/field-posture-retry-20261118/j4-free/case-2 \
  --output outputs/field-posture-retry-20261118/j4-free-viewer
xdg-open outputs/field-posture-retry-20261118/j4-free-viewer/index.html
```

查看器可切换偏好逆解、实际预检接近/接触姿态、实测起点和保存的脱垛输出末点，并显示上移量、预计密封杯数、关节角与偏好角度。被腕部规则排除的分支明确标注；未经查询的分支不标作碰撞通过。`detach 起始带载检查` 是吸附后的原位检查，不冒充脱垛终点；没有输出点列时“脱垛输出末点”不可用。所有搜索输出仍与完整发送路径审计区分，无执行许可。

普通现场入口在下次启动时读取新配置（本轮未启动它）：

```bash
.venv-workbench/bin/python -m unloading_sim.workbench.single_carton.ui \
  --config configs/workbench/single_carton.example.json
```

执行锁仍保持。新现场观测/规划与实际抓放是独立步骤，不能执行保存帧重试输出；实机及部分遮挡箱完整抓放验收仍为 NOT_RUN。

本轮最终重试结果（接近/接触均为实际保存且通过静态检查的姿态，非完整路径通过）：

| 箱位 | 优先候选 | 沿面上移 / 预计密封杯 | 接近：大臂 / 小臂偏角 | 接触：大臂 / 小臂偏角 |
|---|---:|---|---|---|
| 1 | 3 | 30 mm / 6 杯 | 5.34° / 21.93° | 0.08° / 21.94° |
| 2 | 13 | 60 mm / 3 杯 | 2.93° / 12.10° | 2.18° / 11.91° |

箱位 1 的 32 个候选：10 个工具/环境终态阻挡、8 个插值加速度限值拒绝、5 个接近搜索单次预算耗尽，另有 9 个未取得最终结论；箱位 2：9 个终态阻挡、19 个插值加速度限值拒绝、2 个接近搜索单次预算耗尽，另有 2 个未取得最终结论。总预算各 120 s，原计时口径下搜索阶段返回 117.62 / 117.36 s；不是成功 PLAN_READY 时延，也不能证明全局无解。两次均没有完整通过的四段计划，未签发许可。箱位 2 候选 13 的脱垛原生输出末点大臂/小臂偏角为 26.59° / 3.14°，但该候选最终为 `INTERPOLATION_LIMIT:1:2`；末点展示不能替代发送轨迹审计。

仅取消 J5、尚保留 J4=90° 的第一次重试也保留在 `outputs/field-posture-retry-20261118/case-1`、`case-2` 与 `viewer` 中；该阶段箱位 2 上移 30 mm 的偏好解要求 J4 相对起点 94.83°，因此提出澄清，随后按用户明确回复取消该限幅。本轮没有通过增加 J6 限幅、清空障碍或提高速度/加速度阈值来制造通过。

验证：规定 Python 定向集 **592 passed**；最终补充的姿态与实际 C++ 复合回放组 **34 passed**（与前组重叠，新增覆盖四阶段 J4 相对限幅取消，共 10 项）。包括 128 个源 URDF 随机状态的 Python/C++ 评分与排序一致、实际 C++ 复合输出驱动 Python 回放且未消费调用为 0；这不是完整现场记录的原生数值等价验收。重新构建/安装 worker 后，`m710_clearance_test optimized/reference` 与单箱原生组件 **PASS**，后者检查 491 个最终发送点；配置静态检查无问题。

最终浏览器检查覆盖 2 个箱位、64 个候选、448 次保存姿态显示、125 次附着姿态核对；64 个偏好逆解的浏览器/Python TCP 最大矩阵误差 4.441e-16。715 个碰撞实体、12 杯和 39/37 个原现场环境物体保持不变。接触及脱垛 CAD 截图已检查；源记录哈希不变。代码、配置、测试日志与重试结果的绑定见 [本轮证据](evidence/realtime_20261118_posture_retry/report.json)。既有 native prepare 数值分歧、2 s 完整规划目标及实机抓放验收仍未完成。

## 2026-11-18 当前吸具姿态再逆时针旋转 180° 的只读对比

用户追加“吸具在现有基础上逆时针旋转180°，做完后可视化”。新增 `tools/rotate_field_tool_preview.py`，直接采用上一版查看器默认候选（箱位1 #3、箱位2 #13）的实际保存姿态；保留 J1～J5，J6 增加 π，不对原始关节角作 ±360° 改写。逆时针从 J6 正轴端朝轴心看定义。数学上是上一版再加 180°，没有重排候选、再次上移或把原角重新设为绝对 180°。生产规划配置、CAD 安装、TCP、标定、执行锁均未改。

默认显示箱位2接触姿态：J6 从 -181.21433° 到 -1.21433°；肩肘、大臂/小臂偏角、上移60 mm和箱体世界位置保持不变。按旋转后的实际 CAD 轮廓重新检查密封，预计3杯改为 `part_012_seal`、`part_018_seal`、`part_024_seal`，不能沿用旧杯编号。带载末点的替代抓取重新计算固定附着矩阵，让箱体世界位置保持不变；不是模拟带箱原地翻转。

```bash
.venv-workbench/bin/python tools/rotate_field_tool_preview.py \
  outputs/field-posture-retry-20261118/j4-free/case-1 \
  outputs/field-posture-retry-20261118/j4-free/case-2 \
  --output outputs/tool-rotation-new
xdg-open outputs/tool-rotation-new/index.html
```

本轮已生成 `outputs/field-tool-additional-180-20261118/viewer/index.html`。按钮切换“旋转前 / 逆时针+180°后”；灰色与粉色箭头分别表示原吸具和当前吸具 +Y，便于辨认对称阵列的半周旋转。没有插值动画或转动路径，原箱位1没有可用的脱垛输出末点时禁用该按钮。

10个前后姿态分别通过原生 IK/FK 核对，并独立执行静态碰撞查询；9个静态查询通过。箱位2新接触姿态通过，原脱垛输出末点的新朝向为 `link_3 ↔ part_027` 间隙37.372 mm，小于保留的40 mm要求，显示拒绝。箱位1的新增正向旋转相对实测起点 J6 旅行量为接近183.118°、接触183.252°，仍超过现有180°策略，未放宽或通过角度绕回隐藏。这些结论不证明原位转动或完整抓放路径可行；物理执行 NOT_RUN，许可数0。

浏览器核对2箱位、10个前后姿态，FK最大矩阵误差2.220e-16，箱体世界姿态误差1.249e-16；全部715个碰撞实体及12杯保留，截图已检查。定向回归及证据见 `docs/evidence/realtime_20261118_additional_rotation/report.json`。首次工具导出因展示用字段与原生初始化字典共享而被 CAD 绑定检查拒绝；已通过深拷贝隔离修复，首次失败目录与日志保留。未改变原生校验规则，也未重新规划完整路径。

## 2026-11-18 新现场帧重规划与实测起点顺时针半周预览

用户确认“实测起点处再顺时针180°”仅指三维预览。本轮使用当前工作台最新保存的现场记录 `outputs/single_carton/a9a1eaac54624c93ad96c5e35d33166b`：2026-11-18 21:13:51（北京时间），RGB/depth 帧号3608/3605、640×480@30fps。原始 RGB-D、q_capture、相机外参及 q_start 全部保持原值，并核对源文件哈希。本轮没有连接机器人或真空板，没有运动、阀门命令或执行许可；这是已保存新现场帧的离线重规划，不是新一次实机执行准备。

实测 q_start（度）为 `[80.998, -12.253, -54.206, -15.759, 85.987, -5.147]`。只在独立预览中令 J6 减去180°，得到 -185.147°，J1～J5 不变、不作360°绕回。顺时针从 J6 正轴端朝轴心看定义。两个端点分别通过原生 FK 与静态机器人/现场碰撞查询；全部715个碰撞实体、12杯、40 mm工具/机器人预留及既有对规则均保留。没有验证两端点之间的旋转路径，旋转预览不能作为实测起点或可执行轨迹。

原记录的检测失败原因是旧 GPU 端口拒绝连接。离线回放现支持对**尚无分割结果**的真实冻结帧显式使用 `--detector config`；缺失旧掩码的比较结果标记 `NOT_AVAILABLE`。重新推理后把真正用于几何恢复的新掩码与检测写入输出，避免查看器仍读到旧掩码。生产 GPU 选择不变；本轮独立的 `outputs/field-replan-20261118-new-start/offline-cpu.json` 明确选择本机 CPU、相同已保存权重和适配器，没有演示输出。模型加载2.26 s，检测9.344 s，分割7.713 s；这些是该冻结帧离线数据，不是实时刷新率。

CPU 重规划结果：两个箱体均恢复出可信局部观测面，但它们的完整不确定性包络在原位检查中相交102.026 mm，返回 `TARGET_PAYLOAD_INTERSECTS_AT_REST`。没有进入候选生成、IK 或路径搜索，未生成完整计划。该相交量描述保守模型包络，不能解释为真实纸箱互相穿入102 mm，也不能据此声称现场物理上无解。没有缩小包络、移除邻箱或放宽碰撞规则。25个现场物体加两个箱体全部保留。原报告的0.25 s是早期拒绝检查返回时间，不是成功 PLAN_READY 时延。

查看器现在可显示候选生成前的目标级失败；每个目标使用自己的同帧掩码，其他恢复箱体作为邻箱保留，不伪造缺失逆解或轨迹。新增“实测起点”“顺时针180°”“查看本次规划拒绝位置”按钮，灰/粉箭头显示旋转前/后的工具+Y，青点显示实际平面的深度支持，黄色/红色透明体显示含推断部分的不确定性包络。页面已生成并打开：

```bash
xdg-open outputs/field-replan-20261118-new-start/viewer/index.html
# 对另一份已经完成离线回放的记录生成同类起点预览：
.venv-workbench/bin/python tools/preview_field_start_rotation.py \
  outputs/field-replan-20261118-new-start/replay --j6-deg -180 \
  --output outputs/field-start-preview-new
# 重新推理必须显式选择配置；输出目录必须是新目录。
ECO65_TIMING=1 .venv-workbench/bin/python tools/replay_single_carton_record.py \
  outputs/single_carton/a9a1eaac54624c93ad96c5e35d33166b \
  --config outputs/field-replan-20261118-new-start/offline-cpu.json \
  --detector config --planning-deadline-s 120 --output outputs/field-replay-new
```

随后按用户提供的新地址验证 GPU SSH 与已有密钥，将端口41684保存到被忽略的 `outputs/workbench/remote_detector.local.json`，旧配置已备份；没有保存密码。当前已打开工作台仍持有启动时配置，需要正常关闭并重启才能应用新端口。用户后续要求“不用GPU复算”，因此不再启动 GPU 复算，也不以 GPU 结果替换本轮 CPU 交付；已经启动的那次进程在检查停止请求时已结束，原始产物和说明保留在 `gpu-replay/user-cancellation.json`，不作为本轮结果依据。

验证：规定 Python 定向集605 passed；离线回放及指标补充组8 passed（与前组有重叠，不相加）；`m710_clearance_test optimized/reference`、单箱原生组件与配置静态检查通过。浏览器核对两个目标、六个显示状态，FK最大矩阵差1.110e-16，q_start不变，715实体/12杯/27现场物体与箱体保留，起点和包络截图已检查。证据见 [本轮记录](evidence/realtime_20261118_new_start/report.json)。原位旋转路径、完整新箱位抓放、完整规划2 s目标和实机验收仍未验证 / NOT_RUN。

## 2026-11-18 上下叠箱的 102.026 mm 包络误判诊断

用户确认两箱上下叠放，上箱分割准确。本轮直接使用上一节同帧 RGB-D、掩码、q_capture 及标定，不重新推理、不使用 GPU，也不采集或控制设备。原始文件 SHA-256 未改变。恢复配置仍为已有 170×128×101 mm 尺寸先验及 8 mm 容差；未把此配置改称本轮实测尺寸。

102.0260905 mm 可由原位 SAT 查询精确复现，它是**两个保守外包盒的交集**，不是测得的纸箱穿入量。原算法保留上箱12组、下箱16组尺寸排列、面内转角和中心区间，再分别求一个共同外包盒。上箱包络 base_link 高度273.7～472.4 mm，下箱150.5～377.5 mm；可信观测面点的高度分别为318.1～429.6、219.8～309.5 mm。后者仅描述可见局部平面，不能当成完整箱体的真实上下边。

造成过大包络的具体信息损失：

- 边缘只在约2像素邻域寻找有效远背景，上箱轮廓附近恰有深度缺口，结果没有识别出可信棱边。分割掩码正确并不保证这些位置有有效深度。
- 侧面的法向用于约束面内转角，但侧面截距/与主面的交线还没有用于约束箱体位置。
- 两箱独立恢复，没有联合约束“上箱底面—下箱顶面”的叠放关系。下箱可见桌面高度217.028 mm，但顶部被挡，原 `NO_CREDIBLE_TOP_EDGE_FOR_RESTING_HEIGHT` 保留了未绑定支撑的中心区间。
- 合并中心、尺寸和转角的不确定性时，独立极值扩大了包络；原失败分支又将包络阻挡归为“全部候选不可行”，超出了该几何证据能证明的范围。

本轮修正：保留原直接深度边缘，并在最多12像素的短深度缺口两侧寻找平面/远背景证据；搜索线上出现近处遮挡则否决。每条新增边缘保留完整位置区间和角度余量，不把中点当作精确实测棱边，不以图像边界或遮挡轮廓代替真实棱边。求外包盒时保留已有边缘的外侧界限，避免再次组合独立极值而丢掉约束；这种区间证据不能单独认证承托高度。完整尺寸、碰撞间隙和对规则未改变。

同一现场帧的上箱新增3条区间边缘，保留6组假设；下箱保留16组。新包络 SAT 交集为88.653 mm，**剩余歧义没有被解决**。规划继续保留包络碰撞门，但返回 `GEOMETRY_UNCERTAINTY_OVERLAP_AT_REST` / `GEOMETRY_UNRESOLVED`，明确不证明实物穿入或所有假设均无解；候选未生成时记录 searched=0、unsearched=`ALL_NOT_GENERATED`，不虚报全部搜索过。独立接触几何检查两箱各产生32个观察面候选，所有预计密封轮廓仍通过可见支持区域检查；这不是完整计划，也不是该规划门后的候选搜索。

离线线性约束诊断另找到8对原保存转角分组存在不穿透的尺寸/位置组合，满足原先编码的中心区间、尺寸容差、观测面3 mm噪声范围及下方观测支撑高度。其中一组在三维图中显示。它只反证“原约束必然导致两箱穿入”，不是实测唯一位姿；该组 SAT 分离仅1.061 mm，不能声称满足保留的2.4 mm碰撞间隙，更没有完整带载路径认证。没有将该示例替换成生产碰撞模型。

诊断入口（输出目录必须新建，不使用相机、模型、机器人或真空接口）：

```bash
.venv-workbench/bin/python tools/diagnose_field_envelopes.py \
  outputs/field-replan-20261118-new-start/replay \
  --output outputs/field-envelope-diagnosis-new
xdg-open outputs/field-envelope-diagnosis-new/index.html
```

本轮图在 `outputs/field-geometry-diagnosis-20261118/viewer-final/index.html`，可切换旧包络、补入边缘约束后的包络、一组不穿透假设及仅观测面；同时显示原图同帧掩码。界面明确区分实测点、推断包络和非唯一示例。

验证：规定 Python 定向集 **610 passed**，包含3个带轮廓深度缺口的完整真值长方体包容测试、近处遮挡边缘否决、包络歧义与搜索计数测试；原部分出视场/遮挡用例继续通过。`m710_clearance_test optimized/reference` 和单箱原生组件 **PASS**，后者检查491个最终发送点。浏览器四种模式、点云和数字绑定通过，旧包络及不穿透示例截图已检查。首次新增假设备测试因缺少 partial-observed 能力声明而失败，补齐夹具后通过；生产能力检查没有弱化。证据见 [几何诊断记录](evidence/realtime_20261118_cuboid_diagnosis/report.json)。上下叠箱的联合几何恢复尚未实现，本帧完整路径仍未通过；2秒成功规划目标、硬件动作及实机抓放均未验证，物理验收 **NOT_RUN**、执行许可0。

## 2026-11-19 用户确认不同箱型、尺寸未知：停用不适用的共同先验

用户先确认“两个箱子尺寸不同”，随后确认“尺寸未知”。历史任务 `7ccdb15e` 的170×128×101 mm不能作为当前两箱共同尺寸的依据。上一节102.026 mm、88.653 mm及不穿透示例仍是原假设模型下的数学结果，但其箱型适用性未经确认，不能据此保证当前箱体的包络保守性。历史产物原样保留，新的诊断不再将这些数值当作当前现场几何。

默认现场配置新增 `geometry.size_policy=UNKNOWN_PER_INSTANCE` 和本次用户确认依据。历史尺寸、容差和来源保留，恢复与未恢复邻箱的隐藏深度估计均不再使用它们。旧记录及明确已知同箱型的配置可显式使用 `CONFIGURED_SINGLE_TYPE`；该模式继续保留尺寸/容差/来源校验。配置或旧工作台进程不会热更新，按正常停止/持箱处理流程结束旧会话后重启才应用。

新的观测分支从每个同帧掩码独立提取深度连续支持点、可信局部平面及可见覆盖范围。部分出视场、遮挡、深度缺口不自动成为“整箱不完整”的拒绝理由。`observed_face` 可用于实际 CAD 密封轮廓检查，但 `full_dimensions_m=null`、`full_extent_bounded=false`；没有根据掩码矩形或一张局部平面伪造厚度/中心/完整长方体。生产工作台仍持续采集、检测、分割；准备观测会保存这些表面证据和密封几何候选，显示 `GEOMETRY_UNRESOLVED`（实测面已保留，箱体尺寸未解）。

原位场景保留实测障碍，并记录 `unbounded_carton_indices`、`INCOMPLETE_INSTANCE_EXTENTS`、`hidden_carton_volume_assumed_clear=false`。不存在用历史箱型给未知邻箱限定一个过小厚度，或将未知完整体积当作空旷的动作。此场景不能进入路径搜索；规划入口直接说明 `UNBOUNDED_INSTANCE_GEOMETRY`，未搜索候选不标为物理无解。已知箱型的既有完整包络、全部715实体/12杯、2.4 mm对间隙、40 mm工具预留、压力/停止及执行锁规则均未调整。

本轮仍使用2026-11-18的同一冻结帧和原分割，无模型重推理、GPU或设备调用。实际保留上箱局部面覆盖约111.0×172.2 mm、下箱146.2×89.8 mm；这些是局部支持点范围，**不是两个纸箱的长宽高**。两面各生成32个密封几何候选，所有预计密封轮廓仍有深度支持；上箱预计密封2/3/4/6杯，下箱1/2/3杯，仅是共同阀门下的被动密封预测。没有独立杯控制、完整路径或执行许可。

```bash
# 只读复用已保存 RGB-D 和掩码；输出必须为新目录。
python3 - <<'PY'
import json
from pathlib import Path
c=json.loads(Path('configs/workbench/single_carton.example.json').read_text())
c['geometry'].update(size_policy='UNKNOWN_PER_INSTANCE',size_policy_basis='EXPLICIT_HISTORICAL_SURFACE_ONLY_DIAGNOSTIC')
p=Path('outputs/workbench/single_carton.unknown_diagnostic.json')
p.parent.mkdir(parents=True,exist_ok=True)
p.write_text(json.dumps(c,ensure_ascii=False,indent=2))
PY
.venv-workbench/bin/python tools/diagnose_unknown_cartons.py \
  outputs/field-replan-20261118-new-start/replay \
  --config outputs/workbench/single_carton.unknown_diagnostic.json \
  --output outputs/unknown-carton-surfaces-new
xdg-open outputs/unknown-carton-surfaces-new/index.html
```

本轮更正图为 `outputs/field-mixed-sizes-20261119/viewer-final/index.html`：默认只显示两个实测面点云和同帧掩码，各箱完整尺寸明确标为未知，当前箱体重叠量不计算。历史包络及示例不会被当成当前恢复结果显示。混合箱型的完整边界恢复、上下箱联合约束与完整带载规划仍未完成；物理抓放 **NOT_RUN**，许可0。

定向验证：规定集合 **617 passed / 0 failed / 0 skipped**（213.70 s）；新增覆盖不同大小局部面不继承共同先验、部分出视场/遮挡时保留真实 CAD 密封候选、策略依据校验、未定邻箱体积阻止规划、完整准备观测流程保存候选并显示未解状态。旧启动测试要求“尺寸先验可配置”的文案与本轮默认策略冲突，更新为必须显示“各箱尺寸未知”和“历史统一箱型先验停用”，原无硬件连接/无执行检查保留。早期失败和一次SIGTERM中断日志保留，未计为通过。`m710_clearance_test optimized/reference`、单箱原生组件（491发送点）与配置静态检查均PASS。

本节 `5f80edf8` 的 UNKNOWN 模式还实际执行了 `tools/replay_single_carton_record.py ... --detector saved --scene-only`：保留54个实测障碍体和6个工作范围边界，完整箱体数0，`unbounded_carton_indices=[0,1]`，不应用任何共同尺寸或邻箱厚度先验，状态为 `GEOMETRY_UNRESOLVED`，搜索0、许可0。源RGB-D、掩码及旧几何文件哈希均不变。新版浏览器点云开关、零完整箱体网格、候选数及未知尺寸字段通过检查，截图已检查。详见 [不同箱型更正证据](evidence/realtime_20261119_unknown_mixed_sizes/report.json)。这不是下节 MEASURED 的结果；本次文档归位没有重新执行该现场回放。

### 2026-11-19：接入逐箱无先验尺寸恢复

用户进一步指定“箱体尺寸计算走不依赖先验那条路”。本轮将现场入口默认策略改为 `MEASURED_PER_INSTANCE`，显式调用已有 `recover(..., prior=None)`，无论历史 `prior_size_m` 是否仍在文件中，都不参与该分支或未恢复邻箱的厚度估计。原 `UNKNOWN_PER_INSTANCE` 的仅面诊断与已知箱型分支保持可显式选择，不作为测量失败的自动回退。

测量失败会保留具体原因，并另存深度连续实测面和实际 CAD 密封候选。成功箱体与未解邻箱并存时，任务保存全部证据后进入 `GEOMETRY_UNRESOLVED`，规划和执行按钮均不可用；避免将一箱测量成功误当作整个碰撞场景已经完整。界面当前模式标明“逐箱 RGB-D 实测尺寸（不依赖先验）”，成功尺寸不再被标作“含先验不确定性”。

对原 `a9a1eaac` 任务 CPU 分割回放记录再次计算，仅复用原 RGB-D 和掩码，未重新推理、未使用 GPU：

- 上箱（检测0）：视觉测量约 **169.51 × 110.83 × 109.85 mm**；主/侧平面 RMS 约0.727/1.095 mm，点云表面一致性99.05%。这是无先验算法估计，实际箱体尺寸未知，尚无实物量具对照精度验收。
- 下箱（检测1）：`BOX_THICKNESS_UNOBSERVED_SHOW_SIDE`；保留约146.25 × 89.83 mm的可见面覆盖范围，**该范围不是整箱尺寸**，厚度不补猜测值。用户随后确认当前无法露出侧面。
- 两箱各有32个实测密封几何候选，上箱预计2/3/4/6杯、下箱1/2/3杯；均不是完整规划。场景保留48个实测障碍、1个实测支撑对象与6个工作范围边界，邻箱1仍是未定完整体积。没有产生新的两箱重叠数值；搜索0、未搜索ALL_NOT_GENERATED、许可0。

625项规定定向测试全部通过（231.31 s）；覆盖不同箱型独立测量、历史尺寸/容差不影响无先验结果、无先验配置不要求箱型尺寸、单面/出视场/遮挡/深度孔洞仍保留实测接触候选，以及成功箱体与未解邻箱同时存在时阻止误规划。`m710_clearance_test optimized/reference` 和单箱原生组件检查均PASS，后者491个发送点，仅为离线组件检查。配置静态检查无问题。

旧工作台已通过正常关闭流程结束。本机已启动新的现场配置 `outputs/workbench/single_carton.prior_free_cpu.20261119.json`，使用本机CPU、2线程，不使用GPU；模型复用，采集仍为640×480@30fps，CPU推理刷新率远低于采集率。该本机文件依据用户“已修复并完成复核”确认将事故锁设为false，并保留原事故依据；这是用户现场确认，未修改标定原文件或伪造自动验收。共享示例的事故锁仍保留，现场使用下面的本机入口。

```bash
source /opt/ros/humble/setup.bash
.venv/bin/python -m unloading_sim.workbench.single_carton.ui \
  --config outputs/workbench/single_carton.prior_free_cpu.20261119.json
```

重新启动后的实际相机、检测、分割已有同帧结果。机器人专用保存配置已加载，路由192.168.1.100/eno1→192.168.1.19正确，但网卡载波为off、控制器连接失败；真空串口打开后尚无压力心跳。未用旧关节/压力填充新会话，新任务观测尚未取得，未开始运动、未写阀门。现场恢复连接后可点各设备重试，再点“准备观测”；若下箱仍无厚度证据，任务会保留接触面并说明几何缺项。完整带载路径、2秒成功规划目标和实机抓放仍未验证，物理验收 **NOT_RUN**。证据见 [无先验路线记录](evidence/realtime_20261119_prior_free/report.json)。

### 2026-11-19 后续现场验证：连接恢复与准备记录修复

用户确认通电接好后，实查eno1载波恢复、路由仍为原保存配置；通过工作台重试机器人后，实际关节、压力心跳和相机全部显示数据有效，控制器无报警。地址、串口、网络配置、标定及阀门协议均未改动。上节的连接失败保留为当时状态，现已恢复。

继续“准备观测”发现 `Object of type int64 is not JSON serializable`。任务 `87736fb9`、`ac5706f3` 的原始RGB-D及失败记录保留。原因是靠近目标的障碍细分分支执行 `refined_boxes += which.max()+1`，使场景统计计数变成NumPy整数；写入严格JSON时失败。改为显式整数计数，未修改细分物体、尺寸、位置或碰撞规则。已有真实几何夹具新增整场景严格JSON写入检查，改前复现同一错误，改后通过。

同时将已校验同帧的 `detections.json` 与 `segmentation.npz` 保存提前到场景构建前。场景失败仍保留原检测来源和掩码；同步及异步记录模式下的场景失败均有假设备覆盖。回放脚本在没有 `geometry.json` 时读取已保存 `detections.json`，核对原始观测ID并纳入源文件哈希，错帧拒绝，不重新调用推理模型。

验证：规定定向集 **629 passed / 0 failed / 0 skipped**（238.43 s）；focused回归16项通过；optimized/reference和单箱原生组件均PASS，后者491个最终发送点。仍未把开发检查计作实机抓放。

正常重启后，使用同一无先验本机CPU配置完成新的现场准备任务 **`b8992c098eaa476284ed1c107d7e7ccf`**：

- 三设备自动连接后均收到有效新数据；实际 `q_start=[81.140,-12.513,-54.221,-15.754,85.987,-5.149]°`，`q_capture=[81.142,-12.516,-54.220,-15.754,85.987,-5.155]°` 分别保存，未使用旧关节或推理结束姿态替换。
- 原始RGB/depth为1076/1073；检测、掩码、几何及场景观测ID一致。模型由本机CPU复用，没有GPU推理或真实运动。
- 上箱无先验视觉估算 **167.987 × 110.449 × 109.081 mm**，与先前保存帧的169.512 × 110.832 × 109.850 mm是不同观测结果；实际尺寸仍未用量具核验。
- 下箱仍为 `BOX_THICKNESS_UNOBSERVED_SHOW_SIDE`，保留32个深度支持的密封几何候选；未推断完整隐藏厚度、未给出两箱实物重叠结论。用户已说明当前无法露出侧面。
- 实际场景触发1次靠近目标的细分，产生9个细分障碍，严格JSON成功保存；任务正确进入 `GEOMETRY_UNRESOLVED`，规划与执行按钮禁用，三设备和实时视觉继续运行。

当前本机入口仍为 `outputs/workbench/single_carton.prior_free_cpu.20261119.json`。新的完整观测记录已可直接回放；完整带载规划、抓取返回释放、2秒成功规划目标均未完成，物理验收 **NOT_RUN**。见 [现场验证与修复记录](evidence/realtime_20261119_prior_free_live_fix/report.json)。

MEASURED 历史回放以 [prior_free/report.json](evidence/realtime_20261119_prior_free/report.json) 为准：检测 0 恢复成功，`unbounded_carton_indices=[1]`。UNKNOWN 的 `[0,1]` 记录已归回前节；本次未重算历史记录或声称完成现场规划。

### 2026-11-19 仅当前 RGB-D：取消所有箱子必须完整测量的门槛

用户明确说明卸箱初期可能只能看到最上层正面，并要求“没有额外测量，先用当前 RGB-D”。本节覆盖此前“存在任何未解邻箱就进入 GEOMETRY_UNRESOLVED”的限制；不再要求用户露出每个箱子的侧面或提供统一尺寸。仍保留无先验策略、实际 CAD 接触覆盖、完整载荷范围和所有碰撞/执行检查。

实现分三层：

1. **接触面**：只用冻结 RGB-D 的可信局部平面、深度连续支持点和真实吸盘密封轮廓。局部面足够就保留候选，不以整箱尺寸唯一可解为前提。
2. **目标载荷**：优先逐箱实测；失败后用同帧自由空间约束面内连通范围和向内厚度上界。前景遮挡、深度缺失与图像边界都保留为可能区域。两个范围都有证据时，以 `BOUNDED_CUBOID_UNION / RGBD_VISIBILITY_INTERVALS` 进入既有完整原生规划；`full_dimensions_m=null`，界面明确显示包络而非实测长宽高。新包络不能吞并其他实例的观测点，也不能凭包络底面产生支撑接触权限。
3. **静态邻箱**：未知尺寸不再全局阻止规划。保留其可能体积在强制工作范围内的全部体素，只有同帧证实为空的完整体素可以排除。`USER_CONFIRMED_CLEAR` 和旧箱型都不用于缩小它；工作范围仅裁剪静态查询域，不是假设的箱体末端，更不用于附着载荷。未知体素的顶面不能获得支撑接触豁免。缺少这种障碍表示的旧记录仍会被拒绝。

当前场景未引入新的尺寸、墙体、货位或桌面测量。单箱入口仍沿用本机配置：

```bash
source /opt/ros/humble/setup.bash
.venv/bin/python -m unloading_sim.workbench.single_carton.ui \
  --config outputs/workbench/single_carton.prior_free_cpu.20261119.json
```

现场操作：等待三类设备新数据有效 → 点“准备观测 / 锁定起始点” → 查看实际接触面、实测尺寸或标明的不确定包络 → 为可规划的目标点“规划所选箱”。存在尺寸未知邻箱时该入口仍可用；它们继续参与本次目标的检查。只有完整计划和全部执行条件通过后，才由操作者点“执行单箱”。未能界定目标载荷或可能邻箱体积确实阻挡路径时，会报告具体几何不确定性；不能将其解释为真实物体穿透，也不能跳过碰撞来执行。

保存现场任务 `b8992c098eaa476284ed1c107d7e7ccf` 使用原始掩码复算，未使用GPU、模型重推理或现场写命令：上箱仍约167.987×110.449×109.081 mm；下箱面内可能区域连到未观测射线，向内3 m搜索内也没有自由空间证据，因此没有厚度上界。搜索距离没有被当成尺寸。下箱保留359个可能体积障碍（10069个原始体素），另保留54个实测障碍、1个原有实测支撑和6个工作范围边界。源记录全部哈希不变。

上箱现已进入逐目标预检查，未再被“邻箱尺寸未知”全局门拦截；原位载荷包络与下箱可能占用格的交集仍阻挡后续搜索。记录为 `GEOMETRY_UNCERTAINTY_OVERLAP_AT_REST`，不是两个真实箱体重叠；候选/路径searched=0、unsearched=ALL_NOT_GENERATED、infeasible=0、许可0。几何与场景（含模型构建）15.91 s，原位检查0.19 s；没有生成PLAN_READY，不能据此声称满足2 s成功规划目标。

验证结果和随后现场入口检查见 [本轮证据](evidence/realtime_20261119_rgbd_extent_bounds/report.json)。完整抓取、带载返回、释放及单面箱实机验收仍为 **NOT_RUN**。单面只能证明接触面时，单帧存在无法消除的隐藏厚度歧义；本轮保留并明确报告这一限制，没有伪造完整实测尺寸或成功抓放。

本轮定向检查 **644 passed / 0 failed / 0 skipped**（249.15 s），包含15个新增几何、邻箱和运行入口用例。optimized/reference 以及单箱原生组件均PASS，后者491个最终发送点。初次界面文案断言失败与一次既有截止时间竞争均保留日志：更新旧文案断言；超时测试认可原有外层TASK_WAIT竞争结果，原50 ms返回限值、工作进程废弃检查均保留，并增加已进入假工作进程和零许可断言。未更改生产截止时间、压力或停止阈值。

同日新现场入口验证：正常重启后，相机、机械臂和真空全部自动连接并收到有效数据，无控制器报警。新任务 `31e4617215ca46fba96f8087181f3e47` 冻结RGB/depth 696/693，实际q_start与q_capture分别保存。该帧检测编号1的上箱恢复约168.213×110.617×103.968 mm；编号0的下箱保留32个实测密封候选（预计1/2杯），隐藏范围仍未定。任务进入 **TARGET_READY**，显示“可规划目标1箱；另1箱尺寸未解，已作为保守现场障碍保留”，规划按钮正常启用。编号属于各自冻结帧，不与前一记录的编号混用。

通过正常“规划所选箱”入口检查后，仍因下箱可能体积与上箱原位载荷包络冲突而拒绝；这次记录的73.927 mm是格体与包络的数学交集，不是实物重叠量，也没有生成候选路径或完整计划。执行按钮未调用，运动/阀门动作0，物理验收NOT_RUN。三类设备和后台CPU检测/分割继续运行，新工作台保持打开。最终保存帧复算另外记录几何恢复0.495 s、模型构建4.889 s、自身过滤器构建1.594 s、场景8.777 s；总观测几何/场景15.78 s，规划入口到搜索结束2.812 s（原位检查0.396 s），未到达PLAN_READY，不能视为成功规划p95。


### 2026-11-19：两箱叠放关系、局部点云包络与脱离路径

针对任务 `67dbcaac6b39429f91ccaa7b98136b4b` 的74.274 mm报告，本轮复用原始RGB-D、原分割及q_capture/q_start，不调用GPU。上箱仍由无尺寸先验的可见双面恢复约168.388×110.938×107.696 mm；下箱的可靠深度支持只给出正面，未声称测出其隐藏厚度。错误阻挡来自把下箱可能体积向上扩入上箱所在区域，而非实物相交的测量结论。

新增显式 `geometry.confirmed_stack_support`：共享示例为 `DISABLED`；本机现场配置根据用户“两箱上下叠放、实际未相交”的说明选择 `USER_CONFIRMED_TWO_CARTON_STACK` 并记录依据。仅在同一冻结帧恰有两个实例、上箱完整边界由RGB-D测得、下箱有可信局部面且接缝深度相符时应用。原记录有1185个接缝对应点。支撑面来自**已测上箱底面与用户确认的叠放结构关系**，不是传感器测出了下箱顶面。缺少这些条件时保留原有未知体积，不推断支撑关系。

下箱所有可能隐藏体积在强制工作范围内继续保留，仅以上述支撑面约束其顶部。工作范围不是箱体末端、该静态大包络不是下箱尺寸，也不用于下箱附着。下箱实例已被支撑体包含的深度点去重；其他实例、未标记物及体外点保留，既有实测支撑处理继续生效。原生检查将既有载荷—支撑物规则推广至同一近水平有向平面：绑定对象ID、目标ID、依据及对象几何顶面，每个载荷角点仍遵守0.4 mm穿入限制。此权限仅随本目标的带载脱离请求使用，不豁免机器人、吸具或其他障碍。

另查出上箱右侧37个未归属深度点距箱体至少8.000 mm；合并后大盒体却给出0.06 mm间隙。近目标细分现在也覆盖小正间隙的合并体，不再只在已经相交时细分。所有原始点、3 mm点云包络余量及2.4 mm对间隙保持；没有用删点或降低间隙制造通过。

新现场帧还定位到恢复器的另一处错误：它用侧面法向确定方向，却只用正面矩形宽度作为载荷宽度。纸板侧面相对正面有约1.6–2.2°倾斜，实际深度点可伸出旧矩形5–7 mm，于是纸箱自身侧面被重新作为障碍。现在保留原正面接触矩形，将所有通过原侧面平面判据的观测点纳入侧向碰撞外包；只扩展、不缩小，不增加密封面积。原记录正面/厚度尺寸仍为168.388×110.938×107.696 mm，带载检查外包为175.212×110.938×107.696 mm；两者分别记录在geometry.json，界面显示“实测外包尺寸”。原生请求逐项核对外包扩展量、接触矩形和相对位置，旧worker明确拒绝。新增倾斜侧面及原生附着测试覆盖这一差别。

保留原接触候选及优先级，原OUTWARD/DIAGONAL_45/LIFT_FIRST之后增加沿箱体近竖直棱边的纯抬升尝试。先用原LIFT_FIRST的50 mm高度，必要时尝试一箱可见垂直高度加10 mm；随后仍单独原生规划带载返回q_start。整段仍是带完整载荷的LIN，新的几何路径必须通过全部最终发送轨迹检查。Python与原生复合流程使用相同目标。原最低0.1倍率仍出现J3速度0.10066 rad/s的保存证据，因此两条流程均增加0.05倍率尝试，速度0.10 rad/s、加速度0.20 rad/s、5 ms周期未改变。

可选 `native_solver_budget_s` 缺省25 s、上限100 s；本机离线对照曾用90 s验证25 s耗尽是否只是搜索不足，仍未找到完整路径，现场入口保留25 s。统一 `planning_deadline_s` 仍优先限制每次请求，搜索耗尽不等于物理无解。这是搜索时间配置，不是运动/监控阈值；增加预算不满足2 s延迟目标。

本机启动入口（本机CPU，已保存的三设备配置，启动不运动）：

```bash
source /opt/ros/humble/setup.bash
.venv/bin/python -m unloading_sim.workbench.single_carton.ui \
  --config outputs/workbench/single_carton.prior_free_cpu.20261119.json
```

现场配置增量：

```json
{
  "geometry": {
    "confirmed_stack_support": {
      "mode": "USER_CONFIRMED_TWO_CARTON_STACK",
      "basis": "USER_FIELD_CONFIRMATION_2026_11_19_TWO_DIFFERENT_CARTONS_STACKED_LOWER_SUPPORTS_UPPER_NO_OCCLUSION_CURRENT_RGBD_ONLY"
    }
  },
  "native_solver_budget_s": 25.0
}
```

只合并这些字段，保留原geometry中的无先验策略及其他配置。新现场仍须新冻结观测，旧回放不签发执行许可。正常流程为三设备数据有效→准备观测→规划所选上箱→查看完整轨迹→操作者点击执行单箱；失败/停止/关闭继续保持可能持箱的真空。四段完整规划、实际抓放与性能结果见[本轮证据](evidence/realtime_20261119_stack_geometry/report.json)，离线结果不替代实机验收。

合并前基线：上述实现以 `265b29f` 为源。保存双箱帧完整复算32个候选，21个通过终态筛选，仍未得到四段完整计划；225.17 s结束，10个候选为原生搜索预算耗尽，22个候选有明确拒绝记录。执行许可0、实机动作0。新工作台任务 `22424c791df4426cb0e26bc86efd9800` 的本次画面未恢复完整上箱，保留接触面后停止，未自动替换冻结图像。提交前发现origin新增5个提交至 `035b388`，涉及实测/外包分离、邻箱阴影、承载能力、起点/时效与现场CAD；最终交付以合并后的验证为准，下面的后续段落覆盖冲突实现。

## 2026-11-19 起点核对与冻结计划有效期（步骤 1）

从最新 `265b29f` 开始，在隔离工作树实现。示例恢复 ENABLED，采用用户给定的 0.02°（静止抖动最大 0.006°）；缺省仍为 0.01°。Cycle 与 Supervisor 使用同源策略，首段包摘要包含策略。非续接起点始终受 0.5° 硬上限约束，关闭核对也不能豁免。续接保持既有到达判据。

120 s 从冻结曝光的主机单调接收时刻计时，最终启动屏障超时返回 `PLAN_EXPIRED_REPLAN`，作废许可；界面显示剩余秒数。现场只能收紧本轮批准的参数。执行锁、腕部限制、姿态偏好、工具预留间隙及设备阈值未改。

既有 Humble 隔离环境构建安装通过，optimized/reference 间隙检查通过；原生组件检查通过（491 个最终发送状态，仅离线检查），配置静态检查通过。定向集合首次 630 通过、4 失败；补齐并核验快照/LFS 资源后复测修复 3 项，剩余尺寸先验回归在未修改的 `265b29f` 上同样失败，未掩盖。最终改动策略回归 47 通过；本步新增 12 个测试。完整集合合并结果为 633 通过、1 个既有失败，并非全绿。

证据见 [report.json](evidence/20261119_start_expiry/report.json)。远程检测器私有 SSH 参数未写入共享示例；静态检查使用被忽略的本地检测器开发配置。设备连接、运动、阀门写入和物理验收全部 `NOT_RUN`。未验证现场执行效果。用户尚未提供真实 STEP，后续完成步骤 5 合成检查后等待真实文件，连续作业入口本轮不实现。

## 2026-11-19 实测箱体与保守碰撞包络（步骤 2）

`measured_box` 保留原始实测面、侧面、尺寸及位姿，用于接触候选、点归属和显示；顶层 `size_m/pose/corners_m` 与 `collision_envelope` 一致，用于原位、附着、带载路径和释放检查。目标点归属继续使用原有余量，并排除其他检测掩码，不能用放大的包络吸收邻物。质量采用配置值，惯量采用实测尺寸的均匀箱体估计，重心偏移明确表达在包络坐标中。它不是实测质量分布。

边界证据写入 `uncertainty`。直接深度边界采用 1 个像素足迹与 3 mm 深度噪声项；缺失边界采用用户给定的最长边 0.40 m 上界。该包络是多个可能箱体的并集外包络，可能大于单个箱体的 0.40 m 边长。108 个独立光线投射真值组合全部包含真值，详细数值见 [synthetic-sweep.json](evidence/20261119_measured_envelope/synthetic-sweep.json)。

| 轮廓深度缺失 | 组合数 | 完整包含 | 最大单边外扩 |
|---|---:|---:|---:|
| 0 像素 | 27 | 27 | 11.03 mm |
| 1 像素 | 27 | 27 | 347.55 mm |
| 2 像素 | 27 | 27 | 347.42 mm |
| 3 像素 | 27 | 27 | 347.12 mm |

无缺失的 27 组均有边超过 6 mm：斜视侧面的一个像素跨越更大的深度，加上噪声项与有噪观测极值，不能统一截断为 6 mm。缺失边界的大包络可能阻止规划，这是缺少边界证据的结果。常量仅由本次合成扫描校核，尚未完成现场深度误差标定。

叠箱夹具中，上箱底面止于实测支撑平面（世界高度 −0.09 m），穿入量为 0。当前包络采用 OBB；若实测支撑面不与其面平行，会拒绝并记录 `MEASURED_SUPPORT_REQUIRES_CLIPPED_ENVELOPE`，尚未实现任意倾角载荷的多面体裁剪。原生接触判据独立绑定实测面，碰撞体保持完整包络，既有密封和唇部穿入阈值不变。

重建安装、optimized/reference、原生组件和配置静态检查均通过。本地数值检查 123 通过；远程完整集合首次 745 通过、2 失败，更新实测尺寸语义的旧断言后相关 120 项复测通过。合并为 746 通过、1 个步骤 1 已记录的基线失败。见 [report.json](evidence/20261119_measured_envelope/report.json)。设备连接、运动、阀门写入、物理验收全部 `NOT_RUN`。

## 2026-11-19 未恢复邻箱的有限阴影与范围外检测（步骤 3）

无先验策略的邻箱深度改用用户配置的 `geometry.max_carton_extent_m=0.40`，不继承历史箱型。去掉目标归属点、机器人自身点及深度飞点后，沿相机视线向后延伸为 `neighbor_shadow`。用户清空未知空间的确认不能清除这层障碍；OCCUPIED 保留相同区域的占用并记录 `unresolved_neighbor_extrusion`。阴影与目标和已证实的机器人凸实体相交时，使用半空间裁剪保留所有外侧体积，不删除整个相交体素，也不添加碰撞豁免。

完整保守包络的上箱可以进入 `TARGET_READY`，未恢复下箱仅作障碍，实测面和密封候选继续保存；后续原位和带载路径仍可能被阴影拒绝。`GEOMETRY_UNRESOLVED` 仅表示没有任何完整目标。缺少有效深度、不能建模的邻物仍会在规划场景审计中拒绝，不会静默当作空闲。

检测的全部有效深度点位于工作范围之外时标记 `OUTSIDE_WORKSPACE_IGNORED`，不构建障碍且不阻止范围内目标；6 面工作范围边界保留。合成的上下箱、范围外误检、目标裁剪和机器人裁剪均通过。原生两种间隙检查、491 状态组件和配置检查通过；完整定向集合 749 通过、1 个既有失败，额外机器人裁剪加入后 4 项阴影复测通过，合并为 750 通过、1 个既有失败。证据见 [report.json](evidence/20261119_neighbor_shadows/report.json)。

本节更新算法结论，没有重新使用设备或执行现场回放；当前现场是否可以生成完整路径仍未验证。连接、运动、阀门写入与物理验收全部 `NOT_RUN`。步骤 7 中与本节直接相关的历史记录归位和 UNKNOWN 命令修正已完成；连续作业与释放提示仍待后续步骤。

## 2026-11-19 吸附持力预筛与发送状态复核（步骤 4）

按每个预计密封杯的原始 CAD 环内多边形面积计算吸力，被动未密封杯贡献为零。设计压差读取既有 `vacuum.hold_below_kpa`（−30 kPa），摩擦系数 0.5、安全系数 2、有效面积系数 0.8；依据是“工程估计，待现场拉脱试验标定”，现场只可收紧。分别检查实测箱体中心和碰撞包络中心，取法向、切向、线性分配剥离力矩的最不利值。

规划前按 1 g 筛选；不足者在原生预检之前记为 `HOLDING_CAPACITY_INSUFFICIENT`，计入已搜索候选。CLEAR 候选先按 ≥2、≥1.5、≥1 的裕度分档，再用原有姿态排序。C++ 校验分档与 Python 一致，原生复合路径没有另外的跨候选排序。规划后对 detach/return 全部发送状态的实际 FK 重心位置作时间差分，同时保留实际接触位姿的静态复核；失败即拒绝该候选，不发放许可。

典型合成工况：每杯 CAD 面积 0.00132749 m²，每杯设计吸力 31.8598 N。2 kg、100 mm 深箱、6 杯竖直侧吸时，总吸力 191.1588 N、切向重力 19.6133 N、切向裕度 2.4366、剥离裕度 2.19294；最不利杯拉力 7.2642 N，允许值 15.9299 N。1 杯既不满足切向要求，也无法平衡该偏心力矩，拒绝。水平面 6 杯的最小裕度为 4.8732。完整数值见 [candidates.json](evidence/20261119_holding_capacity/candidates.json)。

“上移 60 mm”测试采用用户于 2026-11-19 明确确认的“带法向加速度的竖直侧吸”工况。现有合成夹具使用 217 mm 深箱、0.2 m/s² 法向加速度：移位前剥离裕度 1.00631，移位后 0.99514，后者拒绝。这两个数值是接近持力极限的合成测试设置，不是现场测量或用户另行指定的数值。本次确认与已测试工况一致，仅补记依据，保留原测试结果。严格竖直侧面仅受重力时，沿重力方向平移不会改变力矩；另有回归确认这一事实，没有伪造静态上移导致剥离的结论。

本步构建安装、两种间隙检查、491 状态原生组件与配置检查均通过；定向 pytest 为 770 通过、1 个已在 `265b29f` 复现的基线失败。持力与规划定向复测 70 通过，本步新增 20 个测试，包含 Python/C++ 分档一致性。证据见 [report.json](evidence/20261119_holding_capacity/report.json)。所有数值均为工程估计和合成/假 IO 检查，未做现场拉脱标定、压力实测、实际运动或阀门写入，物理验收 `NOT_RUN`。本步不改变 12 杯几何、控制拓扑、密封规则、715 个碰撞实体或任何原有设备阈值。

## 2026-11-19 现场 layout STEP 静态层（步骤 5，等待真实 STEP）

用户确认真实现场 STEP 尚未提供。本步完成转换器、静态层接入及合成测试后停止，状态为 `WAITING_FOR_REAL_STEP`；没有使用演示或历史仿真布局替代。共享配置的 `site_layout` 保持 `null`，不会自动导入任何布局。

将后续真实文件放入被忽略的 `assets/layout/raw/`，在现有 OCP 环境中运行 `python tools/convert_site_layout.py`。只接受一个 `.step/.stp` 文件；零文件明确等待，多文件报错。沿用现有毫米单位白名单、XCAF 装配遍历和 SHA-256 约定，保留名称、装配实例和层级。输出位于被忽略的 `assets/layout/derived/<源哈希前16位>/`，其中 `site-layout.json` 是加载入口。每个零件保留显示网格；碰撞体使用解析 BRep 的保守 AABB，包含曲面真实极值，不依赖内接三角网格的凸包外缘。源文件和全部派生网格都参与哈希核验与计划输入绑定。

真实 `site_layout` 配置必须明确提供 `manifest`、`T_base_layout`、`transform_basis`、`excluded_part_ids`、`exclusion_basis`、`association_distance_m` 和 `association_basis`。机器人、工具、相机/支架的重复件及纸箱/货物等可移动件，需要根据真实零件清单显式排除；代码不会根据零件名猜测。其余零件全部保留为 `site_layout_cad`，依据固定标明 `CAD_DESIGN_GEOMETRY_NOT_FIELD_MEASUREMENT`。当前缺少真实变换、排除清单及点关联距离，未用历史仿真值填充。

冻结 RGB-D 的有效静态点剔除检测掩码与机器人自身点后，与 CAD 显示三角面的精确距离进行关联。非空关联点必须同时满足 RMS ≤5 mm、p95 ≤10 mm；超限或没有关联点返回 `LAYOUT_REGISTRATION_MISMATCH`。配准结果绑定源/派生哈希、变换、排除清单与配准参数，规划入口重新核对这些身份。本步保留全部 RGB-D 障碍，不做 layout 深度去重，因此没有通过宽松去重删除实测障碍。

路径搜索前，在原生 worker 中检查 `q_start` 与完整静态场景；没有接触豁免或附着载荷。合成远处 CAD 障碍通过，合成障碍与真实模型工具相交时返回 `START_POSE_COLLIDES_WITH_LAYOUT`，碰撞对记录为 `part_000/site_layout_synthetic_intersects_tool`，未发放运动许可。该门禁与步骤 1 的关节起点误差门同时存在。原生证据见 [native-layout-start.json](evidence/20261119_site_layout/native-layout-start.json)，它仅是合成离线检查，不是现场布局验收。

本地使用既有 OCP 7.9.3.1 缓存，12 项合成 CAD/配准测试通过，包括曲面包络、单位、装配、排除、哈希、RMS/p95、零文件/多文件和保留实测障碍。远程 Linux 假 IO 起点门禁 3 项通过。完整定向集合 776 通过、1 个既有基线失败、9 项因远程没有 OCP 而跳过；这 9 项已在上述本地检查中全部通过，跨环境去重后为 785 通过、1 个基线失败。optimized/reference、491 状态原生组件和当前配置静态检查均通过。未安装或升级环境。证据见 [report.json](evidence/20261119_site_layout/report.json)。

步骤 6 的会话级增量场景没有实现，`scene_max_age_s=300` 仅预留配置并校验不可放宽，尚未用于跨周期场景。因此增量/完整构建计时比较为 `NOT_RUN`，没有编造加速比。按本步停止条件，步骤 7 的释放位无支撑提示尚未实现；相关历史文档归位和 UNKNOWN 命令修正已随步骤 3 完成。连续作业入口本轮不实现。

真实 STEP 导入、现场 RGB-D 配准、实际布局起点碰撞、完整现场路径、现场深度误差与持力标定、任意倾斜支撑的载荷多面体裁剪均未验证或未完成。设备连接、运动、阀门写入及物理验收全部 `NOT_RUN`。等待真实 STEP 后再继续，不更改原有校准证据状态。

## 2026-11-19 叠箱恢复与最新五项更新的合并验证

保留本地 `63a77f1` 和 GitHub `035b388` 及其前四项更新。以下是合并后的行为，覆盖前面“实测外包尺寸”的合并前描述。原始标定、现场记录、模型资产、起点/时效门禁、承载估算和现场 CAD 入口均保留。本次继续使用当前 RGB-D；`site_layout=null`，没有导入仿真现场，也没有生成或假填真实 STEP。

`measured_box` 保存原可见面/侧面尺寸；`observed_side_geometry` 单独包含所有通过原侧面平面判据的侧面点，用于点归属，解决纸箱自身侧面被重新加入障碍的问题。它不增加接触面或密封面积，也不替代带载碰撞几何。带载检查始终使用顶层 `collision_envelope`，包含最新提交要求的完整边界不确定性。旧记录的侧向扩展格式仍有独立原生绑定检查，新记录使用最新 `measured_box` 绑定。

合并复算还发现：直接将 SAM 内所有非零深度用于尺寸极值，会把少量远背景/立体匹配离群值纳入箱体，将保存上箱放大至约 2.216 m。现在仅用原恢复器已经接受的同帧可见平面及原 2 mm 残差提取尺寸证据；未通过的深度不据此变成自由空间，仍经过现场障碍处理。保存双箱帧有 42,308 个受平面支持的深度点，2,600 个离面值不参与尺寸极值；新增带远背景污染的独立箱体真值回归仍要求完整真值包含。

本帧的可见面/侧面尺寸约 **168.388×110.938×107.696 mm**；完整可能体积外包仍为 **408.064×407.545×117.965 mm**。后者不是实物尺寸：左侧与底部缺少直接相邻背景深度证据，保留批准的最大边长约束。单独检查原有短缺深度带证据可找到上下边的有限区间，但不能把区间中点当作精确箱边或据此扩大支撑接触权限。不能将正确的 RGB 分割直接当作深度边界已测准。

明确的叠放关系仍可约束具有精确上箱底面的记录及合成测试；本次新的 `MEASURED_BOUNDARY_INTERVALS` 包络不满足这项条件，记录 `NOT_APPLIED`，不会用名义底面裁掉不确定体积。下箱无需先测出完整尺寸，其可见障碍及最多 0.40 m 的相机射线阴影继续保留。当前场景包含 612 个观测体、31 个邻物阴影体和 6 个工作范围边界。原位包络冲突仍阻止本帧下发运动；这不证明两只实箱相交，也不证明每个几何假设都无解。原位检查和预算报告已统一识别 `MEASURED_BOUNDARY_INTERVALS`、有限假设与邻物阴影，记录几何未解、路径未搜索，避免重新显示“所有候选均不可行”。

当前可见接触面单独生成 32 个候选，按保留的 2 kg 配置、CAD 密封面积及新增承载估算，有 9 个通过静态检查，最多使用 6 个预期密封杯。该结果不是拉脱试验，也不是完整路径通过。未改变 12 杯共阀/被动止回语义、压力门槛、715 个碰撞实体、2.4 mm 对间隙、40 mm 工具/机器人预留或运动限值。

启动仍使用上面的本机 CPU 命令及 `outputs/workbench/single_carton.prior_free_cpu.20261119.json`。三设备状态有效后，点击“准备观测 / 锁定起始点”，查看同帧的实测尺寸和碰撞包络，再点击“规划所选箱”。只有新任务产生四段完整计划、最终审查通过且尚未过期，才进入操作者执行步骤；保存帧离线回放不产生执行许可。下箱尺寸未测全本身不再是全场景拒绝条件。当前双箱记录仍没有完整可执行计划，真实抓放验收 **NOT_RUN**，2 s `PLAN_READY` 目标未达成；不能把软件回归或较快的拒绝计作达标。

合并后的定向测试、原生检查、原帧复算和本机启动状态以 [merged-report.json](evidence/realtime_20261119_stack_geometry/merged-report.json) 为准。该文件与合并前 [report.json](evidence/realtime_20261119_stack_geometry/report.json) 分开保留，避免用旧版成功的局部检查替代当前版本结论。

合并后本机新启动的三设备通信和数据均有效。新任务 `045e08d158a64bef9a45d89987c53df1`（RGB 1896 / depth 1893）检测到两箱，但两者都仅得到一个可信平面。上箱 SAM 内 48,309 个像素中 19,591 个有有效深度；人工在图像中选取的侧面诊断小区（389 < x < 418，203 < y < 328，与上箱掩码相交）有 3,330 个像素，仅 135 个有效深度。这是本帧诊断，不是新的算法阈值，也不表示 RGB 中看不到侧面。四个面内方向的额外离线诊断都未找到完整深度支持的 CAD 密封轮廓，排除了“仅交换接触轴即可通过”的猜测；生产接触方向未改。相机发射器启用、交替发射关闭，原曝光/增益/激光设置仅做只读查询，没有写入设置。新任务未发起规划或执行，工作台保留当前观测。当前还存在实际密封覆盖证据不足，不能仅把隐藏尺寸未知作为失败原因；详细诊断在 `merged-report.json` 的 `latest_live.depth_diagnostic`。

## 2026-11-19 深度空洞邻域修复与 USB 3.x 恢复

局部深度连续性检查原来将缺失深度当成 0 m，导致有效点旁的空洞被误判为深度跳变。现在仅用真实有效返回计算邻域最大/最小深度，空洞仍为空洞，实例外的真实深度跳变仍参与检查。保留原 12 mm 跳变阈值、2 mm 平面残差、2.5 mm 点支持半径和全部 CAD 密封轮廓/边缘带检查；新增实际 CAD 环下 9 mm 缺测区域回归，确认不会把该区域补成可密封面。

相机状态现在显示 SDK 实际读取的 USB 模式；采集异常保留设备序列号、请求的分辨率/帧率及原始原因。USB 模式用于诊断，不作为单独拒绝条件，也不会触发降分辨率或降帧率。首次两次改线后仍枚举为 USB 2.1，原参数连续等待 15 秒无帧，分流诊断偶发帧且重复深度帧号。后续现场重新连接成功枚举为 USB 3.2、总线 5000M；640×480@30fps 连续取得 120 帧，预热后 90 帧实测 **29.976 fps**，本次成功测试没有写相机选项。

此前临时激光功率诊断已恢复原值 150 mW，第一次比较与旧工作台关闭过程重叠，不能用于判断功率效果；独占重试也超时。一次相机复位前后高级设置内容一致。未更改外参文件或其历史状态。所有诊断均未调用机械臂运动或气路命令。

启动本机 CPU 入口仍为：

```bash
source /opt/ros/humble/setup.bash
.venv/bin/python -m unloading_sim.workbench.single_carton.ui \
  --config outputs/workbench/single_carton.prior_free_cpu.20261119.json
```

三设备数据有效后，点击“准备观测 / 锁定起始点”；新冻结数据生成完整计划后，才进入操作者执行步骤。重新连接后的任务 `d6d985f17e6f4b6b84eaffb71c5da66b` 使用 RGB 528 / depth 494，时间戳差 0.0171 ms，锁定当时实测关节。上箱可见面生成 32 个接触候选；当前 SAM 上箱掩码还包含下箱，另有独立下箱检测，恢复器明确报告混合实例。离线去除同帧重复掩码的诊断得到约 170.609×109.793×111.211 mm，但完整碰撞包络仍为 407.913×407.585×122.022 mm；该诊断没有修改原始记录或产生执行许可。实例归属、边界不确定性与完整带载路径尚未解决，真实抓放 **NOT_RUN**，不能将相机恢复当作完整流程通过。

本步定向集合 834 通过、9 跳过；相机诊断和最终修改模块复测 87 通过。按当前 848 个测试节点合并为 **839 通过、9 跳过、0 未覆盖、0 失败**，这是基础全套与修改模块复测的合并结果。9 项跳过来自本环境缺少可选 OCP。`m710_clearance_test optimized/reference` 与 ECO65 原生组件检查通过，后者检查 491 个发送状态。完整计划、物理执行、现场持力与深度误差标定均未验收，2 s `PLAN_READY` 指标未达成。原始结果及源文件哈希见 [本步证据](evidence/realtime_20261119_depth_and_usb/report.json)。

## 2026-11-19 重叠实例、同帧边界约束及用户指定 5 mm 间隙

仅当原始掩码被既有检查判为混合邻箱时，才利用同帧独立的较小嵌套实例掩码重试平面拟合。原始掩码继续用于碰撞包络边界证据，原始深度、下箱检测和现场障碍均保留。排除于拟合的像素不被标记为空间已清空。新增回归覆盖叠箱、非嵌套检测、同物重复检测、原始区域保留及非法缩小包络证据的拒绝。

对于已有方向的矩形可见面，只要同帧深度在另一轴已观测跨度内证明某条射线的面位置为空，就可以约束该侧边界，不必要求整圈掩码外缘都恰好有深度。保留既有 6 mm 自由空间余量、2 像素保护带及原像素/3 mm 深度噪声外扩；前景遮挡、无深度和画外像素不提供证据。108 组独立光线投射真值包容回归继续通过。

本轮用户指令“取消碰撞包络40mm，将其设置为5mm”对应现有工具/机器人预留字段，已改为 0.005 m 并保存原依据。已重启本机 CPU 工作台应用该值，三设备数据有效。原生假几何确认 4.9 mm 拒绝、5.1 mm 通过；原 40 mm 条件另作历史回归保留。没有修改实体、固定装配对、箱体体积、密封、压力或运动限值，也未发送运动/阀门命令。

保存 USB3 帧复算得到上箱约 **170.609×109.793×111.211 mm**，包络为 **407.913×125.744×122.022 mm**；上下方向的无依据放大已由同帧自由射线约束缩小，左侧仍无充分证据。规划入口仍发现与 `rgbd_observed_5_15_12_s1` 的模型包络重叠 **21.290 mm**，未搜索路径，不表示实物相交。用户随后要求忽略上箱附近的点云伪障碍，这项排除尚未计入本节复算，另行记录其范围与依据。

完整定向集合 **851 通过、9 跳过**（383.84 s）；数值/间隙定向组 159 通过，属于前述集合的子集。两种原生间隙入口及 491 状态组件检查通过。物理 ECO65 使用显式凸体工作区；新增物理 5 mm 用例通过该规定检查器运行，历史 reference 检查仍保留。原始失败日志和修正说明见 [本步证据](evidence/realtime_20261119_nested_bounds_5mm/report.json)。完整现场路径、实机抓放、2 s 完整规划目标均未通过，物理验收 **NOT_RUN**。

## 2026-11-19 用户指定的本次上箱点云清单

用户在解释原有 6 cm 邻域后，选择“仅本次报错的上箱伪点云清单”。当前配置不采用 6 cm 忽略范围；`NEAR_TARGET_M=0.06` 仍只用于已有近目标细分和支撑查找。新排除清单复制任务 `d6d985f17e6f4b6b84eaffb71c5da66b`、观测 `80078bf9-a465-454b-bc26-7a905ebc3656` 在 5 mm 工具间隙复算中报告的 **53 个 observed 点云体**，保存原 ID、base_link 位姿、原尺寸及失败/场景/几何文件 SHA-256。清单不会随新帧、目标移动、体素重编号或后续失败自动增加、平移或外扩。

仅排除这些原始 OBB 内尚未归属的有效点。其他实例掩码、实测上箱底部及既有 4 mm 支撑保护带以下的点、既有支撑平面噪声窗口全部保留。较高实例未恢复、上箱身份不明确或上箱实测中心已离开参考实测箱体范围时，清单不应用；工作台显示原因。清单只影响场景中的点云，原始 RGB-D、分割、密封点支持、实测尺寸、完整不确定性包络、邻箱阴影、固定几何、工作范围与机器人/吸具实体均保留。

启用字段为 `USER_CONFIRMED_NAMED_LIST`，需非空现场依据及清单 SHA-256；缺省和显式 `KEEP` 均不排除点。清单文件进入配置加载、规划及执行前的源文件绑定；文件被改动后，旧计划不能继续使用。每次 `site-scene.json` 记录来源观测、清单哈希、逐项命中/新增排除数、最终排除掩码哈希和世界范围。记录的依据为 `USER_FIELD_CONFIRMATION_NOT_SENSOR_FREE_SPACE`，不改写为传感器证实空旷。

同帧复算排除 **229 个点**，observed 障碍体从 **182 降至 167**；91 个邻箱阴影、1 个观测支撑和 6 个工作范围边界逐项不变，几何及原始观测/掩码不变。最大原位包络冲突从 21.290 mm 降至 **9.699 mm**，仍有 38 个观测体与上箱保守包络相交，未搜索候选或路径。首项 `rgbd_observed_5_16_9_s26` 的原始范围包含上下箱交界像素：190 个有效返回中 106 个位于下箱掩码，131 个在支撑保护高度以下（统计可重叠）。不能把整个清单对象直接删掉而抹去这些证据，也不把保守模型相交称为实箱穿透。

另用用户随后保存的任务 `bb81d99e52bc4c8d93b41ba6d9c6c3a6` 独立复算，固定清单在该帧没有可排除点。上箱实测约 169.453×110.782×109.315 mm，但深度方向边界证据缺失，完整包络约 407.924×126.177×408.060 mm，原位检查首先与工作范围边界相交 202.699 mm。没有为新失败扩充清单、减小完整载荷或改动工作范围。两次保存帧复算均为离线，不产生运动许可；未使用 GPU。

现场使用方式：正常结束无持箱的旧会话，运行上述本机 CPU 启动命令；三设备数据有效后点击“准备观测 / 锁定起始点”，在任务详情核对清单应用状态和排除数，再点击“规划所选箱”。清单不允许复用旧观察或旧计划。完整四段计划与最终审查仍是执行前提，真实运动只由操作者点击“执行单箱”启动。改变现场摆放后需要重新审视这份固定清单，不能将其作为通用过滤器。

定向回归、原生检查及当前启动状态详见 [本次证据](evidence/realtime_20261119_named_artifacts/report.json)。完整现场路径与真实抓取—带载返回—释放仍未通过，物理验收 **NOT_RUN**；25.02 s 的离线观测重建和 0.44 s 的原位拒绝不能算作 2 s 完整规划目标达成。

本步完整定向集合 **883 通过、9 跳过**（408.23 s），随后补齐支撑噪声带用例的定向组 **33 通过**；按节点去重合计 **884 通过、9 跳过、0 失败**。9 项跳过仍为可选 OCP 缺失。optimized/reference 与 491 状态 ECO65 原生组件均通过；现场配置静态检查无问题。源代码提交后已正常结束无持箱旧会话并启动本机 CPU 入口，D435i（USB 3.2）、机械臂及真空均显示数据有效，工作台待机、无有效计划。本次重启未点击准备或执行，没有运动/阀门写入。

## 2026-11-19 上箱正面吸取的独立检查（未执行）

针对用户“先忽略箱体几何是否准确、直接吸上箱正面”的请求，对最新冻结任务 `6e13d059fc1443f2ae1c8c56962d21fe` 做只读诊断，不改变生产配置或运动许可。已观测正面约 169.473×110.585 mm，法向在 base_link 下为 `[0.983373, -0.181491, -0.006181]`。原候选器得到 32 个通过实际 CAD 密封轮廓及所有允许接触唇部检查的候选，最多 6 个杯预期密封；这是几何证据，不是实际吸附试验。正面候选不依赖整箱唯一精确尺寸。

独立检查未上抬、上抬 40 mm、50 mm 三个六杯候选。每个接近位得到 4 个逆解，按现有顺序检查前三支均通过静态碰撞；每个接触位得到 5 个逆解，前三支均未通过。较优分支的刚性杯芯 `part_002_rigid` 与目标碰撞包络模型间隙约 **0.669 mm**，低于保留的 2.4 mm 对间隙；另一分支出现 `link_3` 与已建模支架相交。所有查询保留原场景、715 个实体和完整箱体包络，没有执行轨迹搜索或动作。

原位完整包络仍与 `site_boundary_0_0` 相交约 202.491 mm。持力工程估算在完整包络重心条件下，32 个候选均未通过；上述六杯候选最小余量约 0.543。仅作为离线敏感性对照，把重心换为未经本轮完整体积验证的名义箱体中心，余量约为 1.925–1.927；该对照不进入碰撞世界、附着模型或任何执行许可，不能据此声称实际吸力不足或已证明能够安全带载。

本次明确区分“正面密封候选成立”“接近终态静态可行”“接触与完整带载路径已验证”。后两者没有得到完整通过，未以忽略几何误差的方式放行真实抓放。源记录哈希不变，无机器人运动、阀门命令或许可发放；物理验收 **NOT_RUN**。未改代码或配置，未重复运行无关回归；18 次原生静态查询及 FK 误差检查见 [本次诊断](evidence/realtime_20261119_front_face_check/report.json)。

## 2026-11-19 当前阻塞的同源三维可视化

针对“现在到底卡在哪”，新增只读导出工具 `tools/visualize_current_carton_blockers.py`。使用上节任务 `6e13d059fc1443f2ae1c8c56962d21fe` 的冻结 RGB-D、同帧掩码、实测 q_start/q_capture、几何、场景和 18 条原生静态查询，不重新推理、规划或连接设备。导出前后核对源文件哈希、原生模型身份、目标、查询姿态和原始碰撞世界。机器人、吸具及 link_1 支架使用当前真实硬件模型，保留 715 个碰撞实体和 12 个吸盘；未加载仿真环境。显示开关只隐藏显示，不能修改检查记录或发放许可。

第一阻塞仍发生在完整路径搜索之前。可见面/侧面拟合箱体约 **169.473×110.585×111.685 mm**，完整保守包络为 **407.903×123.771×408.059 mm**。面内 −u 与背面缺少边界证据，恢复器使用 `MISSING_BOUNDARY_MAXIMUM_EXTENT`；0.40 m 上界不是实测箱型。包络最小 X 为 −1.002491 m，越过配置 X≥−0.800 m 边界 **202.491 mm**。红色 `site_boundary_0_0` 是工作范围配置，不是实际墙面；该模型越界不能解释为两只实箱相交。其余现场对象仍可开启显示，首项拒绝也不代表其他 42 项包络相交已经消除。

独立接触诊断现在能显示经过验证的源 CAD 顶点与包络面点对。候选 #0 的第一支接触逆解中，刚性杯芯顶点距拟合观测平面 **6.696893 mm**，包络前界向外扩 **6.027591 mm**，两者差 **0.669302 mm**，与原生记录吻合。点对只有在投影落入真实包络面、独立距离与原生距离误差≤1 µm 时才显示；否则仅高亮碰撞对，不由距离标量编造最近点。三候选的第一/第三支共六个点对满足条件。这是模型位置关系，不是实物间距测量，也不证明实物已碰撞。

页面的四个视图分别展示包络越界、接触间隙、另一支逆解的连杆/支架相交及持力估算对重心假设的敏感性。离散姿态选择限于冻结起点和已保存的接近/接触状态，不插值出未经验证的路径。原生相交返回 −1 明确显示为状态码，不解释为穿入深度。持力余量 0.543 与约 1.926 的对照沿用上节估算，后者仍是未认证的名义重心假设，不进入生产规划。吸具/机器人 5 mm 与刚性杯芯/箱体 2.4 mm 两种间隙分别标注。

本机生成与打开方式（输出目录须未存在）：

```bash
.venv-workbench/bin/python tools/visualize_current_carton_blockers.py \
  --record outputs/single_carton/6e13d059fc1443f2ae1c8c56962d21fe \
  --diagnostic outputs/front-face-check-20261119-6e13d059 \
  --config outputs/workbench/single_carton.prior_free_cpu.20261119.json \
  --output outputs/current-carton-blockers-export
.venv-workbench/bin/python tools/open_eco65_diagnostic_viewer.py \
  outputs/current-carton-blockers-export/index.html
```

已导出的本机文件位于 `outputs/field-current-blockers-20261119-6e13d059-v6/`：`index.html` 为无需服务器的交互页面，`overview.png` 为四图概览。左上四个按钮切换问题；“接触间隙”内可勾选“只显示冲突对”放大点对；“全景”恢复机器人全景。页面只读，使用保存帧，不能替代最新现场观测。

浏览器定向检查覆盖独立 FK 一致性、18 个保存姿态、源数据不变、715 实体/12 杯保留、显示开关、同帧图像、状态切换及稳定布局；数值回归覆盖点对证明与拒绝不符证据。检查结果见 [本次可视化证据](evidence/realtime_20261119_blocker_viewer/report.json)。完整路径、发送前审查、真实吸附与抓放均 **NOT_RUN**；本次未修改任何生产门禁或阈值，未调用运动或阀门接口。

本步完整定向集合 **890 通过、9 跳过、0 失败**（498.71 s）；其中包含 6 项点对验证回归。9 项跳过仍为可选 OCP 缺失。35 项浏览器检查全部通过，浏览器与独立 Python FK 的最大矩阵误差为 3.33×10⁻¹⁶；四个视图及概览 PNG 均经过渲染检查。optimized/reference 与 491 状态 ECO65 原生组件检查通过。首次定向运行在最终汇总前以 143 退出，未计作通过；随后完整重跑取得上述结果。物理验收仍为 **NOT_RUN**。

## 2026-11-19 箱体几何恢复鲁棒性与共面接缝策略

用户 2026-11-19 20:41 决定：共面接缝可在显式策略下采信“掩码边界与强 RGB 边缘重合”，误差界 ±5 mm；相机安装位置不变；其余修改按实施方意见。随后用户明确由本会话（而非其他会话）完成。全程离线：未连接设备、未重新推理、未使用 GPU，没有运动或阀门命令，物理验收 **NOT_RUN**。

### 修改内容

- **P0-A 倾斜支撑面**：实测支撑面允许 ≤5° 倾斜（与 `observed_support_plane` 一致）。保守裁剪使新底面的最高点位于支撑面高度再向下一个支撑高度稳健 σ（MAD）处，不移除支撑面以上的体积；倾斜落差加该余量超出既有支撑噪声窗口 max(4 mm, 4σ) 时不裁剪，记录原因。`site_scene._support_below` 与 `planner.detach_supports` 继续以包络最低点绑定 0.4 mm 规则。
- **P0-B 角点不能代证边界**：直接深度边界的证据像素必须在另外两轴的实测范围内（各减 pad，与自由射线条带规则一致），并且至少 10 像素、沿边覆盖 ≥15 mm。
- **P1-C 第二平面**：取消 4% 相对比例，改为全分辨率支撑 ≥300 像素、RMS ≤ 残差，且与正面在交线 4 mm 内有 ≥20 mm 连续共同支撑；不合格的候选记录后继续搜索。顶面与侧面都可作厚度来源。
- **P1-D 厚度**：只用与“正面—侧面交线”图像连通的侧面片，按 5 mm 行取远端，再取 95% 分位；排除点数写入证据。
- **P1-E 厚度方向自由射线**：对每个已接受的可见平面（正面、侧面、顶面）应用同一自由射线与条带规则，背侧边可由侧面远端约束；前景、无返回和画外像素不提供证据。
- **P1-F 共面延续**：Canny 边缘改为在掩码边界两侧 ±3 px 带内统计，仍要求 70% 覆盖。
- **P1-G 嵌套实例**：较小检测掩码 ≥95% 落在本掩码内时一律先用差集拟合，原掩码只作包络证据；检测层 NMS 丢弃“含两个及以上子框、并集覆盖 ≥60%”的整垛框并记录，只含一个子框时保留。远程 GPU 检测每次连接都会上传当前 `hf_detector_core.py`，工作台重启后生效。
- **P1-H 叠箱支撑**：接受 `MEASURED_BOUNDARY_INTERVALS` 包络；实例计数在去重、整垛掩码识别与 `OUTSIDE_WORKSPACE` 忽略之后进行；支撑面取上箱实测底面、下箱可见面 99.5% 顶部（排除上箱掩码）和接缝线减误差界中的最低者；估计相差超过 15 mm 不应用。上箱包络底面在点归属之前就地设到该面，规划器的 0.4 mm 绑定随之成立。
- **共面接缝策略**：`geometry.coplanar_seam_policy={mode,uncertainty_m,basis}`。详见下节。
- **缺边诊断**：每条仍为缺边的边记录外侧分类（共面延续 / 无效深度带 / 前景遮挡 / 画面边缘 / 贴检测框边 / 无 RGB 边缘 / 其他），任务详情显示六条边的方法与分类。

未改变：2.4 mm 对间隙、5 mm 工具/机器人间隙、1 mm 原位重叠阈值、0.4 mm 支撑穿入、0.40 m 最大边长、6 mm 自由余量、2 px 保护带、3 mm 深度噪声、2 mm 平面残差、715 个碰撞实体、12 杯与 CAD 密封轮廓、压力门、运动限值、5 ms 周期、停止与执行锁语义、相机外参、`unknown_policy` 及点云具名清单。

### 共面接缝策略

`mode` 为 `DISABLED`（缺省，共享示例保持此值）或 `MASK_RGB_EDGE_COINCIDENT`；后者要求 `uncertainty_m` 在 0.005–0.02 m 之间、`basis` 非空，`--check-config` 校验。只用于实测正面的四条面内边，且仅在直接证据与自由射线都缺失之后；厚度方向不用；底边以叠箱支撑为准。同时满足以下条件才生效：

1. 边界外 1–6 px 的有效深度多数位于主平面上（max(3 mm, 4×RMS)），任何样本在平面前方 >8 mm 即判为前景遮挡。实施时另加两条更保守的条件：样本须在 RGB 边缘直线外侧 ≥2 px；共面延续在 7–14 px 带内必须持续存在。
2. 掩码边界 ±3 px 内能拟合强直线边缘：中位梯度 ≥40 且 ≥ 面内纹理 90% 分位的 2 倍，覆盖 ≥70%，与投影箱边夹角 ≤3°。
3. 掩码边界与直线重合：中位距离 ≤2 px，≥80% 在 3 px 内。
4. 边界段不在画面边缘 2 px 内；落在检测框边 2 px 内的比例 <20%。

生效后外界取直线与掩码边界中更靠外的位置再加 `uncertainty_m`，记录 `COPLANAR_SEAM_MASK_RGB_EDGE_POLICY`、各项判据数值、依据及 `USER_POLICY_RGB_SEAM_NOT_DEPTH_BOUNDARY`；实测尺寸不变。本轮不新增碰撞豁免：原位重叠若全部落在接缝带内，单独报告 `COPLANAR_SEAM_CONTACT_NOT_PERMITTED`，仍阻断规划。

本机现场配置 `outputs/workbench/single_carton.prior_free_cpu.20261119.json`（被 git 忽略）已启用策略，`uncertainty_m=0.005`。当前运行中的工作台进程在修改前启动，仍使用旧代码与旧配置，重启后才生效；本次未重启。

### 合成场景（`tests/field_like_scene.py`，现场外参、J1=1.41609 rad）

改前（`89514c2`）15 个场景只有 3 个恢复；改后 15/15 恢复，接缝关闭与开启下真值都完整包含。厚度误差除掩码内缩 2 px 的 `stack_mask_-2px`（−9.7 mm，包络仍包含真值）外均在 ±1 mm 内。

| 场景 | 改前 | 改后（接缝关闭）包络 mm | 改后（接缝开启）包络 mm |
|---|---|---|---|
| ideal_stack | OK 178×114×123 | 177.5×117.4×122.7 | 同左 |
| noisy_visible_support / flush_stack | MEASURED_SUPPORT_REQUIRES_CLIPPED_ENVELOPE | 212.4×118.1×124.9 / 212.4×118.3×124.9 | 同左 |
| flush_stack_mask_+1px | COPLANAR_NEIGHBOR_BOUNDARY_NOT_OBSERVED | 216.2×118.4×134.2 | 同左 |
| stack_mask_+1px / +3px / −2px | MEASURED_SUPPORT_REQUIRES_CLIPPED_ENVELOPE | 216.2×118.1×134.2–134.3 | 同左 |
| stack_samlike_0.35 | 同上 | 212.5×118.1×124.9 | 同左 |
| frontal_yaw_0 / yaw_−12 / yaw_+20 | BOX_THICKNESS_UNOBSERVED_SHOW_SIDE | 厚度误差 +0.25 / +0.20 / +0.05 mm | 同左 |
| coplanar_touching_left | OK 408×119×125 | 408.4×122.4×124.9 | **180.7**×122.4×124.9 |
| left_gap_30mm | OK 180×119×125 | 186.9×122.4×124.9 | 不变 |
| parent_mask_with_child | BOX_ENVELOPE_CLIPPED_BY_IMAGE | 213.9×125.5×127.6（差集拟合） | 同左 |
| packed_wall | BOX_THICKNESS_UNOBSERVED_SHOW_SIDE | 407.8×637.3×124.0 | 119.6×181.4×124.0 |

945 组光线投射真值扫描（3 尺寸 × 3 姿态 × 噪声 0/0.5/1 mm × 35 种掩码缺陷：单侧缺 0–60 px、SAM 式阈值 0.35/0.5/0.65、平移 ±2 px）接受 791 组，**0 组越界**；去掉 10 像素/15 mm 覆盖门槛只保留条带规则时 1 组越界 0.2 mm，这是门槛的标定依据。原 108 组真值包含扫描继续通过。

### 现场保存帧复算（离线，源文件哈希不变）

`tools/compare_geometry_replay.py` 对 7 条记录重建几何、构建冻结场景并运行原位检查（与 `search_box` 第一步相同），不启动原生规划、不搜索候选。`a9a1eaac` 使用 `outputs/field-replan-20261118-new-start/replay` 的离线 CPU 掩码。下表列出恢复的上箱（mm）；接缝开启与关闭结果完全相同，点云清单改为 KEEP 只改变 `d6d985f1` 的首个阻挡。

| 任务/检测 | 改前实测 / 包络 | 改后实测 / 包络 | 改后六边方法 | 原位检查（改后） |
|---|---|---|---|---|
| 31e46172/1 | 168.2×110.6×104.0 / 223.3×184.7×**407.7** | 168.2×110.6×104.5 / 223.8×188.3×**123.6** | 叠箱支撑、厚度自由射线 | observed 体 12.5 mm ×46 |
| 67dbcaac/0 | 168.4×110.9×107.7 / 228.4×123.3×118.0 | 168.4×110.9×107.5 / 224.6×128.5×122.5 | 叠箱支撑 APPLIED | observed 体 12.7 mm ×39 |
| a9a1eaac/0 | 169.5×110.8×109.8 / 225.5×125.9×**407.7** | 169.5×110.8×112.5 / 223.4×128.5×**127.8** | 叠箱支撑、厚度自由射线 | observed 体 13.2 mm ×42 |
| b8992c09/0 | 168.0×110.4×109.1 / 222.2×123.7×119.8 | 168.0×110.4×109.3 / 222.7×129.9×125.5 | 叠箱支撑 APPLIED | observed 体 12.6 mm ×45 |
| bb81d99e/2 | 169.5×110.8×109.3 / **407.9**×126.2×**408.1** | 169.5×110.8×111.0 / **408.9**×129.2×**154.9** | 叠箱支撑；w− 缺边（贴检测框边） | observed 体 13.5 mm ×61 |
| d6d985f1/1 | 170.6×109.8×111.2 / **407.9**×125.7×122.0 | 170.6×109.8×111.6 / **409.5**×127.8×129.1 | 叠箱支撑；w− 缺边（疑似深度外扩） | observed 体 11.8 mm ×46；KEEP 时 21.3 mm ×61 |

改前 `31e46172`、`a9a1eaac`、`bb81d99e` 的厚度方向缺边（约 408 mm），首先因越出工作范围 156–203 mm 被拒；改后厚度方向都由侧面或自由射线约束（124–155 mm），不再越界。所有目标仍在原位检查被阻挡，均未进入候选搜索。`045e08d1` 上箱侧面有效深度只有约 135 点，仍为 `BOX_THICKNESS_UNOBSERVED_SHOW_SIDE`；各记录的下箱和画面底部大纸箱只见一个面，同样保持该原因，相机不改位置时这是明确的失败原因。

叠箱支撑在除 `045e08d1`（上箱未恢复）外的 6 条记录全部 `APPLIED`。下箱按“与上箱底面有同帧接触面的唯一实例”选取，画面底部的大纸箱等列外实例不再阻止应用，也不加入叠放关系；有两个候选时拒绝为歧义。6 帧中下箱可见顶面都比上箱实测底面低 9.6–11.3 mm，按最低值规则底面下移约 10 mm。

### 原位阻挡的来源与待用户决定事项

1. **接缝带内的下箱掩码点**：叠箱帧的首批阻挡位于包络底部前沿、高度在下箱可见顶面与上箱实测底面之间（例如 `67dbcaac` 为 310–318 mm，部分在上箱实测箱体内）。它们属于下箱掩码，按既有规则其他实例掩码内的点不能归给目标，于是成为障碍。是否允许在已确认叠放关系下对这条接缝带做点归属，需要用户决定；本轮未改。
2. **D435 左侧阴影带**：上箱左边沿外是立体遮挡造成的无效深度带，最近的有效自由射线在 43–47 mm 外，使 w− 多出约 45 mm。无深度不能当作空闲；若要缩小需要新的显式策略。
3. **轮廓边深度外扩**：`d6d985f1` 左边沿外 1–6 px 在 RGB 中是白墙、深度却等于箱面（立体匹配外扩），满足用户给定的 1–6 px 共面条件，但并非共面邻箱。实施中加严判据使其不生效；如需对“强 RGB 轮廓边 + 背景”另设策略，需要用户决定。
4. **贴检测框边**：`bb81d99e` 的左边界段 31% 落在检测框边 2 px 内，按规格不适用。SAM 掩码通常贴着 DINO 框，这条规则可能使策略在现场很少生效。
5. **接缝接触**：本轮复算没有出现“重叠全部位于接缝带内”的情况，未触发 `COPLANAR_SEAM_CONTACT_NOT_PERMITTED`；若出现，是否增加仅载荷、仅接触/脱离段、仅接缝带内的接触规则仍需用户决定。

### 验证与未验证

分阶段提交，每阶段在独立 worktree 中用该阶段源码运行完整定向集合：P0 `d09e2a5` **890 通过、9 跳过**；P1 `71dc245` **922 通过、9 跳过**；接缝策略 `56c8466` **935 通过、9 跳过**（9 项跳过均为缺少可选 OCP）。每阶段 `m710_clearance_test optimized`（17 项）/`reference`（14 项）与 ECO65 原生组件检查（491 个发送点）均 PASS；本次没有 C++ 改动。详见 [report.json](evidence/20261119_geometry_robustness/report.json)。新增 `tests/test_single_carton_geometry_robustness.py`（field-like 15 场景、掩码缺陷扫描子集、各项负例和接缝策略）。未验证：现场深度误差与掩码误差的系统标定、P1-C 阈值的系统标定（只用 field-like 三视角和背景平面负例检验）、完整路径与最终审查、实际抓取。运行中的工作台未重启，现场尚未使用新代码。物理验收 **NOT_RUN**。

## 2026-11-20 接缝带点归属、立体阴影带、箱体自身点与正面前界

用户 2026-11-20 对 11-19 待决事项的决定：
1. 叠箱接缝带内的点以上箱可见面为准绳。
2. D435 左侧阴影带是箱后的电脑屏幕，可用深度差区分。
3. 同意轮廓边深度外扩的加严判据（共面延续必须在 7–14 px 外仍成立）。
4. 贴检测框边规则按实施者理解，规格该改就改。
5. 右后方剩余阻挡点都是箱子自身的点。
6. 现场记录 `6e13d059` 的接触模型间隙不足：杯芯到拟合观测面 6.697 mm，包络向外扩 6.028 mm，剩余 0.669 mm < 2.4 mm。"包络外扩"与"2.4 mm"中不合理的都要改。

全部为离线工作：无设备、无运动、无阀门命令，物理验收 **NOT_RUN**。

### 规则变更

- **叠箱支撑面（决定 1）**
  - 支撑面改为上箱可见面底边的直接深度边界，即最低观测面采样点下移一个像素足迹再加 3 mm 深度噪声余量；若该边由接缝策略约束，取两者较低者。
  - 下箱可见顶面受上箱前沿遮挡（现场比上箱实测底面低 9.6–11.3 mm），不再拉低支撑面，只做一致性检查：高于上箱底面即冲突；三者差超过 15 mm 即拒绝。
  - 接缝带归属：上箱包络内、介于支撑面与上箱实测底面 +4 mm 之间、位于上箱掩码 15 px 带内、标签为上箱/下箱/无标签的回波，归上箱；支撑面以下的归下箱。其他实例从不认领。
  - 上箱正面若需包含这些接缝带点，最多外扩到拟合面 +4 mm（沿用 `TARGET_PLANE_BAND_M`）。
  - 下箱支撑体前界扩到包含其接口带内的自身回波，再加 3 mm 测量外扩余量（`a9a1eaac` 下箱正面不是单一平面）。支撑体顶面仍等于支撑面，原生绑定不变。
- **`geometry.stereo_shadow_boundary_policy`（决定 2）**
  - 模式为 `DISABLED`（默认，共享示例）或 `INVALID_BAND_BEFORE_FARTHER_RETURN_IS_BACKGROUND`（须给出依据）。
  - 只用于正面在图像左侧的面内边，且仅在直接边界不成立时：沿图像行依次出现箱面、至多 6 px 共面外扩、无返回带，然后是比箱面远 12 mm 以上的返回。
  - 条带、覆盖门槛和 pad 与直接边界相同；只在比自由射线更紧时采用。记录为 `USER_POLICY_INVALID_BAND_IS_BACKGROUND_BEYOND_DEPTH_STEP`；无返回带本身不变成空闲空间。
  - 现场配置启用此策略，依据为用户 11-20 决定；配置 SHA-256 由 `622de8…` 变为 `ef384d…`，备份为 `…before-stereo-shadow.json`。
- **贴检测框边（决定 4）**：接缝段贴框时，只有在外侧 1–6 px 带内被其他检测实例覆盖不足 50% 时才排除。被截断的掩码在截断处另一侧没有实例；有相邻实例时，"贴框"就有了解释。
- **箱体自身回波（决定 5）**
  - 自身回波的定义：目标掩码内的回波，以及掩码 15 px 带内的无标签回波，前提是与已接受面采样 4 连通、且不跨 12 mm 深度跳变（与场景飞点判据相同）。
  - 包络只外扩、不收缩，扩到包含这些回波再加 pad。
  - 正面方向最多到拟合面 +4 mm；超出的只记录（如 `67dbcaac` 角上 95 px、在正面前方 4–12 mm 的噪声）。
  - 包络内的自身掩码回波认领为目标。包络内不再要求深度连通；深度连通只用于决定包络范围，防止背景泄漏把包络撑大。
- **正面前界（决定 6）**
  - 正面是拟合平面，不是像素之间的边界。原规则"最远采样 + 一个像素足迹 + 3 mm"把噪声重复计算，前界达到拟合面前方约 5.8–6.0 mm。
  - 现改为拟合面 + 3 mm 深度噪声余量，且不小于任何已接受采样；被接受采样都在平面 ±2 mm 内。
  - **2.4 mm 对间隙保持不变**：它保护刚性杯芯不碰真实箱面，吸附时唇边还会压缩。不合理的只是叠加在多算了约 3 mm 的包络上。
  - 按同一杯芯距离推算，`6e13d059` 剩余间隙由 0.669 mm 变为 2.70–3.70 mm（前界 3.0 mm，封顶 4.0 mm）。未经原生接触检查确认：该目标在新代码下先因左边沿无法测量（贴近画面边缘）被原位检查阻挡。
- **轮廓边外扩（决定 3）**：维持 11-19 的 7–14 px 判据，记录为用户确认。

### 现场保存帧复算（8 条，离线，源文件哈希不变）

尺寸单位 mm。"改前"为 `bf5676e`（接缝策略开启）。

| 任务/检测 | 改前包络 / 原位检查 | 改后包络 | 改后六边要点 | 改后原位检查 |
|---|---|---|---|---|
| 31e46172/1 | 223.8×188.3×123.6 / 12.5 mm ×46 | 189.2×182.3×121.8 | w− 阴影带 5.2；正面 +3.9 | **通过，进入候选搜索** |
| 67dbcaac/0 | 224.6×128.5×122.5 / 12.7 mm ×39 | 189.5×124.0×120.7 | w− 阴影带 5.7 | **通过，进入候选搜索** |
| a9a1eaac/0 | 223.4×128.5×127.8 / 13.2 mm ×42 | 193.0×123.9×126.7 | w− 阴影带 8.5 | **通过，进入候选搜索** |
| b8992c09/0 | 222.7×129.9×125.5 / 12.6 mm ×45 | 188.9×123.6×123.7 | w− 阴影带 6.3 | **通过，进入候选搜索** |
| bb81d99e/2 | 408.9×129.2×154.9 / 13.5 mm ×61 | 413.9×124.0×152.1 | w− 缺边（贴检测框边，无相邻实例） | 2.7 mm ×1 |
| d6d985f1/1 | 409.5×127.8×129.1 / 11.8 mm ×46 | 414.3×124.4×126.8 | w− 缺边（深度外扩） | 3.3 mm ×4 |
| 6e13d059/2 | 未复算 | 414.5×123.7×147.7 | w− 缺边（贴检测框边，无相邻实例） | 3.0 mm ×3 |
| 045e08d1 | 两箱均 `BOX_THICKNESS_UNOBSERVED_SHOW_SIDE` | 不变 | — | — |

宽度方向由约 223 mm 收到 189–193 mm：左侧阴影带不再外扩约 45 mm；右侧外扩约 10 mm，以包含右后方外鼓的自身回波。

剩余 3 个目标的左边沿位于画面左缘：
- `bb81d99e`、`6e13d059` 的无返回带一直延伸到图像边界，画面内看不到更远的返回，深度差无从判断。
- `d6d985f1` 左侧白墙前的箱面深度连续外扩超过 6 px。

相机位置不变，这三个都是明确的失败类别。

### 验证与未验证

验证结果：
- 定向集合 **949 通过、9 跳过、0 失败**（9 项跳过为缺少可选 OCP）。
- `m710_clearance_test optimized/reference` 均 PASS，输出与 11-19 相同（除计时）。
- ECO65 原生组件检查（491 个发送点）PASS。本轮无 C++ 改动。
- 945 组真值包含扫描接受 791 组，**0 组越界**。
- 新增测试覆盖：
  - 立体阴影带策略的配置、生效、真值包含，以及无更远返回/共面延续/非左侧时不适用；
  - 贴框规则的两种情形；
  - 侧面外鼓与正面带内/带外鼓出；
  - 深度跳变切断自身连通；
  - 接缝带归属；
  - 正面前界规则。

证据见 [report.json](evidence/20261120_seam_shadow_own_surface/report.json)。

未验证：
- 4 个通过原位检查目标的完整路径搜索与最终审查；
- 新正面前界下的原生接触间隙；
- 现场深度/掩码误差标定。

运行中的工作台未重启，现场仍在用旧代码。物理验收 **NOT_RUN**。

### 补充：颜色边界、叠箱接口带代表与新现场帧（同日）

用户补充决定：RGB 颜色可轻易区分箱体与周围环境。

- **`geometry.rgb_color_boundary_policy`**
  - 模式为 `DISABLED`（默认，共享示例）或 `CARTON_COLOUR_DIFFERS_FROM_SURROUNDINGS`，不确定量 0.005–0.02 m，须给出依据。
  - 适用范围：深度、自由射线、阴影带、接缝都无法约束、仍为缺边的正面面内边。
  - 生效条件：
    - 掩码内侧是箱面色度（Lab 的 a、b 通道，不看亮度）；
    - 外侧 3–14 px 内像箱面色度的像素不超过 10%；
    - 外侧带内没有前景；
    - 外侧 7–14 px 没有共面深度延续；
    - 该边不贴图像边界。
  - 外界 = 掩码边界 + 3 px 足迹 + 不确定量。
  - 现场标定数据：箱面色度离散 p90 为 3.6–7.1，外侧最近 p10 ≥ 19.4，外侧像箱面比例 0–2%，内侧 83–94%。
  - 现场配置启用，不确定量 5 mm。
- **叠箱接口带代表**：支撑体内、支撑面以下 15 mm 以内、上箱掩码 15 px 带内的上箱实例回波和无标签回波，由下箱支撑体代表。更深处的无标签物体和其他实例保留各自的碰撞体，已有测试保留。
- **检测后端**：现场配置的检测后端改为 GPU 服务器（`remote_ssh`）。新主机只写在被忽略的本地文件中，登录使用既有密钥。

#### 新现场帧 `7fc259a5`（新代码重启后拍摄）

- 在现场阈值（框 0.35 / 文本 0.30）下，DINO 只给出整摞一个框（0.465），恢复器判为 `MASK_MIXED_NEIGHBOR_OR_NONCUBOID`。
- 离线把阈值降到 0.25/0.25 做诊断（现场配置未改）：多出下箱（0.290）和画面底部大纸箱（0.346）两个框。差集拟合恢复出上箱：实测 170.6×110.3×110.7 mm，包络 202.8×124.8×129.6 mm，叠箱支撑 APPLIED，原位检查通过。
- 同一诊断掩码下的离线完整规划没有得到完整计划，32 个失败候选：
  - 23 个持力能力不足（3 个吸盘密封，剥离裕度 0）；
  - 5 个 approach 用完求解预算；
  - 4 个接触终态唇边与叠箱支撑体间隙 0.45–0.56 mm。

#### 复算结果（9 条记录）

| 记录 | 改后包络（mm） | 原位检查 |
|---|---|---|
| 31e46172 | 189.2×182.3×121.8 | 通过 |
| 67dbcaac | 189.5×124.0×120.7 | 通过 |
| a9a1eaac | 193.0×123.9×126.7 | 通过 |
| b8992c09 | 188.9×123.6×123.7 | 通过 |
| bb81d99e | 192.5×124.0×152.1（w− 颜色边界） | 通过 |
| d6d985f1 | 202.5×124.4×126.8（w− 颜色边界） | 通过 |
| 6e13d059 | 193.2×123.7×147.7（w− 颜色边界） | 通过 |
| 7fc259a5（0.25 诊断掩码） | 202.8×124.8×129.6 | 通过 |
| 045e08d1 | — | 两箱均未恢复（侧面不可见） |

验证：
- 定向集合 **955 通过、9 跳过、0 失败**；
- 真值扫描 945 组 **0 越界**；
- `m710_clearance_test optimized/reference` 退出码 0。

完整路径和物理验收 **NOT_RUN**。

### 补充：新帧规划阻挡的排查与修复（同日）

对象为新帧 `7fc259a5` 的上箱，使用 0.25/0.25 诊断掩码离线完整规划。无设备、无许可。

**唇边贴下箱支撑体（4 个候选，间隙 0.45–0.56 mm）**
- 原因：前一版把叠箱支撑体的前界整体外扩到包含下箱接口回波（前移 27 mm）。由于支撑体是一个统一半空间，它在上箱正面前方、支撑面以下伸出约 186 mm。
- 处理：撤销该外扩。改为把上箱包络正下方、支撑面以下 15 mm 内、未被支撑体包含的本摞回波，按 10 mm 分组做成与支撑面对齐的支撑块：顶面严格在支撑面上，类别与主支撑体相同。机器人和工具仍与它们碰撞检查，载荷只在 detach 阶段按 0.4 mm 支撑规则放行。
- 另外，支撑面以下的近目标观测盒，外扩余量不越过支撑面，但始终包住点本身。

**唇边贴下箱粗格子（2 个候选）**
- 原因：下方一排吸盘悬在下箱正面前约 15 mm。但下箱区域的世界坐标轴对齐粗格子在旋转后的上箱坐标里伸出约 25 mm。
- 处理：近目标 60 mm 内的格子列全部细化（`NEAR_TARGET_REFINE_GAP_M` 由 6 mm 改为 60 mm）。细化盒子仍包含全部点并保留 3 mm 外扩余量。本帧观测体 54 → 61 个。

**持力不足（23 个候选）**
- 原因：原剥离模型把吸盘当作点，3 个吸盘排成一行时没有抗力矩的力臂，裕度恒为 0。
- 处理：
  - 改为绕全部密封吸盘 CAD 圈凸包边缘的倾覆模型：吸力作用于吸盘中心，载荷作用于质心，使用实际发送状态的 FK 加速度。
  - 安全系数 2、摩擦系数 0.5 不变。
  - 新增可选 `holding_capacity.cup_suction_force_n`（须给出依据，上限为 CAD 面积 × 抓取阈值 60 kPa）。现场配置按用户给出的单杯 42 N 启用；共享示例仍为面积估计（单杯 31.9 N）。
  - 向量化后每次评估约 1.8 ms。
- 结果：本帧持力不足由 23 个降为 10 个，剩余的都是只有 2 个吸盘的候选。

**approach 求解超时（现 17 个，需用户决定）**
- 全部是吸具零件 `part_026`（PL1202，位于法兰附近）与 `link_3`：RRTConnect 能找到几何路径，但稠密校验发现实际接触（1079 次）。
- 本目标的逆解都要求 J1 转约 66°、J5 由 +1.50 翻到 −1.12 rad。唯一保持 J5 同号的逆解（J4≈0）是第 4 个分支，按"最多检查 3 个分支"的规定未被检查。
- 参考仿真分支对这一对有用户授权的仿真豁免（2026-10-22，`explicit_link_3_part_026_simulation_exemption_v1`）。该分支的 `outputs/receiver_all_20261102/run01_replay.html` 在 GitHub 各分支和本地均不存在。
- 可选做法均触及现有不变量，本轮未改：
  - 检查第 4 个逆解分支；
  - 加密 OMPL 运动校验分辨率；
  - 在真机配置中豁免该对。
- 另有 4 个候选在 ×2 放慢后仍超过 J1 加速度限值；诊断中放慢到 ×4 也只减少 1 个，未采用。

本帧仍无完整计划。

验证：完整定向集合（含持力与独立吸盘测试）**996 通过、0 失败**；规划诊断报告见 `outputs/geometry-robustness-20261120/planning_diagnostic/`。物理验收 **NOT_RUN**。

## 2026-11-20 真实现场 STEP 转换（未配准、未导入）

用户提供 `all layout.stp`（SOLIDWORKS 2020 整体模型经 NX 12 导出，AP203，毫米），复制到被忽略的 `assets/layout/raw/`。按用户要求在 `.venv` 安装与 `requirements/eco65-cad.txt` 一致的 `cadquery-ocp-novtk==7.9.3.1.1`。NX 把装配压成单个 PRODUCT，但保留了每个实体的名字。

原转换器在开放曲面体上报 `MISSING_TRIANGULATION` 退出。布局（`cad_aabb`）模式现在：
- 实体之外的开放壳、壳之外的散面都作为独立零件保留；
- 零件名取自 STEP 实体；开放壳名取自所属 SHELL_BASED_SURFACE_MODEL，按 STEP 顺序与累计面数逐段核对（OCCT 会拆分不连通的壳），不一致则不命名并记录 `UNVERIFIED_LEFT_UNNAMED`；
- 无法三角化或 BRepCheck 无效的曲面体，只有其解析包围盒完整落在某个有效实体零件的碰撞盒内时才接受，记为被该零件包含并随其保留/剔除；否则 `SITE_LAYOUT_UNREPRESENTED_SURFACE_BODY`。实体拓扑门不变，mast/camera 的凸包模式不变。

结果：702 个零件（563 实体 + 139 开放壳）全部拓扑有效、全部有名字，开放壳命名 `STEP_ORDER_FACE_COUNT_VERIFIED`；另有 8 个亚毫米到 10 mm 的伺服电机曲面碎片包含在 3 个伺服电机实体内。CAD 坐标 +Y 向上，纸箱垛在 −Z 方向。

CAD 观察（未处理）：48 个 200 mm 立方纸箱（3×2×8）；顶层纸箱与`上盖板`在 CAD 中相交最多 46 mm；机械臂底座固定在机身 AE40-4080 横梁上，不在升降机构上；剪叉升降带动 BAS01 短输送带和 BEZ01 L1000 斜输送带下端铰点，上端铰点滑块在 HG30 导轨上，铰点距 983.0 mm、倾角 15.23°，滑块已在导轨 +Z 末端。

验证：布局测试 17 通过（新增开放壳与 STEP 名解码用例）；规定定向集合 **969 通过、0 失败、0 跳过**（262.74 s，OCP 用例不再跳过）；`m710_clearance_test optimized/reference` 与单箱原生组件检查通过。证据见 [report.json](evidence/20261120_site_layout_step/report.json)。

未完成：零件角色分类与显式剔除（机械臂、工具、纸箱）、由 CAD 机械臂底座求 `T_base_layout`、可动轴运动学模型（用户已要求，等待机构确认）、冻结 RGB-D 配准、由清单生成仿真场景、任何现场导入与运动。物理验收 **NOT_RUN**。

## 2026-11-21 现场布局零件角色、升降机构与仿真/现场共用场景

用户确认机构理解并要求建成可动轴：剪叉升降是唯一主动自由度 h（顶板沿 CAD +Y 相对 CAD 位置的位移），顶板带动 BAS01 短输送带和 BEZ01 L1000 斜输送带下铰点；上铰点滑块沿 HG30 导轨（CAD Z）被动滑动；机械臂底座固定在机身 AE40-4080 横梁上。

- 角色规则 `configs/workcells/eco65_site_layout_roles_v1.yaml`（绑定源 STEP SHA-256），按顺序首条命中、每条带依据；未命中的零件一律保留为固定障碍。结果：固定 74、升降顶板组 71、斜输送带 27、上铰点滑块组 20、剪叉内部 407；剔除纸箱 48、机械臂连杆 9、相机支架 3（与 `assets/mast` 尺寸一致：板 128×74×20 mm，杆 443 mm）、吸盘工具 43。穿过顶板的紧固件（下端不低于 340 mm）随顶板运动。
- `src/unloading_sim/eco65/site_mechanism.py`：闭链解析解。CAD 量得铰点距 0.983 m、倾角 15.23°；h = −0.1 m 时倾角 21.37°、滑块 −33.1 mm、板间距 226 mm。剪叉内部用一个包络盒（底板顶面到 h 处顶板下表面，覆盖全部内部零件的 XZ 范围）。保留零件为随组运动的有向解析包围盒。
- 现场行程与运行时 h 是现场输入：`site_layout.lift={h_m,h_basis,range_m,range_basis}`，无默认值，缺失即 `SITE_LIFT_STATE_REQUIRED`；范围两端都必须是有效闭链状态。滑块越过导轨端的距离只作诊断（CAD 位置已越过 24.6 mm）。
- `T_base_cad`：`tools/fit_site_layout_robot_base.py` 把官方 `base_link.STL` 用 ICP 配到 CAD 本体 `11`，RMS 0.90 mm、p95 1.55 mm；CAD +Y→base +Z，纸箱垛在 base −X，与现场记录方向一致。仍是 CAD 设计几何，现场导入前必须完成冻结 RGB-D 配准。
- 现场加载器：配置给出 `roles` 时进入机构模式（同一模型），否则原行为不变；配准面使用 h 处的非内部保留零件。仿真：`eco65_site_layout_sim_v1.yaml` + `site_layout_scene.build_site_scene()` 生成 base 系 193 个环境盒与 48 个纸箱初始箱垛（2 kg），h 取 CAD 位置并记录依据。
- 本地查看页 `tools/render_site_layout_view.py` → 被忽略的 `outputs/site_layout/site-layout-view.html`（私有，不发布），h 滑块下的倾角/滑块/板间距与 Python 一致。

验证：新增机构/场景测试 9 通过；共享工作区定向集合 978 通过、1 失败（`test_single_carton_posture_retry.py` 复合与 Python 分支一致性），原因是另一会话尚未提交的 `planner.py` 改动——在只含 HEAD 与本步改动的干净 worktree 中该文件 6/6 通过；`m710_clearance_test optimized/reference` 与单箱原生组件检查通过。证据见 [report.json](evidence/20261121_site_mechanism/report.json)。未完成：现场升降行程与 h 来源、现场配置（未修改）、RGB-D 配准、`机械臂底面连接座` 与 base_link 的起点接触检查、新场景中的规划或仿真运行。物理验收 **NOT_RUN**。

## 2026-11-21 第 4 个逆解分支与直线段降速重规划：新帧上箱得到完整离线计划

用户决定（11-21）：approach 阻挡改用第 4 个逆解分支。本节修改：

- **逆解分支**
  - `IK_BRANCHES_CHECKED` 由 3 改为 4，用户决定取代 11-16 第 3h 条"最多检查 3 个分支"的限制；分支排序（姿态偏好、离起点最近优先）不变。
  - 终点预检的行为不变：在前 4 个分支内找到第一个合格分支就返回，与原生组合预检逐步一致；C++ `sc_composite.h` 的上限同步由 3 改为 4，worker 已重新编译安装。其余未检查的分支记为待用。
  - 某分支的 approach 路径失败时，对下一个待用分支做同样的终点检查（证据后缀 `-alt1` 等），合格则接触、脱离、返回各段重新规划。这一回退目前只在 PYTHON 规划路径中实现。
- **OMPL 运动校验**：现场 worker 的 `longest_valid_segment_fraction` 已是 5e-05，不需要加密，未改。
- **直线段降速重规划**
  - 现象：Pilz LIN 段在均匀放慢到 ×2 后，关节加速度仍在节点间超限（`INTERPOLATION_LIMIT`）。
  - 处理：以 0.5/0.25/0.1/0.05 倍速度和加速度重新原生规划，同一场景、同一直线；发送轨迹仍做全段稠密审查。
  - 运动限值 0.10 rad/s、0.20 rad/s² 不变，只会更慢。

**新帧 `7fc259a5` 上箱的离线完整规划**（0.25/0.25 诊断掩码、单杯 42 N；无设备、无许可，用时 587 s）

候选 6 得到 `COMPLETE_FOUR_STAGE_NATIVE_PLAN_OFFLINE_NOT_EXECUTABLE`：
- 使用第 4 个逆解分支 `[0.26, −1.83, 1.81, −0.03, 1.12, 1.59]`：J5 保持正号，不翻腕，approach 不再扫过 `link_3`。
- 3 个吸盘密封（002/004/006）；持力最小裕度静态 1.058、发送轨迹全程 1.048（安全系数 2、摩擦系数 0.5）。
- 四段最终发送轨迹稠密检查全部 PASS：

| 段 | 时长 | 说明 |
|---|---|---|
| approach | 35.0 s | |
| contact | 3.4 s | LIN，0.25 倍 |
| detach | 27.2 s | LIN，0.1 倍，OUTWARD |
| return | 40.2 s | |

另外 27 个候选未成功：13 个 approach 超时、10 个只有 2 个吸盘持力不足、3 个插值超限、1 个 detach 各方向均失败。

**尚未完成**
- 用户 11-21 决定现场检测阈值改为框 0.25 / 文本 0.25（原 0.35/0.30），现场配置已改并记录 `detector.threshold_basis`，改前文件备份为 `…before-detector-025-20261121.json`；共享示例不变。阈值降低后可能多出低分检测（本帧画面底部大纸箱 0.346），它们按现有规则作为未恢复邻箱参与场景。
- 规划耗时远超 2 s 目标。
- 现场工作台需重启才使用新代码。
- 机械臂与真空系统当前关闭；物理验收 **NOT_RUN**。

验证：
- 完整定向集合 **999 通过、0 失败**，含新增的分支回退测试，原生组合与 Python 预检等价测试保持通过；
- `m710_clearance_test optimized/reference` 与 ECO65 原生组件检查（491 个发送点）PASS。

为安装新 worker，关闭了运行旧代码的诊断工作台（当时机械臂与真空已关）；它从 11-20 11:28 起持续运行，期间没有自行退出。

证据见 `outputs/geometry-robustness-20261120/planning_diagnostic/replay-report-ik-branch4-complete.json`。

## 2026-11-21 升降行程

用户给定升降行程 160–300 mm，按顶板到底板之间的最大间距量（底板底面到顶板顶面），以此为准，取代此前的 150–500 mm。CAD 位置该高度为 346 mm，因此 h 的机器行程为 −0.186 至 −0.046 m（CAD 位置在行程之上 46 mm）。行程写入角色文件，仿真与现场共用；现场配置只能收紧（否则 `SITE_LIFT_RANGE_WIDENS_MACHINE_RANGE`），运行时 h 仍须现场给值与依据。行程比较使用 1 µm 容差以吸收解析包围盒容差（CAD 总高 346.0001 mm）。

两端状态：下限倾角 26.87°、滑块 −71.6 mm、板间距 140 mm；上限倾角 18.03°、滑块 −13.7 mm、板间距 280 mm，滑块组包围盒（含端封与小螺栓）仍越过 HG30 导轨端 10.9 mm，仅作诊断。仿真 h 取 −0.046 m（行程上限，距 CAD 位置最近的有效状态），记为仿真选择。本地查看页滑块改为机器行程，并可选绘制官方 URDF + 吸盘工具 + 相机支架（`--robot-config` 与 `--q-record` 给出的冻结 q_start，仅显示）。验证：定向集合 **982 通过、0 失败**（442.87 s），`m710_clearance_test optimized/reference` 与单箱原生组件检查通过。证据见 [report.json](evidence/20261121_lift_range/report.json)。

未完成：运行时 h 来源、现场配置（未改）、RGB-D 配准、`机械臂底面连接座`起点接触检查、新场景中的规划或仿真运行。物理验收 **NOT_RUN**。

### 现场重启后新帧 `cda4e336`（同日）：末尾重复节点与预接触距离

机械臂上电后用新代码重启工作台（阈值 0.25/0.25、单杯 42 N）。操作者完成"准备观测 / 锁定起始点"和"规划所选箱"。上箱这次单独检出（0.268），实测 170.5×110.4×109.2 mm，包络 201.4×122.9×151.0 mm。现场规划没有完整计划：持力不足 23、approach 超时 5、插值超限 4。

**插值超限：Pilz 直线末尾重复节点**
- Pilz LIN 轨迹在终点前 0.01–0.1 ms 重复同一关节位置，但带非零速度。五次多项式插值等效出几十 rad/s² 的加速度，任何均匀放慢都无法消除。
- 处理：位置相同且间隔不足 1 ms 的相邻节点合并，保留后一个终点状态（`merge_coincident_knots`）。路径几何不变，发送轨迹仍做全段稠密审查。合并后本例最大加速度 0.167 rad/s²，在 0.20 限值内。

**approach 超时：预接触距离过近**
- 合并节点后，能持力的 9 个候选全部卡在 approach。以候选 0 为例：关节插值弧线在抵达预接触位姿（箱面前 30 mm）前，外悬吸盘的唇边擦过目标包络，间隙 1.4–2.3 mm。
- 处理：新增可选 `contact_search.precontact_m`（0.02–0.15 m，默认 0.03 不变），现场配置设为 0.06，改前备份为 `…before-precontact-60mm-20261121.json`。
- 结果：通过现场配置离线重规划同一记录（无设备、无许可），候选 14 得到 `COMPLETE_FOUR_STAGE_NATIVE_PLAN_OFFLINE_NOT_EXECUTABLE`：

| 项 | 值 |
|---|---|
| 密封吸盘 | 6 个（014–024），两行 |
| approach | 33.7 s |
| contact | 5.8 s（0.25 倍） |
| detach | 17.9 s（0.25 倍，OUTWARD） |
| return | 33.5 s |
| 规划用时 | 368.08 s |
| 其余失败 | 23 个 2/3 吸盘候选持力不足 |

3 吸盘单排候选的剥离裕度为 0.906：持力以包络中心为最坏质心，本帧包络厚 151 mm，比实测厚 42 mm；安全系数 2 不变。

**验证**：定向集合 **1001 通过、0 失败**。

**未完成**：
- 现场运行的工作台在这两项修复之前启动，需要重启才能使用；
- 现场重新规划、执行与物理验收均为 **NOT_RUN**。

证据：`outputs/geometry-robustness-20261120/planning_diagnostic/replay-report-cda4e336-precontact60-complete.json`。

## 2026-11-21 拉线传感器只读接入：协议无关部分

用户选择用只读拉线传感器提供运行时 h，并要求先做协议无关部分。现状：本机唯一串口 `/dev/ttyUSB0` 是真空板（被运行中的工作台独占），拉线传感器尚未接入本机，通信手册待提供；本步不打开任何端口、不写任何数据。

- `workbench/single_carton/lift_sensor.py`：协议层只交出 `LiftSample`（拉绳伸出米数、原始字节、校验状态、本地单调接收时刻）。配置 `site_layout.lift={source: DRAW_WIRE_SENSOR, sensor:{max_age_s, stationary_window_s, stationary_tolerance_m, uncertainty_m（各带 *_basis）, calibration: TWO_POINT 或 ONE_POINT_SCALE（带依据）}}`，全部无默认值；可选 `range_m` 只能收紧机器行程。两点标定不外推。
- 冻结：在冻结 RGB-D 的单调时刻要求全部样本已校验、最新样本不超过 `max_age_s`、样本覆盖静止窗口且窗口内极差不超过容差；h 取最新读数，区间为窗口极值换算后再加减不确定度，名义 h 必须在（收紧后的）行程内。
- 现场加载器：传感器模式必须拿到 `observation.lift_state`（`SITE_LIFT_FROZEN_SENSOR_STATE_REQUIRED`），且与当前传感器配置哈希一致（`SITE_LIFT_SENSOR_CONFIG_CHANGED`）；运动零件碰撞盒覆盖整个 h 区间：平移精确扫掠，斜输送带按 |dp/dh| ≤ 1 + r/dz 的速度上界加密采样，遗漏不超过 0.1 mm。真实清单逐高度核验 401 个高度全部包含，±5 mm 时盒体最多增大 10.4 mm。

验证：新增 36 项通过；定向集合 **994 通过、0 失败**（508.17 s）；`m710_clearance_test optimized/reference` 与单箱原生组件检查通过。证据见 [report.json](evidence/20261121_lift_sensor_contract/report.json)。未完成：协议适配器（等通信手册）、物理接线（独立 USB-RS485）、现场阈值与标定点、运行时在冻结时采集样本（`observation.lift_state`，本步未改运行时）、现场配置、RGB-D 配准。物理验收 **NOT_RUN**。

### 现场重启后新帧 `9b51a37e`（同日）：下箱选择足迹与外扩像素归属

使用修复后的代码重启工作台，操作者完成观测与规划。阈值降到 0.25 后检出 7 个框。现场结果：原位检查被 86 个观测体阻挡，最深 15.8 mm，未进入候选搜索。

**原因 1：叠箱支撑被判"下箱不唯一"**
- 上箱右后方的黑色物体（检测 5，得分 0.261）在上箱底边高度附近有 90 个接口点。
- 下箱选择沿用了场景"近目标邻域" `NEAR_TARGET_M=0.06`，即把上箱足迹四周放宽 60 mm。这个范围是 11-12 为点云细化表示引入的，11-19 P1-H 重写时被拿来在多个实例中挑下箱，没有标定依据。
- 改为：下箱的接口点必须在上箱实测足迹正下方，只放宽 3 mm 测量外扩余量（`MEASURED_EXTENT_PAD_M`）。"接口点是否足够"的佐证检查同样改用这一足迹。
- 改后真正的下箱有 1191 个接口点，黑色物体为 0。

**原因 2：上箱右侧面外扩点被另一实例掩码"占用"**
- 黑色物体的 SAM 掩码贴着纸箱右侧，344 个像素离上箱掩码 1–5 px，深度与箱侧面连续（立体匹配外扩）。另有 7 个深度跳变像素同属两个掩码。
- 改为：其他实例掩码中满足以下两项的像素，按本箱自身表面认领：
  1. 离本箱掩码不超过 6 px（`MAX_FATTENING_PX`），或是本箱箱面色度（中性色箱面不使用颜色判断）；
  2. 与本箱已测面深度连续。
- 处在深度跳变处的这类像素，按目标带内飞点剔除。只认领包络内的点，其他实例的其余像素不变。

**结果**
- 原位检查通过。
- 通过现场配置离线完整规划，候选 18 得到 `COMPLETE_FOUR_STAGE_NATIVE_PLAN_OFFLINE_NOT_EXECUTABLE`：6 吸盘（008–018）；approach 31.2 s、contact 5.8 s、detach 17.6 s（0.25 倍）、return 30.1 s；规划 389.04 s。
- 其余失败：23 个 2/3 吸盘候选持力不足，1 个接触终态唇边与观测体间隙 1.66 mm。

**验证**：定向集合 **1014 通过、0 失败**。

**未完成**：现场工作台需再次重启才使用本修复；执行与物理验收 **NOT_RUN**。

证据：`outputs/geometry-robustness-20261120/planning_diagnostic/replay-report-9b51a37e-complete.json`。

## 2026-11-21 解析有向包围盒：收紧斜输送带碰撞体

用户同意先收紧斜输送带碰撞盒。转换器（布局模式）为每个零件增加解析有向包围盒：方向取 OCCT `Bnd_OBB`，尺寸取零件 BRep 在该方向下的解析 `AddOptimal` 包围盒，保守程度与原轴对齐解析包围盒相同。机构模块对每个零件取两者体积较小者；平移扫掠按位移向量在盒轴上的投影加宽（精确），斜输送带扫掠对有向盒角点按同一速度上界加密采样。

结果（h = −0.046 m）：斜输送带碰撞体积 0.1354 → 0.0353 m³（−74%），主框架件 250×293×995 → 30×250×1030 mm，另一件 210×295×997 → 124×210×1032 mm；全部保留零件 0.3185 → 0.2182 m³。机械臂底座 |x| < 0.15 m 范围内斜输送带碰撞盒最高点降到 base z −0.237 m。真实清单 401 个高度扫掠核验全部包含（最大越界 3.6e-16 m）。重新转换后零件编号不变，702 个零件均有有向盒。证据见 [report.json](evidence/20261121_site_layout_obb/report.json)。物理验收 **NOT_RUN**。


## 2026-11-21 保存现场记录的加速对照与回放入口修复

本轮先在独立 worktree 固定 `e02e816`，避免把当时另一会话的几何修改混入性能对照。两组均使用冻结的实测箱体/保守包络、全部场景物体、原 q_start 和当前现场 60 mm 预接触距离。`cda4e336` 直接用保存场景；`7fc259a5` 使用之前保存的 0.25/0.25 掩码，按该固定源码重建一次场景后供两组共用，没有重新采集或重新推理。历史 368/587 s 没有混入本轮加速比。

发现并修复 `tools/replay_single_carton_record.py` 的测量入口问题：原脚本自行创建客户端，未经过正式入口的驻留 worker、任务重置、场景/证据服务及能力检查。现在使用 `start_task_services/start_main_worker/acquire_workers/release_workers`，输出实际选择的开关和重置记录，诊断 worker 日志写入本次输出目录。新增显式 `--prewarm-workers`，预热成本单列；驻留进程的最终退出清理不计作生产任务边界，单列并等待完成，防止两次测量重叠。保存帧入口始终不发放执行许可。

本轮只在诊断配置启用 `resident_workers=true`、`collision_check_mode=TWO_LEVEL`、`sent_path_audit=ADAPTIVE`，`planning_module=PYTHON`；没有设置统一规划截止时间，保留原请求预算、四分支回退和各档 LIN 降速重规划。本轮未修改现场文件、共享示例、120 s 有效期或任何几何/运动/压力阈值。收尾只读核对发现，另一会话已经将现场文件设为上述开关及 scene_handles/async_evidence/path_endpoint_reuse/binding_hash_cache=true、planning_module=PYTHON、planning_deadline_s=90；这些并发修改保留。本轮两个诊断配置的 SHA-256 从开始到结束均未变化，不把那一组全开配置的结果混入本次表格。

| 保存帧 | 基线搜索及审查 | 加速搜索及审查 | 加速比 | 加速组回放入口至收尾 | 另列预热 |
|---|---:|---:|---:|---:|---:|
| cda4e336 | 273.64 s | 85.51 s | 3.20× | 90.04 s | 6.72 s |
| 7fc259a5 | 521.19 s | 293.41 s | 1.78× | 298.74 s | 8.42 s |

回放入口指标包含 worker 获取、搜索、最终审查、记录尾部测量及任务释放，仍是 `PARTIAL_REPLAY_NOT_PREPARE_PLAN`，不包含冻结/推理/现场观测处理，也不是正式 `prepare_plan → PLAN_READY`。每个输入/配置只测一次，保留运行中的现场工作台，未控制背景负载；不据此统计 p95。

两帧的源文件哈希、候选排序、最终候选（分别为 14 / 18）、q_start、附着、释放结果都相同；八对阶段的完整 prepared 数据逐值相等，包括发送点的 t/q/v/a、碰撞检查路径和限值。两组所有最终阶段审查均 PASS。这个结论仅覆盖这两份固定输入的被选中计划及候选排序，不等同于全部分支/请求、跨机器 NATIVE prepare 或通用等价验收。低优先级工作因结束时刻不同可能留下不同数量的取消请求。

实际阶段耗时说明了收益和剩余问题：

- cda4e336 接近/返回最终审查从 73.94/90.81 s 降为 2.96/4.27 s；精确检查状态分别从 127719/161391 降为 828/308，其余状态仍由原位移下界证明覆盖。接触/脱离继续全采样，13953/67734 个检查状态不变，耗时从 10.51/30.27 s 降为 4.01/19.54 s。
- 7fc259a5 加速后等待候选仍为 226.29 s，接触/脱离审查为 5.60/23.01 s，接近/返回为 2.20/11.98 s。多轮有界接近/返回搜索仍主导整体耗时。
- 加速后仍记录到 169 / 316 次碰撞工作区构造，中位数 0.056 / 0.062 s，跨所有请求/worker 的累计构造时间 11.37 / 23.36 s；这些是并行请求累计值，不能直接当作整体可节省的墙钟时间。跨请求工作区复用尚未实施；即便只消除这些构造，也不能解释如何把第二帧从约 293 s 降到 100 s。

120 s 规则已经写在 11-19 的有效期章节：从冻结曝光接收时计时，视觉处理、操作者等待和执行前复核也消耗它。第一帧预热后的回放入口已用约 90 s，只剩约 30 s 给这些开销；第二帧仍直接超过有效期。低于 100 s 只是中间目标，不能单凭规划耗时认定可以执行。本轮正式成功 PLAN_READY 新样本仍为 0，至少 20 条现场样本、p95≤2 s、跨环境数值等价及物理验收均未完成。

逐次输入/源码/二进制哈希、实际阶段计时、工作区构造统计和 prepared 摘要见 [加速对照报告](evidence/realtime_20261121_field_ab/report.json)，分析脚本随证据保存。原始输出在 `outputs/realtime-field-ab-20261121/`。基准完成后将隔离工作树快进到最新已提交的 `8aa63d8` 再验证工具修改，原生/规划源码相对基准版本没有变化。本轮未连接设备、未运动、未写阀门，执行许可 0，物理验收 **NOT_RUN**。

验证：文首规定定向集合首次 **988 通过、1 跳过、0 失败**；补齐隔离工作树中实际 STEP/派生资源后，缺失的 1 项通过，规定集合按节点合并 **989 通过**。另加复审回归首次 **100 通过、7 失败**：4 项为旧测试替身接口（其中 1 项随本轮客户端入口调整），补齐后通过；3 项为真实的 150 ms 返回门槛超标（164.06 / 175.24 / 174.74 ms），原测试未改，定向复测通过，但首轮失败保留，稳定返回时限仍未验收。合并运行首轮总计 1088 通过、7 失败、1 跳过；后续重点组 51 通过、1 项私有资源路径失败，完整复制资源后的单项通过。没有把复测覆盖成“首轮全绿”。`optimized/reference/two_level/adaptive` 与单箱原生组件均 PASS（491 个发送状态）。完整命令、首轮/复测日志、源码哈希和失败分类见 [验证记录](evidence/realtime_20261121_field_ab/verification.json)。

### 现场新帧 `8b97fcd2`（同日）：轮廓前方深度伪影（用户 11-21 确认）

现场结果：叠箱支撑生效，原位检查通过，进入候选搜索。第一个可持力候选在 detach 终态被载荷包络与观测体 `rgbd_observed_5_15_13_s0` 相交挡住（原位检查只统计 >1 mm 的重叠，原生检查要求 2.4 mm）。

该体位于上箱左边沿中部，共 623 点：301 点在掩码内侧边缘，322 点在掩码外的白墙上。深度沿图像行从箱面平滑过渡到箱面前方约 10 mm，最多 14 mm，而 RGB 在掩码外是白墙。用户确认这是立体匹配的轮廓伪影。

**规则**（`site_scene._target_claims`）：同时满足以下全部条件才剔除，任何一条不满足即保留为障碍。
1. 距目标掩码边界 14 px 以内（与 7–14 px 外扩带同一上限），内外两侧都算；
2. 位于实测正面前方超过 4 mm 面带（`TARGET_PLANE_BAND_M`）；
3. 与已测面深度连续，即不跨 12 mm 跳变；
4. 不属于其他检测实例；
5. 掩码外的部分不是本箱面色。

剔除的点单独计数，记为 `silhouette_front_artifact_points_removed`，依据为 `USER_DECISION_2026_11_21_SILHOUETTE_FRONT_DEPTH_RAMP_IS_STEREO_ARTIFACT`。

**结果**：本帧剔除 217 点。按现场配置（含另一会话打开的实时化开关、规划期限 90 s）离线完整规划，候选 12 得到 `COMPLETE_FOUR_STAGE_NATIVE_PLAN_OFFLINE_NOT_EXECUTABLE`：

| 项目 | 结果 |
|---|---|
| 密封吸盘 | 6 个（002–012） |
| approach | 28.0 s |
| contact | 5.8 s |
| detach | 17.6 s |
| return | 26.3 s |
| 规划耗时 | 70.3 s |

其余失败：23 个候选持力不足，4 个接触终态唇边贴叠箱支撑体。

**验证**：新增 4 项测试，包括伪影剔除，以及箱面色、超过 14 px、深度跳变三种保留情形。定向集合 **1023 通过、0 失败**。

**证据**：`outputs/geometry-robustness-20261120/planning_diagnostic/replay-report-8b97fcd2-artifact-complete.json`

执行与物理验收：**NOT_RUN**。

## 2026-11-21 新起点/释放点、相机转向、取消 J6 限幅与 J4→J5 朝 −Z 软偏好

用户 11-21 决定：(1) 起点沿用原起点，吸具绕 J6 顺时针转 180°；(2) 取消腕部旋转限制；(3) 以 8b97 的计划为基础，让 J4→J5 朝 −Z（偏好，不写死）；(4) 释放点改到 J1 绕现有起点顺时针转 180° 处（base +Y 侧），直接从释放点规划抓下一箱。核算发现，原安装下释放点处箱堆在相机后方（光轴 +X），用户随即决定：相机在现有基础上绕 Z 顺时针转 180°，俯仰与桅杆底座不变。

**循环结构不变**：释放位姿即观测位和下一次冻结的 q_start，即原起点 J1、J6 各减 180°，`[-98.6, -13.1, -55.0, -15.8, 86.0, -185.1]°`，由操作者摆位；仍是接近、接触、脱离、带箱回 q_start、释放。

**代码**（仅 PYTHON 规划流程）：
- `wrist_branch_limits.max_j6_travel_deg` 可为 `null`，只关闭 J6 旅行门；官方关节范围保留。
- `posture_preference.wrist_down_weight`（可选）：评分加 `w·(1 − down)`，`down` 为 base 下 link_4→link_5 单位向量的 −z 分量；指标新增 `wrist_from_down_deg`。不填时评分完全不变。只参与排序，不拒绝任何状态。
- `planning_module=NATIVE` 与上述任一选项同时出现时，配置检查报错：C++ 复合请求未扩展，worker 未重编。

**相机**：新增名义外参 `configs/workbench/reference/nominal_camera_rot180_extrinsics.json`，由已标定外参绕经过光心的 link_1 Z 轴转 180° 得到，状态 `NOMINAL_USER_CAMERA_ROTATION_2026_11_21_REQUIRES_RECALIBRATION`；原标定文件字节和状态不变。以 8b97 帧核算视角：转向后相机位于 base (0.151, −0.001, 0.453)，朝 −X；机器人约占画面 6%，目标箱可见 4666 像素，被机器人遮挡 0（原相机为 13164 像素）。实际转轴位置未知，**现场转动后必须重新标定**。另外，碰撞模型中的桅杆 CAD 在 link_1 下 y ≤ 0.032 m，而标定光心在 y = 0.149 m，相机本体/支架模型与实际位置不符；这是既有问题，本次未改。

**配置**：在用的现场配置不变（J6 180°、无 wrist_down、原外参，保留今日实时化开关）。新设置放在 `outputs/workbench/single_carton.camera_rot180_nominal.json`（J6 null、wrist_down_weight 2.0、名义外参），仅在相机转好、重新标定、起点摆好后使用。

**离线验证**（不可执行，许可 0；冻结场景仍是原相机拍摄；不设截止时间）：

| 帧 / 组 | 规划 | OMPL（全失败） | 选中 | 接近终点 大臂/小臂/J4→J5 偏离 −Z | J6 最大转动 | 四段运动 |
|---|---|---|---|---|---|---|
| 8b97 原起点、原配置（用户认可） | 31.7 s | 0 | #12，6 杯 | 2.1° / 22.0° / 177° | — | 77.7 s |
| 8b97 新起点、新配置 | 68.4 s | 4 | #21，4 杯 | 2.0° / 29.5° / **2.9°** | 97.7° | 107.2 s |
| 8b97 原起点、新配置（对照） | 222.1 s | 17 | #28，4 杯 | 0.4° / 23.4° / 177° | **263.4°** | 139.2 s |
| cda4e336 新起点、新配置 | 239.3 s | 23 | #21，4 杯 | 1.7° / 29.1° / 2.6° | 96.8° | 107.7 s |
| 7fc259a5 新起点、新配置 | 216.2 s | 25 | #21，4 杯 | 1.8° / 29.3° / 2.7° | 96.8° | 107.6 s |

新起点下三帧在接近、接触、脱离终点的 J4→J5 都朝 −Z（2.5–3.4°）。接近段和带载返回段各翻一次腕（J5 变号），都是 Pilz PTP 规划，四段最终审计 PASS。8b97 的 rebuild 两组用 9edfbb5 重建场景：保存的现场场景早于轮廓伪影修复，原位即被拦。

**风险与未完成**：
- cda4e336、7fc259a5 有 23–25 次 OMPL 各耗尽 25 s，在现场 90 s 截止时间下拿不到计划。原因是偏好的朝下分支在接近段扫过下箱支撑（`part_006/012_lip`），4 个分支都试过后才轮到 #21。
- 新设置不能配原起点用：对照组 J6 转动 263°。取消 J6 限幅后，未建模的真空管与传感器线缆可能缠绕（11-14 事故背景）。
- 翻腕经过 J5 = 0；现场转相机、重新标定、摆新起点，以及新视角下的识别质量都未验证。

验证：干净 worktree（9edfbb5 + 本次改动）定向集 **997 通过、1 跳过**（升降传感器测试缺私有布局产物，与本次无关）；`m710_clearance_test optimized/reference` 与单箱原生组件 PASS；新增 `tests/test_single_carton_wrist_down.py` 5 项。查看器（仅本地）：`outputs/new-start-20261121/viewer/index.html`，起点侧别实验 `outputs/start-pose-experiment-20261121/viewer/index.html`。证据：[report.json](evidence/20261121_new_start_wrist_down/report.json)。物理验收 **NOT_RUN**。

## 2026-11-21 OMPL 避让搜索预算降到 5 s

用户依据"现场全部保存记录里 OMPL 从未成功"决定把 OMPL 预算降到 5 s。新增可选 `native_ompl_budget_s`（0 < s ≤ 100，须写 `native_ompl_budget_basis`），只用于 Pilz 直连失败后的 OMPL 请求；Pilz 仍用 `native_solver_budget_s`（25 s），统一截止时间照常截短。不填时行为不变；`planning_module=NATIVE` 时配置报错。在用现场配置与相机转向变体都设为 5 s（在用配置只增加这两行，改前备份 `…before-ompl-5s-20261121.json`）。

同一输入、同一代码，只改 OMPL 预算（不设截止时间，离线、不可执行）：

| 组 | 25 s | 5 s | 判定 |
|---|---|---|---|
| cda4e336 新起点 | 239.3 s | 128.5 s | 一致（#21） |
| 7fc259a5 新起点 | 216.2 s | 135.5 s | 一致（#21） |
| 8b97fcd2 新起点 | 68.4 s | 55.1 s | 一致（#21） |
| cda4e336 原起点 | 76.9 s | 59.1 s | 一致（#14） |
| 7fc259a5 原起点 | 240.0 s | 139.8 s | 一致（#18） |
| 8b97fcd2 原起点（无 OMPL） | 31.7 s | 39.3 s | 一致（#12），差值为负载不同 |

六组的选中候选、四段规划器、点数、时长、失败记录全部相同，发送轨迹逐点差值为 0；OMPL 仍无一次成功。剩余瓶颈：新起点下 cda4e336、7fc259a5 排名 1–4 的候选各试 4 个逆解分支，每个分支约 21 s（重规划接触/脱离约 7 s、接近直连 5–8 s、OMPL 5 s），轮到第 5 名 #21 时已约 130 s，仍超过 90 s 截止时间。

验证：干净 worktree（75230b7 + 本次改动）定向集 **1000 通过、1 跳过**（升降传感器测试缺私有布局产物，与本次无关）；`m710_clearance_test optimized/reference` 与单箱原生组件 PASS；新增 `tests/test_single_carton_ompl_budget.py` 3 项。证据：[report.json](evidence/20261121_ompl_budget_5s/report.json)。物理验收 **NOT_RUN**。

## 2026-11-22 起点/释放点分离的抓放循环与规划提速

用户 11-22 决定：从起点 S 开始规划抓箱路径，经过接近 → 吸住 → 脱垛，带箱**顺时针**转运到释放点 R，释放后再从 R **逆时针**回到 S，进行下一轮。运动规划流程参考 `feat/v0.6-eco65-moveit2-native-single-carton` 分支和历史上的实时化 15 步计划（第 0–14 步）、执行与修正记录，目标 2 s 以内。

**参考分支的结论**（只读 git 对象）：
- 该分支最终的 ECO65 循环每箱规划 300–360 s，没有现成的 2 s 流程。
- 本轮借用三点：
  - 10-20～10-22 的 J1 方向策略 V2：去程 J1 不增、回程不减，用符号检查实现，不用 MoveIt 路径约束；
  - Pilz PTP/LIN 优先；
  - M710"静态先验"的思路（离线路网，每次按当前场景重检）。第三点本轮未实现，需要用户决定。
- 历史实时化计划：第 0–7 步已提交；复审 A–F、R2-01～06 是修正；第 8–14 步未做。复审 R3（每请求重建碰撞工作区）、R6（接触/支撑段不能自适应审计）、R7（Python 开销）在本轮现场记录上同样是主要瓶颈。

**新循环**（`cycle_structure.mode=START_RELEASE_SEPARATE`，只用于 PYTHON 规划流程；NATIVE 配置报错）：

| 段 | 规划 | 说明 |
|---|---|---|
| approach | PTP（失败转 OMPL） | S → 预接触位姿 |
| contact | LIN | 吸附前，接触规则不变 |
| detach | LIN | 脱垛方案顺序不变 |
| transfer | PTP | 带载到 R = S 的 J1 −180°；J1 只减（顺时针） |
| withdraw | LIN | 释放后沿吸附面法向退离本候选的预接触距离 |
| return_empty | PTP（失败转 OMPL） | 空载回 S；J1 只增（逆时针） |

- **J1 方向**：先检查目标的符号，再检查探测路径和 5 ms 发送点的每个状态；累计反向不超过 1e-6 rad（与参考分支 V2 相同）。这是符号检查，不放宽任何碰撞规则。退离段不受方向约束，只记录 J1 变化。
- **释放后的箱子**：
  - 按完整包络停在释放位姿建模，退离段对它沿用原生接触段规则（目标位姿、面、实测箱整体刚体移到释放位姿；0.4 mm 压入和法向判据不变），回程段对它没有任何接触许可；
  - 箱子原来在垛上的位置记为 `VACATED_BY_TRANSFER`，不再作为障碍：带走的包络在每个带载状态都检查过，包络内的点按现有规则都归目标所有。这一条是实现者的建模选择，待用户确认。不保留时空载回程会扫过该位置（cda4e336 首次试算被它挡住）；
  - 箱子释放后去向不建模，承接区认证仍按用户推迟。
- **状态机**：TRANSFER_LOADED → 在 q_release 上释放（压力判据不变）→ WITHDRAW_EMPTY → RETURN_EMPTY → 回到 q_start 才 COMPLETE。停止或故障从不自动释放已持住的箱子。
- **观测位置（实现者的理解，待用户确认）**：在 S 观测。S 的 J1 与历史拍摄相同，因此用未转向的相机和在用外参；11-21 的相机转向变体对应在 R 观测。
- **配置**：在用现场配置不变；新设置在 `outputs/workbench/single_carton.start_release_cycle.json`（在用配置 + J6 不限幅 + J4→J5 朝 −Z 软偏好 + `cycle_structure`）。

**提速开关**（均可选，缺省不变，仅 PYTHON 规划流程）：

| 开关 | 作用 | 判据 |
|---|---|---|
| `parallel_screening` | 候选终态预检在常驻进程上并行 | 每个候选只用自己的 IK 种子，结果与线程时序无关；与串行时共享种子的结果可能有细微差别 |
| `lane_clients`（1–3） | 同一候选内互不依赖的段在固定进程上并行（接触→脱垛→转运 / 退离→回程 / 接近） | 每段规划与审计不变 |
| `concurrent_audits` | 待审计的段同时审计，各用不相交的进程子集（按估计耗时贪心分配） | 每段探测路径仍完整覆盖一次 |
| `sent_path_probe=GEOMETRIC` | 探测状态按五次多项式各节点区间的解析速度上界取，不再强制包含每个 5 ms 发送点 | 相邻探测状态任一物体对位移仍 ≤ 1 mm（11-16 §3b）；发送网格不变；暴力细分核对最大 0.9999 mm |

阈值、间隙、碰撞几何、规划器搜索密度、Pilz/OMPL 预算、运动限值、压力判据均未改。

**离线对照**：
- 记录：保存的三帧，q_start 改为 S（原起点 J6 −180°），冻结场景与原相机一致，计划不可执行。
- 环境：干净 worktree（90c01df + 本次改动），每组各跑一次；每次回放前等 1 分钟负载降到 2 以下；worker 预热另计；不设截止时间。
- 分组：B = 新循环 + 原机制；F = 新循环 + 上述四个开关，检查进程 12 个，车道 4 条。

| 帧 | B 规划 | F 规划 | 加速比 | 选中候选 | 六段审计 |
|---|---:|---:|---:|---|---|
| cda4e336 | 48.86 s | 24.94 s | 1.96× | #14 / #14，6 杯 | 全部 PASS |
| 7fc259a5 | 60.92 s | 28.99 s | 2.10× | #14 / #14 | 全部 PASS |
| 8b97fcd2 | 44.42 s | 24.65 s | 1.80× | #21 / #21 | 全部 PASS |

- 各帧两组的规划器、速度比例、发送放慢倍数和失败统计都相同。
- cda4e336 与 8b97fcd2 的接触段多 1 个发送点：并行预检改用每个候选自己的 IK 种子，接触起点的逆解有微小差别。
- 以 cda4e336 为例，各段的运动时长：

| 段 | 规划器 | 运动时长 |
|---|---|---|
| approach | PTP | 32.9 s |
| contact | LIN 0.25 倍 | 5.8 s |
| detach | LIN 0.25 倍 | 17.9 s |
| transfer | PTP | 30.3 s |
| withdraw | LIN 0.05 倍 | 25.0 s |
| return_empty | PTP | 39.8 s |

- 转运段 J1 从 37.3° 只减到 −98.6°；回程从 −98.1° 只增到 81.4°。

**F 组剩余耗时**（约 25 s）：

| 环节 | 耗时 |
|---|---|
| 候选生成（纯 Python） | 约 1.7 s |
| 并行预检 | 至 4–9 s |
| 车道规划 | 9–11 s |
| 六段审计 | 10–11 s |

车道规划的关键路径是"接触 → 退离 → 空载回程"：
- 退离在 R 姿态下 Pilz LIN 依次尝试 1.0/0.5/0.25/0.1 倍都失败，0.05 倍才通过，约 2.5 s；
- 空载回程 PTP 扫过 J1 180°，worker 在规划内按 0.5 mrad 边分辨率检查，约 3.5 s。

审计中三段采样审计约占 90 进程·秒（复审 R6），三段自适应审计约 27 进程·秒；每个原生请求还有重建工作区的固定开销（复审 R3）。

**离 2 s 仍差约 12 倍。** 后续都要改 C++ 或需要用户决定：
1. worker 按场景只建一次碰撞工作区（R3）；
2. 接触/支撑段的自适应审计：许可对逐状态精确检查，其余由位移下界证明（R6）；
3. 规划内对 Pilz 输出的检查与最终审计重复（改变规划内检查密度属于 11-16 §2/§3b 的不变项，需用户决定）；
4. S/R 固定位姿段的离线路网，每次按当前场景重检（参考 M710 静态先验；与 11-16 §6"计划不跨轮次"相关，需用户决定）；
5. 直线段速度比例不再逐级试，改为对直线几何做时间参数化；
6. 候选生成向量化（R7）；
7. 新循环的 NATIVE 复合请求（第 7 步扩展）。

验证（干净 worktree）：
- 新增 `tests/test_single_carton_start_release_cycle.py` 21 项：配置、J1 方向、退离几何、刚体移动、六段状态机与拒绝情形、规划链与世界、固定进程分配、并发审计覆盖、几何探测 ≤ 1 mm。
- 定向集合首轮 **1019 通过、2 失败、1 跳过**，两项失败都由本轮引起，已修复：
  - 并发审计测试留有旧分配规则的断言；
  - 预览颜色扩到 6 个后，原 UI 测试按全部颜色逐一检查线条。改为原 4 色不变，另加两色。
- 复跑 **1021 通过、1 跳过**（升降传感器测试缺私有布局产物，与 11-21 相同）。
- `m710_clearance_test optimized/reference` 与单箱原生组件检查 PASS。
- 详见 [verification.json](evidence/20261122_start_release_cycle/verification.json)。

证据：[report.json](evidence/20261122_start_release_cycle/report.json)。原始输出在 `outputs/start-release-cycle-20261122/`。

**未完成**：
- 现场摆 S、确认相机安装、在 S 观测；
- 至少 20 条现场样本的 p95；
- 2 s 目标；
- NATIVE 实现；
- 释放箱承接；
- 任何一段的实机执行。

无设备连接、无运动、无阀门命令，执行许可 0，物理验收 **NOT_RUN**。

## 2026-11-22 C++ 侧提速：解路径间隙判据、接触段自适应审计与请求精简

用户 11-22 先要求"继续 C++ 提速"，随后决定：请求接收与分发、机器人模型、场景管理、正逆运动学、运动规划、碰撞与间隙检查、抓放过程规则、轨迹准备与验证、任务管理与诊断，需要时都可以改成 C++。界面、配置、设备连接、网络恢复、模型推理和报告仍用 Python。迁移仍须显式开关（缺省不变），在保存记录上有等价报告才可以改为缺省，失败时报错、不静默回退。

**剖析**（cda4e336 起点 S，上一节 F 组配置，带原生计时）：
- MoveIt 规划管线默认开着 `check_solution_paths`，对 Pilz/OMPL 返回的每个点再做一次全网格相交检查，每点 9–12 ms。长 PTP 每次因此要 1.9–2.9 s，其中我们自己的间隙判据只占 0.3 s。
- 接触、脱垛、退离三段的审计逐点采样，detach 一段就要 36 进程·秒。
- 每个规划/审计请求约 0.8 MB JSON，其中 715 KB 是 worker 不读的接触面支撑点和实测箱字段。每次规划的原生记录在发送前同步写约 100 MB，完成后再写约 100 MB，合计 JSON 6.5 s、写盘 11 s（多线程累计，与车道争 GIL）。
- 每个任务约 585 次单条 IK 往返。
- 每请求重建碰撞工作区（复审 R3）只占 0.06–0.34 s，不是主因。

**新机制**（PYTHON 规划流程，均为可选开关，缺省不变）：

| 开关 | 位置 | 内容 |
|---|---|---|
| `solution_path_check=CLEARANCE_PREDICATE` | worker.cpp | 对规划器返回点只跑本请求的间隙判据（间隙 + 过程规则），不再跑 MoveIt 的网格相交检查。对 ECO65，每个间隙物体对的要求间隙都为正（2.4 mm，吸具-机器人 5 mm），豁免规则与相交检查相同（ACM 与 touch links），且在包含原网格的凸体上量距，所以间隙判据通过必然不相交。起点例外和失败状态与管线一致；作用域限 ECO65 单箱，要求间隙 > 0。 |
| `sent_path_audit=ADAPTIVE_CONTACT` | clearance.h | 接触段和带支撑段也只跳过由上一个精确点的力臂上界证明满足的物体对距离（证明不变；许可的唇边-目标对、载荷-支撑对属 ACM 豁免，不在证明内）。唇边压入与法向、密封覆盖、载荷支撑穿入、工作范围等随状态变化的单箱规则逐点精确计算，任何一项不满足即转完整精确检查。采样点与 SAMPLED 相同。 |
| `native_ik_batch` | worker.cpp `sc_ik_batch` | 一个请求带一个位姿的全部种子，worker 对每个种子运行完全相同的 `ik` 请求，按顺序返回全部结果，不提前停止。 |
| `compact_requests` | planner.py | 请求只带原生策略读取的面字段（中心、法向、u、v、尺寸）和实测箱位姿、尺寸。审计探测路径每段以 float64 `.npy` 落盘一次（发送前，带 SHA-256），各分块记录只记文件名和起止下标。 |
| `binary_transport` | planner.py | PYTHON 流程也使用协议 2 二进制帧。 |

另外，候选生成里的逐杯密封判定改为每个位姿只校验一次刚体矩阵、KD 树查询合并成一批（逐杯运算不变）。三帧候选输出逐位相同，2.1 s 降到 1.9 s。

**等价核对**（开发版 worker，`build/moveit-dev` → `install/moveit-dev`，不覆盖在用安装）：

| 核对 | 样本 | 结果 | 耗时 |
|---|---|---|---|
| 解路径检查 PIPELINE vs CLEARANCE_PREDICATE（每个请求在任务重置后各跑一次） | 本轮 86 个规划请求 | 86/86 状态与返回点逐值相同 | 79.4 → 23.1 s |
| 同上 | dev2 回放 205 个，含 9 个 Pilz 空载回程被路径检查否决、18 个 OMPL 预算耗尽 | 205/205 相同 | — |
| 同上 | 11-21 两份记录 163 个，含 4 个接近段 PTP 碰撞被否决、12 个 OMPL 预算耗尽；该记录来自另一 checkout，只重绑模型指纹，策略与几何仍由 worker 逐字节核对 | 163/163 相同 | 204.2 → 105.5 s |
| 审计 SAMPLED vs ADAPTIVE_CONTACT | 三帧接触/脱垛/退离整条探测路径，加"末端前推""起点回退"两种构造变体，共 27 例 | 27/27 判定、失败原因与首个失败点相同；其中 8 例被拒（密封面穿入、间隙不足、相交） | 182.9 → 26.9 s |

**回放耗时**（主目录 + 开发版 worker，每帧一次，每次回放前等负载降到 2 以下）：

| 帧 | 上一节 F | + 解路径间隙判据、ADAPTIVE_CONTACT | + 批量 IK、请求精简、二进制帧 |
|---|---:|---:|---:|
| cda4e336 | 24.94 s | 15.26 s | 12.57 s |
| 7fc259a5 | 28.99 s | 18.45 s | 11.87 s |
| 8b97fcd2 | 24.65 s | 14.16 s | 12.66 s |

三帧在三种配置下的选中候选、各段规划器、速度比例、发送点数和失败统计全部相同，六段审计全部 PASS。

**最新一版的剩余耗时**（约 12 s）：

| 环节 | 耗时 |
|---|---|
| 候选生成 | 约 1.4 s |
| 并行预检 | 至 3–4 s |
| 车道规划 | 5–6 s |
| 六段审计 | 2.5–3.8 s |

车道规划的关键路径仍是"接触 → 退离 LIN 降速阶梯 → 空载回程"：失败的 LIN 尝试每次约 0.19 s，主要是每请求的固定开销；此外还有 Python 端的发送网格准备与证据写盘。

**关于"Python 端是否都要改 C++"**：不需要整体翻译。上面剩下的 Python 开销主要来自数据量和往返次数，已用精简和批量处理去掉大半。下一步只需把每个候选的"规划链 + LIN 降速阶梯 + 发送网格准备 + 审计"循环做成 worker 内一个复合请求（扩展现有 `sc_composite`），每个候选约 100 次往返和 Python 侧的 prepare 都会消失，这是继续接近 2 s 的主要手段。

**验证**（干净 worktree，90c01df 之后的本次改动）：
- 定向集合首轮 **1023 通过、1 跳过**（升降传感器测试缺私有布局产物）。
- 开发版 `m710_clearance_test optimized/reference/two_level/adaptive` PASS，单箱原生组件检查 PASS。
- 新增测试：精简请求与探测路径引用、批量 IK 与逐条结果一致。

**未完成**：
- （已补做）用户随后要求安装并打开开关：确认现场工作台未运行，备份旧 worker（SHA-256 `3195bf51…`）后安装正式 `install/moveit`（新 SHA-256 `e43650a2…`）。`m710_clearance_test optimized/reference` 与单箱原生组件检查 PASS。新循环配置变体 `outputs/workbench/single_carton.start_release_cycle.json` 已打开上述开关并写明依据，改前备份 `…before-latency-switches-20261122.json`；现场在用配置未改（SHA-256 `7c3a7d59…`）。用正式 worker 和该变体（含 90 s 截止时间）离线回放 cda4e336 起点 S：14.36 s，候选 #14，六段审计 PASS，发送点与开发版测量逐一相同，执行许可 0；
- 复合请求；
- 2 s 目标；
- 至少 20 条现场样本的 p95；
- 实机执行。

证据：[report.json](evidence/20261122_cpp_latency/report.json)，原始输出在 `outputs/start-release-cycle-20261122/`（`cpp/`、`cpp1/`、`cpp2/`、`verification-cpp/`）。无设备、无运动、无阀门命令，执行许可 0，物理验收 **NOT_RUN**。

## 2026-11-23 六段循环规划 2 s 目标：第 0 步测量与第 1 步调度

任务见用户给出的 `eco65_planning_2s_prompt.md`：`prepare_plan` 入口到 `PLAN_READY` p95 ≤ 2.0 s，成功率不低于基线，不削弱任何检查。用户随后要求"做完第 1 步就停下并推送"，本节只含第 0、1 步；第 2 步以后未提交、未推送。

**测量口径**
- 保存记录离线回放（起点 S，计划不可执行）；`--frozen-scene`（8b97fcd2 重建场景，与 11-22 相同）；worker 预热另计；每次回放前等 1 分钟负载降到 2 以下；`ECO65_TIMING=1`（入口测量另加线程采样 `ECO65_PYSAMPLE=1`）；不设截止时间；每个配置每帧 5 次，基线与第 1 步按轮次交替。
- 三个数分开报：
  - 搜索：`plan_cycle.search_box` 一段（回放工具的 `planning_s` 另从取得 worker 之后算起）；
  - 搜索之后到 PLAN_READY：绑定、六个包注册摘要、`complete-plan.json`、证据 flush、`Cycle.ready`；
  - 入口到 PLAN_READY：新增 `--plan-cycle-entry`，走生产 `plan_cycle`（生命周期任务副本、搜索、注册、完整计划、flush、`finalize` 里的 `Cycle.ready`、记录提交），观测带本进程合成 LIVE 戳（与 `tools/check_step4_mechanisms.py` 相同做法），进程内许可返回后立即作废。不含工作台 `prepare_plan` 外壳的日志 flush 和视觉。
- 基线 = `59115a0`（HEAD 规划代码 + 测量工具）+ `config-base.json`（起点/释放点分离变体及其提速开关，无截止时间）；第 1 步 = `8b25f5b` + `config-s1-a10.json`。两者都用在用 worker `install/moveit`（第 0、1 步未改 C++）。

**第 0 步：现状（基线，5 次）**

| 帧 | 搜索 中位/最大 | 搜索之后→PLAN_READY | 入口→PLAN_READY |
|---|---:|---:|---:|
| cda4e336 | 9.69 / 9.87 s | 2.10 / 2.13 s | 11.76 / 11.98 s |
| 7fc259a5 | 11.39 / 11.59 s | 2.14 / 2.17 s | 13.57 / 13.77 s |
| 8b97fcd2 | 10.18 / 10.24 s | 2.18 / 2.20 s | 12.36 / 12.45 s |

另用 `measure_plan_tail` 的回放（`base5`，5×3）：`planning_s` 中位 10.05 / 11.80 / 10.57 s，最大 13.79 / 14.06 / 14.57 s（这一组方差大，有两轮整体偏慢）；等效尾部 2.14–2.57 s。

- 搜索内各阶段（中位）：候选生成 1.33–1.35 s；预检 1.27–2.80 s；车道等待 4.14–4.55 s；验证 2.65–2.97 s（其中并发审计 1.49–1.80 s，持力后检等 0.96–1.17 s）。
- 搜索之后约 2.1 s，全部是 Python：六个包的规范 JSON 摘要 0.64–0.67 s；证据 flush 0.68–0.72 s，基本就是 46 MB `complete-plan.json` 的序列化（0.65–0.69 s），写盘只要 0.03 s；`Cycle.ready` 对整份计划再做一次摘要 0.70–0.75 s。
- 逐请求开销（15 次回放全部请求的中位数）：

| 请求 | 墙钟 | 固定开销 | 其中工作区 | 场景复制+ACM | 网格检查 | worker 其他 | Python 序列化 | 请求体 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 终态预检 validate | 0.148 s | 0.149 s | 0.074 | 0.013 | 0.009 | 0.023 | 0.008 | 279 KB |
| 失败的规划 | 0.177 s | 0.154 s | 0.068 | 0.013 | 0.008 | 0.024 | 0.008 | 293 KB |
| 成功的规划 | 0.383 s | 0.147 s | 0.063 | 0.012 | 0.008 | 0.023 | 0.007 | 289 KB |
| 审计分块 | 0.915 s | 0.256 s | 0.079 | 0.015 | 0.010 | 0.031 | 0.052 | 1.76 MB |

  - 工作区构造中几何准备只有 1–2 ms，其余是 900 个物体、约 22 万有效对 / 16.8 万豁免对的逐对过滤和两级/自适应准备。
  - 新发现：每个请求约 280 KB 里有 263 KB 是 12 个吸盘的 CAD 轮廓，worker 在 init 时已绑定，每次只做逐字节比对；Python 端每个请求要为它做 PENDING 记录、二进制帧编码和最终记录三次序列化。
- 审计（选中候选，中位）：approach/transfer/return_empty（ADAPTIVE）探测 1.9–5.5 万个状态，精确检查 650–730 个，每个精确点 2.2–2.8 ms；contact/detach/withdraw（ADAPTIVE_CONTACT）精确 145–360 个，每个 3.9–6.7 ms（含逐点单箱规则）。`adaptiveConstraints` 的单独耗时本轮未拆分。
- Python 线程：入口测量全程 Python 线程 CPU 合计 10.2–11.8 s，墙钟 12.0–13.8 s，GIL 接近饱和。主要线程：规划任务线程（候选生成、注册摘要、`Cycle.ready`）3.8–4.0 s，证据线程 1.8–2.4 s，车道 1.9 s，车道内段链 1.5–1.7 s，预检 0.4–1.3 s。证据队列在搜索期间多数时刻为 0–9 条，flush 本身不长，长的是完整计划的序列化。
- 持力后检对脱垛和转运约 9600 个发送点逐点调用 Python FK，单线程约 2.9 s（核实了审阅里的事实 9）。

可回放记录：`outputs/` 下有观测、RGB-D 和掩码的记录共 42 个文件夹。与当前起点同一类（J1≈81°，11-17 之后）的独立帧 21 个：原有 3 个起点 S 记录，本次按同一规则（J6 −180°）新做 18 个（`outputs/planning-2s-20261122/records/`）。11-11～11-14 的 15 个是旧现场/旧起点，26ff3c7d 起点不同，未纳入。

审阅推断的核对：
- "车道阶段比原生请求多出的约 3 s 在 Python 侧"：**证实**。入口全程 Python 线程 CPU 达墙钟的 85%；第 1 步把车道从 4 条减到 1 条、Python CPU 降约 3.4 s，车道等待随之缩短约 1 s。
- "固定开销的主要成分是逐对枚举加按名字查 ACM"：**部分证实**。工作区构造是最大单项（约占固定开销一半），但其余一半来自请求拷贝与几何比对（worker 其他 0.023 s）、场景复制 0.013 s、网格检查 0.008 s、Python 序列化与传输；另有审阅未提到的 263 KB 轮廓重复传输。
- "审计精确点多是因为按组的约束过于保守"：本轮**未评估**（第 4 步）。
- "search_box 之后到 PLAN_READY 在秒级"：**证实**，约 2.1 s，单这一段就超过 2 s 目标。

**第 1 步：调度（只改 Python，判定不变）**

| 开关 / 改动 | 内容 |
|---|---|
| `pipelined_audits` + `pipelined_audit_workers` | 固定一部分常驻 worker 只做审计，车道不向它们发请求。首位候选（尚未结论的最高优先级候选）每段一规划完就按块排队审计；首位候选失败后下一个成为首位，已规划的段立即排队。规划全部结束后才下结论：规划失败即候选失败（审计结果作废）；否则按原来"探测路径短的先看"的顺序取第一个被拒的审计（脱垛/转运换下一个脱垛方案，其他段候选失败），再做持力后检。车道分配与 `parallel_candidates` 相同（rank % 车道数，固定 worker 组），每个规划 worker 的请求历史与 OMPL 结果可复现。 |
| `early_scene_upload`（需 `scene_handles`） | 候选生成前就向所有常驻 worker 并行上传本任务场景，原本首个请求才懒上传。 |
| 持力后检批量 FK | 同一 URDF 链、同一运算顺序在堆叠数组上计算，与逐点 `CoordinateModel.tcp` **逐位相同**（含有限性与官方限位检查）。 |
| 候选生成复用密封检查 | `candidate_contact_check` 的密封部分就是刚算过的同一 `seal_check`（同位姿、杯环、法向、缺省余量/间隙），直接复用，不再重建 k-d 树重算。21 个记录全部 17 个箱的候选输出（完整 JSON 的 SHA-256）与 HEAD 相同，生成合计 61.4 s → 46.6 s。 |

后两项是逐位相同的计算重写，与 11-22 候选生成的逐杯批量化同类，未设开关。审计 worker 数用两帧（cda4e336 / 7fc259a5）各一次的探索选定：10 个审计进程 + 1 条 3 进程车道 8.56 / 8.37 s；4 个 + 3 条车道 8.25 / 10.51 s；7 个 + 2 条车道 10.78 / 12.24 s（这两次与建 worktree 的磁盘负载重叠，可能偏慢）。取最大值最小的 10 个。车道少则 GIL 争用少，代价是首选候选失败时后续候选串行规划。

结果（5 次）：

| 帧 | 搜索 基线 → 第 1 步 | 搜索之后→PLAN_READY | 入口→PLAN_READY 中位 | 最大 |
|---|---:|---:|---:|---:|
| cda4e336 | 9.69 → 6.25 s | 2.10 → 2.07 s | 11.76 → **8.33 s** | 11.98 → 8.40 s |
| 7fc259a5 | 11.39 → 7.66 s | 2.14 → 2.10 s | 13.57 → **9.79 s** | 13.77 → 9.84 s |
| 8b97fcd2 | 10.18 → 6.51 s | 2.18 → 2.15 s | 12.36 → **8.65 s** | 12.45 → 8.74 s |

- 各阶段（中位）：候选生成 1.33–1.35 → 0.98–0.99 s；预检 1.27–2.80 → 1.22–2.67 s（提前上传只省 0.04–0.13 s）；车道等待 4.14–4.55 → 3.13–3.25 s；验证 2.65–2.97 → 0.65–0.99 s（审计已与规划重叠，剩下的是最后一段的审计尾巴和持力后检）。尾部未动。
- Python 线程 CPU 10.2–11.8 → 6.8–8.4 s。
- 等价核对（每帧 5 次对基线第 1 次）：选中候选、脱垛方案、各段规划器与速度比例、发送放慢倍数、发送点数、失败统计**全部相同**；六段发送轨迹逐点最大差 **0**；六段审计全部 PASS。证据字段的差异：自适应审计在分块边界重新取锚点，精确检查点数略有不同（如 cda4e336 transfer 719 → 726、withdraw 145 → 142）；被取代段的审计记录文件可能多写一次后被覆盖。

**失败样本（18 个新起点 S 记录，基线与第 1 步各 1 次，入口到返回）**

| 类别 | 记录 | 基线 | 第 1 步 a10 | 第 1 步 a4 |
|---|---|---:|---:|---:|
| 无可规划箱（不进入规划） | 045e08d1、22424c79、bd23329a、d6d985f1（无箱）、b8992c09（几何未定） | — | — | — |
| 原位包络即与场景重叠 | 075ea6ff、31e46172、5eab967d、67dbcaac、6e13d059、9b51a37e、bb81d99e、fd9ebc00 | 0.07–0.19 s | 0.07–0.19 s | — |
| 预检中目标在原位被阻挡 | 829d69ef | 2.88 s（崩溃，见下） | 2.42 s | — |
| 全部候选规划后失败 | f7ec9d1a | 46.1 s | 107.7 s | 53.7 s |
|  | 313f32ad | 95.0 s | 239.7 s | 118.2 s |
|  | fba38e25 | 96.4 s | 250.1 s | 129.4 s |
|  | 6966ce4b | 136.2 s | 396.7 s | 175.5 s |

- 21 帧里成功 3 帧（即上面三帧），18 个新记录无一成功；两组的失败统计逐项相同（829d69ef 除外）。
- 最后一类是 11-17 的四帧，每个候选都要把脱垛方案、OMPL 回退试完。以 6966ce4b 为例：99 次 OMPL 回退全部用满 5 s 预算（`NATIVE_SOLVER_BUDGET_EXHAUSTED`，合计约 500 s worker 时间，0 次成功），655 次 Pilz 失败；候选生成本身 7–9 s。
- **第 1 步在这类帧上变慢**：基线 4 条车道分摊候选，a10 只剩 1 条车道，慢 2.3–2.9 倍；a4（3 条车道 + 4 个审计进程）慢 17–35%。流水审计要从规划车道划出进程，成功帧上的收益是用失败帧的吞吐换来的。所以本轮**不建议在变体配置里打开 `pipelined_audits`**，开关保持缺省关闭，变体配置未改。可行的改法（未做）：审计块不独占进程，而是插到空闲的规划进程上；或先解决失败分支本身（E 项 OMPL 回退、第 6 步让注定失败的候选尽早否决）。
- **既有缺陷（HEAD，本轮未修）**：基线跑 829d69ef 时得到 `KeyError: 0` 而不是"目标在原位被阻挡"。原因在 `parallel_screen`：某候选触发 `TargetBlocked` 后其他预检车道被取消，被取消的请求抛出 `RuntimeError`（不是 `ValueError`），该车道线程直接结束、没有登记它的候选，随后按候选取结果时报 `KeyError`。与时序有关，第 1 步那次碰巧没有触发。影响打开 `parallel_screening` 的配置（起点/释放点分离变体打开了，在用现场配置没有）。

**离 2 s 还差多少**（第 1 步后，成功帧中位）：入口到 PLAN_READY 8.3–9.8 s，约 4–5 倍；全部候选失败的帧 46–136 s（基线），这一类决定 p95。按环节：搜索之后 2.1 s；候选生成 1.0 s；预检 1.2–2.7 s；车道 3.1–3.3 s；验证 0.65–1.0 s。工作树里已写好但**未提交、未做 5 次测量**的第 2 步及尾部改动（`process_geometry_ref`、LIN 阶梯单请求、工作区按名字对记忆、结构化计划摘要、二进制完整计划记录）留待下一轮单独测量和提交。

验证（第 1 步提交 `8b25f5b` 的干净 checkout）：
- 定向集合（同 11-22 命令）首轮 **1031 通过、1 跳过**（升降传感器测试缺私有布局产物，与之前相同）。开发中新测试文件首轮曾有 1 项失败，是测试本身的假 worker 未声明 `scene_handles` 能力，已改测试后通过。
- `build/moveit/m710_clearance_test optimized/reference` 退出码 0；用在用 worker 跑第 1 步代码的单箱原生组件检查 PASS。
- 新增 `tests/test_single_carton_planning_2s.py` 6 项：开关校验；流水审计与顺序核对得到相同计划，规划与审计 worker 不相交，每段探测路径被连续分块恰好覆盖一次；四种被拒组合下与"短路径先看"的结论相同；提前上传到达每个 worker；批量 FK 逐位相同。

**未做 / 未验证**
- 第 2–6 步；A–F 各项待用户决定，本轮未走到。
- 车道/审计进程的分法只做了单次探索和失败帧单次对比，未做 5 次；不改变失败帧吞吐的审计调度方式未实现。
- `parallel_screen` 取消竞态（见上）未修。
- 至少 20 条现场样本的 p95；现场实机。

证据：[report.json](evidence/20261123_planning_2s_step1/report.json)、[verification.json](evidence/20261123_planning_2s_step1/verification.json)；原始输出在 `outputs/planning-2s-20261122/`（`base5/`、`base-entry/`、`s1-entry/`、`scan-*`、`verification-step1/`）。无设备连接、无运动、无阀门命令，执行许可 0，物理验收 **NOT_RUN**。

## 2026-11-23（续）六段循环规划 2 s 目标：第 2 步测量、第 4/5 步与调度改进

接上节。本轮做了：第 2 步的 5 次测量与等价核对；修了两个缺陷；第 5 步候选生成；第 4 步审计约束的验证；几项调度和原生改进；A–F 的离线诊断。第 3 步（进程内原生候选循环）**没有做**，原因和估计见文末。所有新机制都是显式开关、缺省关闭，在用现场配置和起点/释放点分离变体都未改；原生改动只编进开发版前缀（`install/moveit-dev`、`moveit-dev2`、`moveit-dev3`），正式 `install/moveit` 未动。

**缺陷修复**
- `structured_plan_digest` 一打开就崩：计划里有 `numpy.float64` 字段，树摘要按 `type(x) is float` 判断而拒收（规范 JSON 摘要能接受，因为它是 float 子类）。第一次冒烟回放即返回 NO_PLAN。改为与 `json.dumps` 一致，并保证"摘要 = JSON 往返后的摘要"（c5aeb2c，加回归测试）。上一轮 901ed41 提交的这个开关此前从未在回放上跑通过。
- `parallel_screen` 取消竞态（上节记录的 `KeyError: 0`）：被取消的预检请求抛 `RuntimeError` 时记为 STOPPED，其他错误记为 ERROR，全部车道结束后依次抛出目标级阻挡、取消、错误（dc5d9ff，加回归测试）。

**第 2 步测量**（采样器开，与第 1 步同口径；代码 c5aeb2c，开发版 worker `install/moveit-dev` = 901ed41 原生代码；每帧 5 次，按轮次交替；入口到 PLAN_READY）

| 配置 | cda4e336 中位 / 最大 | 7fc259a5 中位 / 最大 | 8b97fcd2 中位 / 最大 | 搜索之后→PLAN_READY（中位） |
|---|---:|---:|---:|---:|
| 基线（第 1 步报告） | 11.75 / 11.98 s | 13.57 / 13.77 s | 12.36 / 12.45 s | 2.10–2.18 s |
| 第 1 步 a10（第 1 步报告） | 8.33 / 8.40 s | 9.79 / 9.84 s | 8.65 / 8.74 s | 2.07–2.15 s |
| b0 | 11.02 / 12.48 s | 12.61 / 13.17 s | 11.18 / 11.22 s | 2.09–2.21 s |
| b2 | 9.10 / 9.33 s | 10.17 / 11.25 s | 9.91 / 11.20 s | 2.02–2.14 s |
| b3 | 7.61 / 7.66 s | 8.62 / 8.75 s | 7.76 / 8.26 s | 0.49–0.50 s |
| s3 | 5.54 / 5.82 s | 6.09 / 6.40 s | 5.67 / 5.76 s | 0.48–0.49 s |

- b0 = 起点/释放点分离变体原有开关（第 1 步的逐位等价改写和原生按名字对记忆是无条件的）；b2 = b0 + `early_scene_upload` + `process_geometry_ref` + `native_lin_ladder`；b3 = b2 + `structured_plan_digest` + `binary_plan_record`；s3 = 第 1 步保留进程流水审计配置（10 个审计进程、1 条车道）+ 上述四个开关。
- 各段（中位）：`process_geometry_ref` + LIN 阶梯单请求使预检 1.3 → 0.9 s、车道 4.3 → 3.0 s；结构化摘要 + 二进制计划记录使搜索之后 2.1 → 0.5 s（6 个包摘要 0.62 → 0.15 s，`Cycle.ready` 0.67 → 0.18 s，完整计划写盘改为 JSON 骨架 + 内容寻址 `.npy`）。
- 每请求固定开销（b2）：端点校验 0.149 → 0.088 s，其中工作区构造 0.044 s、场景复制 + ACM 0.013 s、网格检查 0.008 s；规划请求里最大的单项是规划器返回路点的间隙判据，中位 140 ms。
- 等价核对：60 次回放的选中候选、脱垛方案、各段规划器与速度比例、发送放慢倍数、发送点数、失败统计与基线**全部相同**，六段发送轨迹逐点最大差 **0**，六段审计全部 PASS。证据字段的差异：LIN 阶梯的各档尝试记在一个请求的 `lin_retry` 里，`mtc_attempt_index`、`pipeline_calls` 与逐档请求时不同。
- 失败帧（b3，1 次）：入口到返回 829d69ef 2.0 s、f7ec9d1a 31.9 s、313f32ad 74.4 s、fba38e25 76.7 s、6966ce4b 116.1 s（基线 2.9 / 46.1 / 95.0 / 96.4 / 136.2 s；b0 2.3 / 41.8 / 89.4 / 89.8 / 131.2 s），结局全部 NO_PLAN，与基线相同。b0 在 829d69ef 上再次出现 `KeyError: 0`（c5aeb2c 尚未含竞态修复；b3 那次碰巧没有触发），修复后的结果见队列 3。

**新机制与改写**

| 项 | 开关 | 内容 | 判定 |
|---|---|---|---|
| 第 5 步候选生成 | 无（逐位等价改写） | 吸盘环点合并成一个数组做变换与投影（3000 个随机位姿上逐环逐位相同）；k-d 树只查询通过矩形/间隙/角度精确检查的吸盘，查询上界设在支撑半径之上，环点未覆盖就不查边距带；环点列表每次调用只转换一次；每个面只建一棵树 | 21 个记录全部 17 个箱的候选完整 JSON SHA-256 与改前相同；合计 45.2 → 18.8 s，成功帧每箱 0.93 → 0.28 s |
| 首请求凸体预建 | 无（同一缓存，提前建） | worker 初始化时就建好 TWO_LEVEL 工作区复用的 715 个机器人/吸具凸体进程缓存，原来由每个 worker 的第一个请求付 0.2–0.3 s | cda4e336 每个 worker 首个校验 287–422 → 75–122 ms；clearance 测试与原生组件检查 PASS |
| 空闲推测进程上的流水审计 | `pipelined_audit_mode=IDLE_SPECULATIVE_WORKERS` | 不划出审计进程，保留 4 条车道；首位候选的审计块在其他车道进程的请求间隙执行，推测性车道在请求边界让路；首位候选失败后其审计作废。规划请求在各自固定进程上的顺序不变 | 假 worker 测试：1/2 条车道与顺序搜索同一计划，四种被拒组合与"短路径先看"结论相同 |
| 解释器切换间隔 | `python_switch_interval_s` | 只在规划期间把 GIL 切换间隔调小，返回时恢复 | 只影响调度 |
| 提前持力后检 | `early_holding_postcheck` | 在等审计时就计算持力后检，审计全部通过后才按原顺序采用；审计被拒则丢弃、不写证据 | 三种情况（通过/持力不足/审计被拒）、顺序与流水两种调度下结局相同 |
| 物体对列表缓存 | `workspace_pair_cache` | worker 进程内按（场景指纹、allowed pairs、附着物 id 与 touch links、间隙策略）缓存过滤后的物体对列表，物体序列签名也一致才复用；任务重置时清空 | `ECO65_VERIFY_PAIR_CACHE=1` 下两帧回放每次命中都与直接计算逐项一致；命中率只有 31% / 55%（每个 worker 对每种阶段上下文只见一两次），收益有限 |
| 发送网格准备放进子进程 | `prepare_processes`（1–8） | 常驻 spawn 子进程池执行同一个 `prepare`（五次插值 + GEOMETRIC 探测网格），输入输出按值传递，Python 主进程不再在 GIL 下算它 | 队列 4 的 39 次回放（b7n / b9n / b8n）发送点逐点差 0；车道等待 −0.65～−0.87 s |
| 按实体的自适应约束（第 4 步） | `adaptive_constraints=PER_BODY` | 近距离物体对 / 运动实体各用自己的下界与力臂，按 1/3/10/25 mm 余量分桶合并；每组保留"50 mm 上限 × 组力臂"兜底 | 见下 |

**尝试后未采用**：规划器返回路点的自适应判据（`CLEARANCE_PREDICATE_ADAPTIVE`，用审计的力臂下界跳过可证明的路点）。在 445 个保存的 Pilz 请求上状态、返回点、无效路点下标与首个失败全部相同，但只有 10–34% 的路点能被证明（Pilz 路点间距相对障碍附近的余量太大），记录模式与锚点约束的开销大于省下的检查：80.2 → 84.9 s。补丁未提交，留作证据。

**第 4 步：审计**
- 审阅推断"精确点多是因为组内最小间隙 × 组内最大力臂过于保守"：**部分证实**。按实体约束在三帧 × 六段 × 三种路径（原路径、末端前推、起点回退）54 例上与 SAMPLED 的判定、失败原因、首个失败边/比例/状态/物体对**全部相同**（含 8 例被拒），精确检查 23582 → 19678（−16.6%，转运段约 −35%）。但逐对建约束（未分桶）时每个探测状态的证明要遍历几百条约束，反而更慢；分桶后总审计耗时基本持平（转运段 −6% 到 −22%，其余持平）。不建议改缺省。
- 合成测试（`m710_clearance_test adaptive` 扩展）：按实体证明的 10370 个样本全部通过精确复检，组约束能证明的样本按实体约束都能证明，600 条随机路径与 SAMPLED 判定、首个失败点相同。

**队列 3 / 4 测量**（不开线程采样器；队列 3：代码 b37f01f，worker `install/moveit-dev2` = 第 2 步原生 + 首请求凸体预建，12:50 提前停止，b3ni / b4ni / b5ni 各只有 1 次；队列 4：代码 a144fe0，worker `install/moveit-dev3` = 92824fe 原生；b3n 第 1–2 次来自队列 3、第 3–5 次来自队列 4，两者新开关都关闭；入口到 PLAN_READY，中位 / 最大）

| 配置 | 次数 | cda4e336 | 7fc259a5 | 8b97fcd2 | 车道等待（中位，三帧） | 校验（中位，三帧） |
|---|---:|---:|---:|---:|---:|---:|
| b3n | 5 | 6.30 / 6.69 s | 7.27 / 7.38 s | 6.88 / 6.97 s | 2.73 / 3.31 / 3.20 s | 2.05 / 1.71 / 2.02 s |
| b7n | 5 | 5.43 / 5.54 s | 6.35 / 6.65 s | 5.82 / 5.89 s | 2.08 / 2.44 / 2.45 s | 1.89 / 1.70 / 1.92 s |
| **b9n** | 5 | **5.13 / 5.24 s** | **5.92 / 5.96 s** | **5.25 / 5.39 s** | 2.05 / 2.47 / 2.27 s | 1.69 / 1.34 / 1.50 s |
| b8n | 3 | 5.38 / 5.52 s | 6.35 / 6.46 s | 5.56 / 5.71 s | 3.03 / 3.37 / 3.15 s | 0.87 / 0.82 / 0.90 s |
| b3ni | 1 | 6.34 s | 7.55 s | 7.08 s | 2.47 / 3.37 / 3.52 s | 2.42 / 2.02 / 2.05 s |
| b4ni | 1 | 6.83 s | 7.50 s | 7.16 s | 3.99 / 4.01 / 4.56 s | 1.33 / 1.29 / 1.03 s |
| b5ni | 1 | 6.58 s | 7.59 s | 7.01 s | 4.54 / 4.54 / 4.17 s | 0.54 / 0.75 / 1.32 s |

- 配置：b3n = b3（不开采样器）；b3ni = b3n + `python_switch_interval_s=0.0005`；b4ni = b3ni + `pipelined_audits` + `pipelined_audit_mode=IDLE_SPECULATIVE_WORKERS`；b5ni = b4ni + `early_holding_postcheck`；b7n = b3n + `prepare_processes=4`；b9n = b7n + `early_holding_postcheck` + `adaptive_constraints=PER_BODY` + `workspace_pair_cache`；b8n = b5ni + `prepare_processes=4`。各配置相对起点/释放点分离变体文件的差异与 SHA-256 见 `configs.json`（回放配置按测量规程去掉了 `planning_deadline_s`；变体文件本身未改）。
- 等价核对：队列 3 / 4 共 63 次回放，选中候选、脱垛方案、各段规划器与速度比例、发送放慢倍数、发送点数、失败统计与基线**全部相同**，六段发送轨迹逐点最大差 **0**；全部到达 PLAN_READY（六段审计全部 PASS 是其前提）。同一配置内各次的判定也全部相同。
- b3 → b3n（7.61 → 6.30 s 等）主要在前段：候选生成 1.00 → 0.27 s（第 5 步 + 不开采样器）、预检 0.9 → 0.6 s（首请求凸体预建 + 不开采样器）；车道与校验基本不变。采样器本身的开销没有单独测。
- **`prepare_processes`（b3n → b7n）是本轮最大的单项收益**：车道等待 −0.65～−0.87 s，入口到 PLAN_READY −0.87～−1.06 s，直接证实 GIL 把 `prepare` 放大了 10–20 倍。
- b7n → b9n 再 −0.30～−0.57 s，主要来自提前持力后检（校验里持力部分 0.31–0.43 → 0.01–0.02 s），8b97fcd2 的车道等待另少 0.18 s；按实体约束与物体对缓存在并发审计上测不出（1.59 / 1.31 / 1.48 → 1.61 / 1.33 / 1.50 s），与前面单独核对时"精确点 −16.6%、总审计耗时持平"一致。
- 空闲推测进程上的流水审计（b4ni / b5ni / b8n）：校验阶段降到 0.5–1.3 s，但车道等待增加 0.6–2.1 s（审计块与规划请求抢 CPU 和 GIL），b4ni / b5ni 相对 b3ni 为 −0.07～+0.49 s（各 1 次）；加上 `prepare_processes` 后（b8n）与 b7n 持平或略好，三帧都不如 b9n。不建议采用。
- `python_switch_interval_s`（b3ni 1 次对 b3n 5 次中位）：6.34 / 7.55 / 7.08 对 6.30 / 7.27 / 6.88 s，没有收益。
- 尝试后未采用：并发审计按实测各段审计耗时重新分配进程子集（`audit_cost_estimate=MEASURED_20261123`，配置 b10），两帧各 1 次，并发审计 1.58 / 1.98 s，同帧 b9n 为 1.69 / 1.57 s，没有改善；代码已撤回，未提交。

**剖析结论（现在时间花在哪里）**

最好配置 b9n 的中位（cda4e336 / 7fc259a5 / 8b97fcd2）：

| 阶段 | cda4e336 | 7fc259a5 | 8b97fcd2 | 说明 |
|---|---:|---:|---:|---|
| 入口 → 车道启动 | 0.98 s | 1.58 s | 0.99 s | 其中候选生成 0.26 s、预检 0.58–1.22 s；7fc259a5 预检了 22 个候选（cda4e336 9 个）才凑满 4 条车道，整次回放原生请求 196 对 104 |
| 车道等待 | 2.05 s | 2.47 s | 2.27 s | 选中候选关键链上的原生请求合计约 0.9 s（b3 上量得），其余是 Python 间隙、发送网格准备的排队与等待 |
| 校验 | 1.69 s | 1.34 s | 1.50 s | 并发审计 1.33–1.61 s；持力后检已提前算完 |
| 搜索结束 → PLAN_READY | 0.44 s | 0.44 s | 0.45 s | 6 个包摘要、注册、二进制计划记录、`Cycle.ready` |
| 入口 → PLAN_READY | 5.13 s | 5.92 s | 5.25 s | |

**审阅推断核对（更新）**
- "车道阶段多出的约 3 s 在 Python 侧"：证实（上节）；本轮进一步定位并部分消除：GIL 下 I/O 与原生回复后重新拿 GIL 要排队，73 次 PENDING 记录写盘合计 1.66 s（数据只有 2.2 MB），单线程 23–83 ms 的 `prepare` 在回放里变成 0.06–0.6 s；把它移到子进程后车道等待少 0.65–0.87 s。
- "固定开销的主要成分是逐对枚举加按名字查 ACM"：部分证实，见上节；按名字对记忆和物体对缓存之后，工作区构造仍占端点校验 0.088 s 中的一半，缓存命中率受 worker 分散限制。
- "审计精确点多是因为按组约束保守"：部分证实，见第 4 步。
- "search_box 之后到 PLAN_READY 在秒级"：证实（上节 2.1 s），本轮降到约 0.5 s。

**A–F：离线诊断数据（待用户决定，未实施，诊断未进入任何配置）**

- **A 退离方向改为吸具自身法向**：只有空载回程链是关键链时有收益。b3 三帧各 5 次：cda4e336 空载链比转运链晚完成 0.35–0.64 s，退离若能在接触前规划约可省接触段时长（约 0.3 s）；7fc259a5 转运链才是关键链（空载链早 0.29–0.61 s，收益 0）；8b97fcd2 两链相差 −0.39～+0.15 s。跨轮次复用另涉及 11-16 §6。我的建议：暂不做。
- **B 规划内逐路点间隙判据并入审计**：b3 回放（3 帧 × 5 次）全部规划请求的判据耗时中位：contact 90 ms、detach 200 ms、transfer 187 ms、withdraw 102 ms、return_empty 150 ms、approach 246 ms；关键链 contact→detach→transfer 合计约 0.48 s。成功帧上判据一次也没有否决（三帧各 1 次，73 个规划请求）。失败帧（基线，4 帧）上，转 OMPL 的 PTP 几乎都是被判据否决的：approach 79 次 PTP 中 78 次被否决、转 OMPL 78 次；transfer 69 次中 68 次、转 OMPL 69 次；return_empty 79 次中 79 次、转 OMPL 79 次；detach LIN 被否决 166 次。并入后这些 PTP 不再转 OMPL，失败改在审计发现，失败原因标签改变；保存记录上这些回退 0 次成功，结局预计相同，但未逐例重放验证。发送轨迹已包含全部路点并被稠密审计。另试过不改语义的加速（用力臂下界跳过可证明的路点），无收益，见上。
- **C prepare 的等价验收方式**：第 3 步没有开始，本轮没有走到，无新数据。
- **D 直线段用时间参数化代替降速阶梯**：三帧 contact/detach/withdraw 的阶梯剖面在节点处只能再均匀压缩 1.0–1.6 倍（已接近关节限值）；发送时为消除节点间插值超限又放慢 ×2.0，时长翻倍。直接沿直线做时间参数化，估计发送时长缩到约 40–60%（退离 25 s → 约 10 s，脱垛 17.9–31.9 s → 8.8–15.4 s）。GEOMETRIC 探测网格与时间缩放无关，审计不变；对规划延迟只减少 `prepare` 与持力后检的点数，收益小，对节拍收益明显。
- **E 2 s 截止时间下的 OMPL 回退**：基线失败帧回放里 226 次 OMPL 回退（approach 78、transfer 69、return_empty 79），0 次成功（216 次预算耗尽、10 次请求失败），中位 5.12 s，全部出现在失败帧上；b3 / b3n / b9n 也各 226 次、0 次成功。跳过回退的离线诊断（回放工具 `--diagnostic-skip-ompl`）：b9n 配置，5 个失败帧各 1 次：结局全部仍是 NO_PLAN，失败统计（各类别计数与原因）与带回退的 scan-b9n **逐项相同**；入口到返回 f7ec9d1a 25.8 → 11.9 s、313f32ad 65.6 → 19.4 s、fba38e25 67.5 → 19.2 s、6966ce4b 106.5 → 24.9 s（分别少跑 32 / 71 / 73 / 99 次回退），829d69ef 没有回退（1.0 s 不变）。成功帧上从未触发回退；2 s 截止时间内也放不下一次 5 s 预算的 OMPL 搜索。可选：(a) 维持现状，截止时间到时报预算耗尽并给出未搜候选数；(b) 截止时间下剩余时间不足 OMPL 预算时不启动回退，该候选记为未搜（不是不可行），其他不变；(c) 被判据否决的 PTP 不再转 OMPL（与 B 相连）。我的建议是 (b)：不改变任何判定，只把搜不完如实记为未搜。
- **F PLAN_READY 前必须落盘的证据范围**：第 2 步之后 flush 只比计划记录本身的写盘多约 0.01 s（b3：flush 0.12 s，其中二进制计划记录 0.11 s），按原文收窄已几乎没有收益。

**离 2 s 还差多少**

- 成功帧（b9n）：中位 5.13 / 5.92 / 5.25 s，最大 5.24 / 5.96 / 5.39 s；目标 p95 ≤ 2.0 s，**还差 3.1–4.0 s，未达到**。相对第 1 步基线（11.75 / 13.57 / 12.36 s）约 −56%，但基线带线程采样器、b9n 不带，下降里含采样器开销（未单独测）。成功率：3 个成功帧 15/15 到达 PLAN_READY，失败帧结局与基线相同，不低于基线。
- 按阶段：车道等待 2.05–2.47 s（关键链原生时间约 0.9 s）、审计 1.33–1.61 s、入口到车道启动 1.0–1.6 s、尾部 0.44 s。推算（未测）：即使第 3 步把车道降到原生关键链（约 1.0 s）、预检降到约 0.3 s、尾部降到约 0.2 s，合计仍约 3.2 s；要到 2 s 还需要审计再少约 1 s 或与规划重叠（GIL 下的共享流水已证明不行，需在原生线程里做），以及 B 项把规划内判据（关键链上约 0.5 s）并入审计。
- 失败帧（b9n，1 次）：入口到返回 829d69ef 1.0 s、f7ec9d1a 25.8 s、313f32ad 65.6 s、fba38e25 67.5 s、6966ce4b 106.5 s（基线 2.9 / 46.1 / 95.0 / 96.4 / 136.2 s）；不跑 OMPL 回退时 1.0 / 11.9 / 19.4 / 19.2 / 24.9 s，剩下的是失败帧要把全部候选的六段规划搜完。2 s 截止时间下这些帧会以预算耗尽结束（未搜候选计数可见），不会被报成不可行。

**第 3 步为什么没做**

第 3 步要把"预检 → 六段规划 → 发送网格（含 GEOMETRIC 探测网格）→ J1/腕部规则 → 审计 → 持力后检"放进一个进程内用线程完成，Python 只发一个请求。现有 `sc_composite` 只覆盖四段流程，C++ `native_prepare` 没有 GEOMETRIC 网格，持力后检、J1 方向、释放后场景、IK 分支回退只有 Python 实现；按规则还要先在保存记录上做等价报告，并先解决 C 项。这是多日工作量，本轮没有开始，以免留下半成品。按本轮剖析，它针对的是：车道阶段的 Python 间隙（选中候选关键链的原生请求合计约 0.9 s，而车道等待在 b9n 上仍有 2.1–2.5 s）、预检的逐请求往返（约 0.4 s）和尾部的包摘要（约 0.3 s）。

**验证**

- 最终代码 HEAD a144fe0 的干净分离检出（`/tmp/eco65-2s-wt`），原生用 `install/moveit-dev3`（= 92824fe 原生；a144fe0 只改 Python）：`m710_clearance_test` optimized / reference / adaptive / two_level 全部 PASS；单箱原生组件检查 PASS；定向 pytest（55 个文件，不加载 ROS 环境）**首次运行 1056 passed、1 skipped**（跳过的是需要私有布局产物的升降传感器测试，与之前相同）。
- 92824fe 上的首次运行在加载了 ROS 环境的 shell 里收集出错（launch 测试插件缺 `lark`），日志保留为 `verification-final/pytest-collection-error-ros-env.log`；不加载 ROS 环境重跑 1054 passed、1 skipped。每个原生提交前的 clearance 与原生组件检查在 `outputs/planning-2s-20261122/verification-*`。
- 正式 worker `install/moveit/lib/m710_moveit_backend/m710_moveit_worker` 的 SHA-256 仍为 e43650a2…（与第 1 步记录相同），未覆盖；在用现场配置与起点/释放点分离变体文件未改。

**未做 / 未验证**

- 第 3 步未做，C 项因此没有走到；A、B、D、E、F 未实施，等用户决定。
- 新开关都没有进起点/释放点分离变体配置（变体配置未改），只在离线回放上测量；至少 20 条现场样本的 p95 仍未做；现场实机未做。
- "请求内不再拷贝 world JSON"（第 2 步清单最后一项）未做：句柄展开时仍把约 76 KB 的 world 复制回请求，未单独计时，归在 worker 其他开销（中位约 20 ms，含解析）里。
- 释放后场景（withdraw / return_empty）没有场景句柄，每个 worker 第一次见到时整份导入（中位 35 ms）。
- 物体对缓存和按实体约束只在 b9n 里与提前持力后检一起测了 5 次，没有单独测；从阶段数据看它们的墙钟收益接近 0。
- `prepare_processes` 只测了 4 个子进程，没有扫进程数；失败帧每个配置只跑 1 次。
- 正式 worker 未更新；本轮新提交尚未推送。

证据：`docs/evidence/20261123_planning_2s_step2/`（`report.json` 全部测量与等价核对、`decision-data.json` A/B/E 数据、`decision-d-diagnostic.json` D 数据、`configs.json` 回放配置差异、`verification.json` 最终检查）；`docs/evidence/20261123_planning_2s_step2b/`（自适应判据尝试与撤回补丁、物体对缓存核对、首请求凸体预建）；`docs/evidence/20261123_planning_2s_step4/per-body-constraints.json`；`docs/evidence/20261123_planning_2s_step5/candidates.json`；原始回放在 `outputs/planning-2s-20261122/`（不入库）。无设备连接、无运动、无阀门命令，执行许可 0，物理验收 **NOT_RUN**。

## 2026-11-24 视觉模块：看不到的厚度、共面边界、实体不互穿、通用放置接触（用户 2026-11-23 决定）

起因：11-23 晚现场 9 帧（7d34bd14、cbfee7bc、564cfcde、c07b50b5、8d733bfc、90c7aaed、8af1e4ef、ede9b41e、b7037b72）没有一帧得到完整计划，失败都在视觉：看不到侧面、测不出厚度（近 7 天单项最多，53 次）；补到 0.40 m 的包络撞上邻物或工作区，或者把重心推远，导致吸附力判不过；"确认两箱叠放"的 15 mm 高差、唯一下层等条件；共面邻箱整箱拒绝；同一箱子重复检测。用户决定：(1) 厚度上界按现场箱型，0.40 m 改为 0.20 m；(2) 共面边界不再拒绝，包络延伸到下一个真实边界；(3) 两个实体不能互相穿入；(4) 用通用"放置接触"规则替代确认两箱叠放。

全部是开关，默认关闭，共享示例和在用现场配置都没改；现场变体配置为 `single_carton.observe_release_vision5_20261123.json`（证据目录里有副本）。

| 开关 | 内容 |
|---|---|
| `max_carton_extent_m=0.20` + 依据（原有参数） | 箱子任一维上界：缺边补长、只见正面时的厚度、未识别邻箱沿视线的遮挡深度都用 0.20 m；实测超过 0.20 m 的物体（后方大板、底层大扁箱）不再当已测箱体，按未识别障碍处理 |
| `single_face_depth_policy={mode: BOUND_BY_MAX_CARTON_EXTENT}` | 只拟合出正面时不再报 `BOX_THICKNESS_UNOBSERVED_SHOW_SIDE`：实测箱体厚度用 1 mm 占位（原生绑定要求正值，记 `depth_measured=false`、`measured_thickness_m=null`），包络背面一律按缺边处理（正面轮廓像素不能当背面直接边界），由最大外形或空域射线封口；面后面的回波（斜看到的顶面）不算不一致 |
| `coplanar_continuation_policy={mode: EXTEND_ENVELOPE_TO_NEXT_BOUNDARY}` | 正面在掩码外共面延续、RGB 边线不足 70% 时不再报 `COPLANAR_NEIGHBOR_BOUNDARY_NOT_OBSERVED`，记下延续像素和边线覆盖率；那几条边按缺边处理，由空域射线、接缝策略、他物实测面或最大外形封口；吸盘仍只放在实测正面上 |
| `non_interpenetration_policy={mode: OTHER_INSTANCE_SURFACES_CUT_ENVELOPE}` | 新模块 `non_interpenetration.py`：其他检测实例的有效回波是别的实体的实测表面。一个回波只在一个轴、一侧超出本箱实测箱体（加边距），另两轴都在实测范围内时，才截短那一侧；同时超出两轴的回波可以从任一方向避开，不截。本箱掩码、6 px 膨胀带、飞点、无标签回波都不参与截短；取第 10 近的回波减去边距（少数误标像素只会让包络偏大）；永远不截进实测箱体 |
| `resting_contact_policy={mode: GENERAL_RESTING_CONTACT}` | 放置接触：支撑面只由上箱自己决定（可见面底边界，或接缝线减不确定度）；去掉 15 mm 高差、唯一下层、场景里只能有一个已测箱等条件，下层可见顶只做"高于上箱"的冲突检查。上箱足迹下有同帧交界回波的每个未识别实例都是下层；每个下层的完整可能体（工作区内、支撑面以下、其正面以内）替代它的邻箱阴影，作为该上箱的支撑（只在脱离段允许载荷接触，穿入不超过 0.4 mm，同原规则）。下层只看到顶面时，朝相机一侧用它最靠前的实测回波沿上箱正面方向封口（回放 8af1e4ef：不封口的体积碰到 base_link）。压在另一个已测箱下面的已测箱先降为下层（`RESTING_UNDER_RESOLVED_UPPER`，本轮不能先抓） |
| `own_mask_claim_policy={mode: OWN_MASK_FIRST_BRIDGE_NO_RETURN}` | 配合 (4) 和胶带：已测箱自己的掩码优先于与之重叠的未识别实例掩码（包含它的重复父实例、嵌在里面的胶带/标签小实例）；自身掩码内的无回波像素（胶带、斜看的顶面）不再切断自身回波的连通（包络只会长大，深度跳变仍然隔开）；正面平面带上、掩码外 14 px 内（11-20 确认的轮廓膨胀带）的回波归本箱，并在包络、截短和认领三处一致；同一箱子被测两次时（父掩码差集拟合失败后用原掩码，与子实例实测箱体每个角都在 10 mm 内）只保留子实例，父实例剩余像素照样作为场景证据。其他已测箱的像素一律不动 |

**离线回放**（保存的现场记录，现场变体配置 + 上述开关，`install/moveit-dev5`，逐帧单进程；每帧都用最终代码重跑）

| 帧 | 现场（11-23） | 回放 |
|---|---|---|
| 7d34bd14 | 叠放高差 17 mm 判不过，邻箱阴影贴包络 | **完整计划**，候选 11 |
| 8af1e4ef | 同一箱子重复检测，包络互相重叠 124 mm | **完整计划**，候选 6 |
| 90c7aaed | 共面下箱，RGB 边线 55% < 70%，整箱拒绝 | **完整计划**，候选 28 |
| b7037b72 | 立体伪影挡住全部端点 | 视觉通过；吸附力 23 / 端点被挡 9（规划层面） |
| 8d733bfc | 顺丰箱背面缺边，包络越出工作区 113 mm | 视觉通过；吸附力 27、接近段与端点（规划层面） |
| c07b50b5 | 侧面看不到 | 识别出目标；邻箱阴影与包络间隙 0（仍被拦） |
| ede9b41e | 共面白箱，边线 66% | 识别出目标；下箱顶面边角与包络重叠 3.8 mm（仍被拦） |
| cbfee7bc / 564cfcde | 检测器把上下两箱合成一个实例 | 同上（检测问题，本轮未处理） |

能识别出目标的帧 4 → 7，完整计划 0 → 3。

**未做 / 未验证**
- 未识别邻箱的阴影与目标包络侧向相贴（c07b50b5）、下箱顶面略高于上箱底面的边角（ede9b41e）还会挡住；检测器合并实例（cbfee7bc、564cfcde）未处理。
- 侧向相贴的邻箱（两箱并排紧靠）没有接触许可，本轮没改。
- 现场变体配置未上线（现场界面当前未运行），现场实机未做；新提交未推送。
- 只在这 9 帧上回放；更早的现场记录没有重放。

**验证**：新增 `tests/test_single_carton_vision_policies.py`（13 项：开关默认关闭与配置校验、只见正面的厚度封顶、共面延续、单轴截短与不截的情形、稳健秩、重复检测去重、已测下层降级、通用放置接触无需高差限制、只见顶面的下层封口）；视觉与规划的定向测试 459 项全部通过。证据：`docs/evidence/20261124_vision_policies/`（`report.json` 逐帧现场结果与回放结果、`field-config-vision.json`）；原始回放在 `outputs/physical-test-20261123/vision-replays/`（不入库）。无设备连接、无运动、无阀门命令，物理验收 **NOT_RUN**。

## 2026-11-24 安全修正：顶面空域射线在掠射角下把背面截短

用户量得现场棕色箱真实尺寸 174 × 133 × 110 mm（正面 174 × 110，厚 133）。对照今天识别出该箱的 6 帧：4 帧（8af1e4ef、90c7aaed、ede9b41e、现场 49c7361d）的保守包络背面比真实背面浅 5–23 mm，即真箱子不在包络内；背面全部由 `SENSOR_FREE_RECTANGLE_SPAN_BOUND` 的顶面空域射线决定。这是 11-19 起就有的规则（8af1e4ef 现场原始记录已是 131 mm），不是本轮开关引入的。原因：相机只比箱顶高约 6 cm，视线与顶面夹角 7–10°；拟合顶面只要比后段真实顶面高几毫米（下凹、鼓起、胶带），越过顶面的视线就会看到后方背景，被当成"箱子到此为止"，误差放大约 1/tan(8.5°) ≈ 7 倍。顺带：顶面测得的厚度只有 96–113 mm（后半段胶带无有效深度）；正面宽 168–171 mm（真实 174），高 107–111 mm（真实 110）。

修正（默认生效，不是开关，只会让包络变大）：`plane_free_witnesses` 在面平面向内移 `FREE_PLANE_INWARD_M = 5 mm`（2 mm 平面残差 + 3 mm 深度噪声余量）处判定视线是否为空。扫描 0/3/4/5/6 mm：3 mm 时 90c7aaed 仍差约 0.5 mm，4 mm 最紧余量 7 mm，5 mm 全部包住、最紧余量 14 mm，6 mm 时 4 帧退回 0.20 m 最大外形。`test_thickness_back_edge_bounded_by_free_rays` 的紧度要求由 +25 mm 放宽到 +60 mm，并新增真值包含断言。

未做：在线界面需重启才生效；修正后的包络变大，会让吸附力和碰撞判定更严，计划成功率需重新回放；相机俯视角是根本原因，安装是否改动由用户决定（11-19 决定安装不变）。证据：`docs/evidence/20261124_free_ray_plane_band/`（`report.json`、`sweep.txt`）。物理验收 **NOT_RUN**。

## 2026-11-24 放置接触：下层顶面伸到上箱旁边的部分算支撑面（用户决定）

现场 49c7361d：上箱压在比它宽的白箱上，白箱顶面伸到上箱右侧，比支撑面高 2–6 mm（支撑面取上箱可见底边再向下一个边距），离上箱实测侧边约 3.4 mm，载荷包络右下角与之重叠 3.6 mm。截短包络不可行（要把它们分开需 ≥ 9.0 mm：3.6 mm 真箱余量 + 3 mm 点云外扩 + 2.4 mm 间隙）。用户决定：这部分是支撑面。

开关 `resting_contact_policy.lower_top_beside='SUPPORT_SURFACE'`（需 `lower_top_beside_basis`，默认无）：该支撑下层自己的回波中，位于上箱实测正面平面之后、离上箱实测足迹 60 mm 以内、高度在支撑面以下 15 mm 到上箱实测底面 + 4 mm（原有交界带）之间的，做成 10 mm 支撑片，顶面正好在支撑面上（只有载荷在脱离段按支撑规则接触，机器人和工具照常避让）。表示高度最多降低交界带宽度（49c7361d 5.6 mm、ede9b41e 6.9 mm），逐次记录 `beside_support_pieces`。其他实例的回波、正面之前的回波不动。

回放（含 93ba224 安全修正，`single_carton.observe_release_vision6_20261124.json`）：ede9b41e **完整计划**（候选 25）；49c7361d 原位检查通过，候选搜索中被吸附力（23）和接近终态与实测障碍间隙 2.24 mm（要求 2.4 mm）挡住。新增单元测试 1 项。物理验收 **NOT_RUN**。

## 2026-11-24 相邻接触：紧挨的邻箱侧面是接触平面（用户决定）

开关 `geometry.adjacent_contact_policy={mode: LATERAL_CONTACT_PLANES, max_gap_m: 0.010, basis}`（默认无；`max_gap_m` 0.002–0.02），新模块 `adjacent_contact.py`：

- 只看目标实测箱体左右两侧（正面水平轴两端），不设背面：实测厚度是下界（今天 96–113 mm 对真实 133 mm），实测背面之后没有确定无疑的位置。
- 邻物证据只取其他检测实例的回波（不含本箱掩码、6 px 膨胀带、自身掩码策略的 14 px 正面带、无标签回波），超出实测侧面不超过 10 mm，且在另两轴上落在实测箱体本身之内；至少 10 个点时，在第 10 近的点处立竖直接触平面 Q（法向指向目标）。目标包络这一侧截到 Q（不进实测箱体）。
- 场景里离 Q 不到 3.4 mm（2.4 mm 间隙 + 1 mm）、并与目标包络另两轴范围重叠的障碍（观测体素、邻箱阴影等；支撑、工作区边界、固定物除外）被切到 Q 的邻物一侧，或延伸到正好贴住 Q，变成 `adjacent_contact` 对象绑定该目标与平面。
- 原生 worker：支撑新增 `kind: ADJACENT_CONTACT`，法向必须水平（与竖直夹角 ≥ 80°），对象类别必须是 `adjacent_contact`，其余与支撑相同（对象与平面精确绑定、只在带载脱离段允许载荷接触、载荷任一角越过平面不超过 0.4 mm，机器人和工具照常 2.4 mm）；能力标志 `adjacent_contact_plane_v1`，Python 启用开关时缺能力即拒绝。只装进开发版 `install/moveit-dev6`，正式 `install/moveit` 未动。

同时修正一处偏不保守的选点条件（影响 f83c65d 的 `non_interpenetration`）：判定邻物回波"在目标确定存在的范围内"时原用实测箱体加边距，边距带里的点可能在箱子下面或旁边；现在只用实测箱体本身。只会少截、包络只会变大。

验证：`m710_clearance_test optimized/reference` 全部通过（新增 `adjacent_contact_plane_and_04mm_guard`）；`tools/check_eco65_single_carton_native.py`（dev6）通过；新增 Python 单元测试 3 项；定向测试 434 项通过。回放（dev6，`single_carton.observe_release_vision7_20261124.json`，含 93ba224 安全修正与支撑面规则）：完整计划 7d34bd14（候选 11）、90c7aaed（28）、ede9b41e（25）；识别出该箱的帧包络全部包住真实 133 mm 深度。这些帧里没有真正左右紧挨的邻箱：49c7361d、ede9b41e 各立了一个平面（距实测侧面 7.2 / 3.6 mm），没有需要切的障碍；c07b50b5 挡住它的是右侧大箱沿视线外推 0.2 m 的假设体积，压在目标包络右上后角，不属于相邻接触。

未做：两个都已识别的箱子并排紧挨时（双方都是目标候选），对方包络由规划器加入、不在场景对象里，本规则暂不处理；现场界面需重启并改用 dev6 才生效；没有真实并排紧挨的现场样本。证据：`docs/evidence/20261124_adjacent_contact/`。物理验收 **NOT_RUN**。

## 2026-11-24 纸箱轮廓边缘的混合像素（用户决定）

现场 9707b9cc：纸箱直接放在大扁箱上（扁箱只见顶面）。先修正通用放置接触：只见顶面的下层就是支撑面本身，不再套用"下层正面须伸到支撑面以下"的冲突检查（8bedc99）。之后剩下约 49 个点悬在纸箱右下边外 10–19 mm、比底面高 4–9 mm，RGB 里那里只有平整的箱面——D435 在深度边缘把前后两面混成中间值的像素，斜坡每步不到 12 mm，旧的飞点过滤漏掉了。

开关 `geometry.edge_mixed_pixel_policy={mode: REMOVE_INTERPOLATED_SILHOUETTE_RETURNS, basis}`（默认无，新模块 `edge_mixed_pixels.py`）：同时满足才移除——在目标掩码外 14 px 内；在目标实测正面之后超过 4 mm；不在目标任一拟合平面、也不在所属实例的观测面上（各 4 mm）；深度严格夹在窗口（15×15）内最近的目标回波与最远的非目标回波之间（各留 4 mm）；不高于目标实测顶面；离目标实测箱体不超过 30 mm（第一版没有这条，回放 9707b9cc 误删 731 点、包括 2.9 m 外的桌面，加上后只剩边缘 84 点）。逐目标记录数量、图像与空间范围。

同时修正相邻接触延伸出的凸网格含非凸包顶点、原生拒收的问题（只保留凸包顶点）。

回放（dev6，`single_carton.observe_release_vision8_20261124.json`）：9707b9cc 原位检查通过，进入候选搜索，被吸附力（23）和工具下沿与下方扁箱间隙 2.31 mm（要求 2.4 mm，纸箱直接放在扁箱上、工具下沿低于纸箱底边，属实际几何限制）挡住；其他 6 帧结果不变（完整计划仍为 7d34bd14、90c7aaed、ede9b41e）。新增单元测试 1 项。物理验收 **NOT_RUN**。

## 2026-11-24 吸附力判据先屏蔽；吸盘唇边可碰邻箱（用户决定）

- `holding_capacity.check_mode='RECORD_ONLY_DISABLED_BY_USER'`（需 `check_mode_basis`，默认 `ENFORCED`）：吸附力仍逐候选、逐发送状态计算并记录（含候选排序用的裕度），但不再否决候选或计划，记录里标 `check_mode`。
- `neighbor_lip_contact={mode: CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS, basis}`（默认无）：所有连接吸盘的柔性唇边可接触邻箱对象——其他纸箱包络、支撑体与支撑片、相邻接触对象、未识别纸箱体积与邻箱阴影、离目标包络 10 cm 内的观测点；目标本身、固定物、工作区边界、实测支撑（`observed_support`）不在内；刚性芯、工具本体和机器人照常保持全部间隙规则。原生 worker 逐项核对对象存在、类别、目标不在其中、依据非空，允许对必须与请求逐一相同；能力 `neighbor_lip_contact_v1`，装入开发版 `install/moveit-dev7`（含 dev6 全部改动），正式 worker 未动。

回放（dev7，`single_carton.observe_release_vision9_20261124.json`，全部开关打开）：完整计划 6/9 帧——7d34bd14（候选 19）、8af1e4ef（6）、8d733bfc（15）、90c7aaed（28）、9707b9cc（30）、ede9b41e（25）；49c7361d、b7037b72 被工具刚性件与实测障碍挡住，c07b50b5 仍被右侧大箱假设体积挡住。原生测试新增 `neighbor_lip_contact_exact_pairs`，optimized/reference 通过；规划相关测试 144 项通过。屏蔽吸附力后计划不再保证吸得住，现场以真空压力门限为准。物理验收 **NOT_RUN**。

## 2026-11-24 软件调试模式：目标旁的点云障碍不参与规划（用户决定“做软件调试模式”）

- 目的：先跑通一次完整流程。今天现场的 3 次失败（9707b9cc、49c7361d、38a5ba54）都停在候选搜索之前，原因是目标保守包络与邻箱阴影、观测点簇或单个飞点体素重叠，或间隙不足 2.4 mm。
- `debug_near_target_obstacles={mode: REMOVE_RGBD_OBSTACLES_NEAR_TARGET_DEBUG, near_m, front_corridor_m, basis}`（默认无，行为不变；`near_m` 0–0.10 m，`front_corridor_m` 0–0.30 m，`basis` 必填）。规划前，从场景中移除点云派生对象（`observed`、`neighbor_shadow`、`adjacent_contact`、`unresolved_carton_volume`），条件是满足以下之一：
  - 与本次搜索目标的包络距离下界 ≤ `near_m`（分离轴投影，`NEAR_ENVELOPE`）；
  - 落在接近通道内：目标前面（包络 +Z），四边各外扩 `near_m`，沿法向向外延伸 `front_corridor_m`（`FRONT_CORRIDOR`）。
- 不移除：其他检出纸箱包络、实测/堆叠支撑及目标自身的脱离支撑、工作区边界、布局 CAD、固定几何、机器人和工具实体。留下的对象的全部间隙规则和阈值不变。PYTHON 与 NATIVE 两种规划流程都用过滤后的同一场景。
- 证据：每个任务写 `debug-near-target-obstacles.json`，逐个记录被移除对象的 id、类别、规则和距离下界，状态为 `USER_DEBUG_PREMISE_NOT_SENSOR_FREE_SPACE`。完整计划的 `cycle_binding` 中带有被移除对象的列表。`tools/replay_single_carton_record.py` 的默认搜索路径也走同一过滤。
- 现场配置：`outputs/workbench/single_carton.observe_release_vision9_debug_20261124.json`（vision9 全部开关，加 `near_m=0.01`、`front_corridor_m=0.25`；副本在 `docs/evidence/20261124_debug_near_target_obstacles/`）。

回放（dev7，`docs/evidence/20261124_debug_near_target_obstacles/replay-summary.json`）：
- 38a5ba54：仅 `near_m=10 mm` 就够，移除 3 段邻箱阴影后得到完整计划（候选 17）。
- 49c7361d、b7037b72：都被同一个孤立 4 cm 观测体素挡住，位于目标前面正前方约 0.17 m（世界坐标约 x=-0.38、y=-0.14~-0.16、z=0.35~0.39 m，两帧位置几乎相同，可能是飞点或悬垂的气管/线缆）。加上 0.25 m 前方通道后，各只移除这一个体素，分别得到完整计划（候选 0、14）。
- c07b50b5：原先的右侧大箱假设体积不再阻断，但候选随后被吸盘唇边与支撑接触、以及脱离/返回时 link_2/link_3 与立柱的规划失败挡住。这些属于运动几何限制，不是点云问题。该次回放最后因负载高、证据写出超时而结束。

风险：被移除的空间没有经过检查。若其中有真实物体（例如邻箱侧面、气管），工具可能碰到。执行时须低速运行，并有人手持急停在场。该模式只用于调试，不作为任何安全证明。物理验收 **NOT_RUN**。

## 2026-11-24 空载演练：完整轨迹、不吸附（用户决定）

- 用户原话：“需要不带吸附的空载运动”，并选定“完整轨迹，不吸附”（真空系统暂未打开）。
- `dry_run_no_vacuum={mode: FULL_TRAJECTORY_NO_VACUUM, basis}`（默认无，行为不变）。打开后，单箱循环按计划依次执行接近、接触、脱离、带载返回四段轨迹：
  - 不占用真空，因此任何阀门写入都不可能发生（写入必须先占用）；不读压力，不检查压力门限。
  - 接触后仍做实际接触 FK 检查，返回后仍做释放位姿检查。
  - 结束状态为 `COMPLETE`，结果标 `DRY_RUN_NO_VACUUM_TRAJECTORY_COMPLETE_NOT_PHYSICAL_ACCEPTANCE`，`physical_result` 保持 `NOT_COMPLETE`。
  - 界面不再要求“真空数据有效”，执行准备一栏前面加“空载演练”提示。机械臂使能、报警、负载核对、计划有效期、预览等其他执行条件不变。
- 箱子不会被带走。吸盘会实际压到箱面；脱离时吸盘唇边可能沿箱面滑动，箱子可能被轻微带动。带载段的轨迹按带箱包络审计过，空载工具占用的空间是它的子集。
- 现场配置：`single_carton.observe_release_vision9_debug_dryrun_20261124.json`，在调试模式配置基础上加本开关。测试：假 IO 下四段轨迹全部执行、没有真空占用、阀门指令和压力读取。物理验收 **NOT_RUN**。

## 2026-11-24 停止后复位回起点（用户决定“增加一个复位按钮”）

- 界面新增“↺ 复位回起点”。只有同时满足以下条件才可用：本任务循环停止已确认（`FAILED`/`CANCELLED`，不含 `STOP_UNCONFIRMED`）、没有可能持箱、机械臂已使能且无报警、处于静止、不在起点。
- 不是直接发回原位指令，分两步：
  1. 规划（`TaskManager.reset_plan` → `SinglePlanner.plan_reset`）：在本任务冻结的场景里（目标仍按规划时位置作为障碍，调试模式移除的对象同样不在），从实测关节规划一条新的空载路径回到本任务冻结的 `q_start`。先尝试直接回起点；如果起点与箱子相交或间隙不足（`INVALID_START`），先沿吸取面法向用直线退出该候选的预接触距离（接触阶段规则，与 withdraw 相同），再回起点。每段都做完整的发送轨迹碰撞审计和腕部检查，然后以当前绑定登记许可。
  2. 执行（`reset_execute`）：界面弹出确认框，写明分几段、预计时长、当前离起点的偏差，并说明使用的是冻结场景。确认后逐段提交，等实测到位再发下一段；任何一段停止或失败，后续段不再发送。停止按钮（Esc）照常有效。
- 记录：任务目录写 `reset-plan.json`（含各步耗时），任务日志写 `reset_plan`、`reset_motion`、`reset_complete` 或 `reset_failed`。复位不涉及真空。持箱时不允许复位，仍须现场处置。
- 重新“准备观测”会清除本次计划，之后不能再复位到本次起点。
- 离线验证（dev7，帧 38ab81b1，`--plan-cycle-entry --reset-check`）：
  - 现场界面空闲时：从接近段中途、接触位姿、脱离段中途三处出发，都得到复位计划。接触位姿那次是“退出 + 回起点”两段。
  - 现场界面同时在规划时（CPU 竞争）：等待规划进程就绪用了 9–50 s；接触位姿那次的直线退出在 Pilz 降速重试中请求超时（`MOVEIT2_REQUEST_TIMEOUT`），复位失败但没有发出任何运动。
- 假 IO 测试 7 项：两段依次执行到起点；停止确认前、持箱、已在起点时拒绝；某段被停止后不再发送后续段，复位计划只能用一次。物理验收 **NOT_RUN**。

## 2026-11-25 IK 绕圈孪生分支后移（用户决定“先去重分支”）

- 背景：现场任务 4ab96638、e526ba18、06da3c04、38ab81b1 的规划都用了 22–25 s。优先级前 6–7 个候选全部在 approach 发送轨迹审计中失败，最后都由候选 17 的第 4 个 IK 分支完成。每个候选只检查 4 个 IK 分支，但其中常有两个只差 J6 ±360° 的“绕圈孪生解”。它们是同一个手臂构型，却占了两个名额。
- `ik_winding_twins={mode, basis}`（默认无，行为不变）：
  - `KEEP_ORDER`：等同于不设置。
  - `AFTER_DISTINCT_CONFIGURATIONS`：在 `endpoint_ik` 原有排序（姿态偏好、连续性、腕部策略）之后，把各关节模 2π 相同（容差 1e-3 rad）的后续解移到全部不同构型之后。不删除任何解，同类中先出现的那个保持原位。
  - IK 记录写入 `winding_twins_after_distinct`，内容包括被后移的解、容差和策略。
  - 不改变终态检查、路径审计、阈值、候选生成或候选优先顺序。只影响前 4 个检查名额里有哪些分支，以及 approach 审计被拒后后续分支的尝试顺序。
  - 仅支持 PYTHON 规划流程，`planning_module=NATIVE` 时配置校验直接拒绝。
- 离线对比（`docs/evidence/20261125_ik_winding_twins/branch-order.json`）：只用已保存的 IK 记录重新排序，没有启动 worker，也没有重放规划。四个任务结果一致：
  - 候选 17 成功用的分支族（J4 94–109°、J5 +90°、J6 −90°）在优先级第一的候选 11 中原本排第 5，在名额之外；开关打开后进入第 4 位。
  - 候选 17/18/19 中，这一族由第 4 位提前到第 3 位。
  - 候选 14/12/10/15/13/16 不变。
- 未验证：候选 11 的这个分支能否通过终态和路径审计、规划时间实际降多少，都要等现场界面空闲后用 `--plan-cycle-entry` 重放确认。本次测量时现场界面正在规划，所以没有运行重放。
- 测试：新增 3 项（字面值重排、配置校验、`endpoint_ik` 开关关闭/KEEP_ORDER/打开三种情况）。`test_single_carton_planning_2s.py`、`test_eco65_posture_preference.py`、`test_single_carton_planner.py` 共 117 项通过。未运行 `m710_clearance_test` 和 `check_eco65_single_carton_native.py`，因为原生代码没有改动。物理验收 **NOT_RUN**。

## 2026-11-25 候选搜索策略六项（用户决定）

用户原话：“一是候选几乎重复，二是IK 分支名额被浪费，三是预检只查终态，不查路径，四是要跨轮继承，五是偏好姿态是‘大臂竖直、小臂水平、j4→J5沿-Z’这三条（近似即可，不要写死成固定的值），六是取消‘不翻腕优先’，腕部可自由旋转。把这6条都改过来”。

背景：现场任务 4ab96638、e526ba18、06da3c04、38ab81b1 的规划都用了 22–25 s。每次都是候选 11、14、12、10、15、13、16 依次在 approach 发送轨迹审计中失败，最后由候选 17 的第 4 个 IK 分支（J4≈99°、J5=+91°，与 q_start 同侧）完成。失败的分支都是手腕朝下的翻腕构型，Pilz PTP 的关节直线会让工具扫过 `link_3`，或让刚性吸盘芯扫进目标箱。

下面每一项都是可选开关，默认不设，行为不变；都只支持 PYTHON 规划流程，`planning_module=NATIVE` 时配置校验直接拒绝。所有开关都不改动任何检查、阈值、碰撞规则或运动限值。最终计划仍须通过全部规划检查和必做的发送轨迹审计。实现在 `single_carton/candidate_strategy.py`、`posture.py` 和 `planner.py`。

1. `candidate_family_order={mode: INTERLEAVE_LIFT_SIBLINGS, basis}`：由同一个基准吸取位姿（`contact_search.reference_tcp_pose`）派生、只差上移量（每档 1 cm）的候选算作同一家族。在“终态结论、接近直线结论、吸持档位”三者相同的同一类里，先试每个家族的第一个，再试第二个，依此类推。不删除任何候选。`candidate-priority.json` 记录 `family` 和 `family_rank`。
2. `ik_winding_twins`：见上一节。现场变体设为 `AFTER_DISTINCT_CONFIGURATIONS`。
3. `screen_approach_path={mode: APPROACH_JOINT_LINE, basis}`：预检时，某个分支的终态（接近、接触、带载脱离）通过后，再检查 q_start 到该接近构型的关节直线。这正是 Pilz PTP 的几何路径。检查使用 approach 阶段的场景和策略，用原生 `validate` 的 `probe_path=[q_start, q_approach]`；原生检查器按 `edge_resolution_rad` 在线上插样，审计方式（ADAPTIVE 等）与最终审计相同。
   - 直线通过的分支才被选中。直线被挡的分支记为 `APPROACH_JOINT_LINE_REJECTED`，继续检查下一个分支。
   - 如果所有分支的直线都被挡，就按原来的方式返回第一个终态通过的分支，标为 `approach_path_screen=FAIL`。候选不会因此被拒，仍可走 OMPL 回退等原有流程。
   - 候选排序：CLEAR 候选中，直线通过的排在前面，然后才看吸持档位和姿态。
   - 预检记录的 `approach_line` 条目记录结论、碰撞对、审计方式和耗时。
   - 带载返回段的起点（脱离终点）在预检时还不知道，所以不在这项检查范围内。
4. `cross_cycle_inheritance={mode: IK_SEEDS | IK_SEEDS_AND_FAMILY_FIRST, basis, max_entries=3, family_tolerance_rad=0.5, max_q_start_deviation_deg=1, store}`：本项取代 11 月 16 日第 6 节和 11 月 19 日中“IK 种子不跨轮继承”的规定，仅限 IK 种子和分支顺序；观测、场景、计划和路径仍然不跨轮。
   - 每次 PLAN_READY 时，把接近、接触构型、候选编号、吸盘组合、上移量、q_start 和循环结构，原子写入任务目录同级的 `cross-cycle-inheritance.json`（最多保留 20 条）。
   - 新任务只读取 q_start 偏差不超过 1° 且循环结构相同的最近 `max_entries` 条：
     - `IK_SEEDS`：这些接近构型作为额外的 IK 种子，排在 q_start 之后。
     - `IK_SEEDS_AND_FAMILY_FIRST`：此外，与继承构型在每个关节上（按 2π 折算）相差都不超过容差的接近分支排在最前，优先于姿态偏好。
   - 读取结果写入任务目录的 `cross-cycle-inheritance-input.json` 和计划记录的 `cross_cycle_inheritance`。
   - 每个解都在当前任务重新做全部检查。
5. `posture_preference.tolerance_deg={upper_up, forearm_horizontal, wrist_down}`（每项 0–60°）：大臂偏离竖直、小臂偏离水平、J4→J5 偏离 −Z 的角度在容差内不计代价，超出的部分按原来的形式计分。不设时分数与原来完全相同；容差为 0 时数值等价。不涉及任何固定关节值。
6. 不实现“不翻腕优先”：分支和候选排序中没有 J5 符号或翻腕判据。`wrist_branch_limits` 保持不保持 J5 符号、J4/J6 行程不限、只保留官方关节范围（2026-11-18/21 已如此）。现场变体只在 basis 里记录本次确认。

现场变体：`outputs/workbench/single_carton.observe_release_candidate_strategy_20261125.json`。它在 `single_carton.observe_release_vision9_debug_dryrun_20261124.json` 的基础上打开 1–4 项：
- 第 4 项设为 `IK_SEEDS`，让姿态偏好（第 5 项）继续决定分支顺序；`IK_SEEDS_AND_FAMILY_FIRST` 可以改选。
- 姿态容差暂取 20°/20°/20°，是实现者的取值，待用户确认。

副本在 `docs/evidence/20261125_candidate_strategy/field-config.json`。原现场配置文件没有改动。物理验收 **NOT_RUN**。

### 补充：唯一吸取位姿（用户决定 2026-11-25）

用户原话：“吸盘就只要一种选项（对准箱子待吸面的中心，吸箱子的时候吸盘长边平行于Y轴，吸盘短边平行于Z轴）就行，二是取消‘32 个候选就是吸盘组合（6 盘、3 盘、2 盘）乘以上移量 0–0.06 m（每档 1 cm）’”。

- 新增 `contact_search.single_contact={mode: FACE_CENTER_LONG_SIDE_ALONG_BASE_Y, long_side_toward: +Y|-Y, basis, max_normal_from_x_deg=45}`（默认无，行为不变；仅 PYTHON 规划流程，NATIVE 时配置校验拒绝）。设置后只生成一个候选，不再生成吸盘偏移组合和上移档位：
  - 待吸面：法向最接近基座 ±X 的可见面，即由 Y、Z 张成的面。夹角超过 `max_normal_from_x_deg` 时返回 `SINGLE_CONTACT_NO_FACE_SPANNING_BASE_Y_Z`。
  - 位置：12 个连通吸盘唇边轮廓的中心对准该面中心。
  - 朝向：阵列长边（4 个吸盘方向，唇边轮廓 0.176 m）沿基座 Y 在面内的投影；短边（3 个吸盘方向，0.131 m）随之沿 Z 的投影。吸取方向指向面内。
  - 正反两种朝向（绕法向差 180°）由必填项 `long_side_toward` 指定，不做猜测。
  - 密封、接触、唇边检查全部不变。能完整落在可见面上的吸盘才算密封，其余吸盘按被动自闭阀处理。一个都吸不上时报 `CONNECTED_CUP_SEALS_DO_NOT_FIT_VISIBLE_FACE`，不再改用其他位置。
  - 候选记录的 `contact_search.single_contact` 记下长边、短边的世界方向，以及它们与 Y、Z 的夹角。
- 与以前的差别：以前的候选（横滚 90° 加 J6 转 180°）实际是长边竖直（TCP x≈+Z）、短边沿 Y。本项把吸盘绕吸取法向转了 90°。
- 现场记录 4ab96638 的目标面实测 0.168 m（Y）× 0.110 m（Z），比阵列唇边轮廓 0.176 × 0.131 m 还小。面中心、长边沿 Y 时只有中间 2 个吸盘（part_010、part_016）完整落在面上。以前 32 个候选里最多有 6 个吸盘可以吸上。现场配置的吸持能力检查是 `RECORD_ONLY_DISABLED_BY_USER`，所以不会因此拒绝；若改回 `ENFORCED`，这个候选可能因吸持余量不足被拒。
- 现场变体取 `long_side_toward=+Y`（实现者的取值，待用户确认）。理由：在成功过的 J6≈−90° 那一族分支里，长边朝 +Y 对应 J6≈0°，与 q_start 的 J6=−8.9° 最接近。`lift_offsets_m=[0]`，`max_candidates=1`。前面第 1 项（近重复交错）在只有一个候选时不起作用。

### 第一轮重放（6 项开关，尚未加唯一吸取位姿）

代码 39124bd，worker dev7，`--plan-cycle-entry --frozen-scene`。重放时现场界面已关闭，现场任务目录 5 分钟内无写入，1 分钟负载 < 2。

| 记录 | 现场配置（开关关） | 6 项开关打开 |
|---|---|---|
| 4ab96638 | 24.22 s，候选 17 | 7.19 s，候选 11 |
| 06da3c04 | 24.16 s，候选 17 | 7.25 s，候选 11 |

日志在 `outputs/candidate-strategy-20261125/`（本地，不提交）。

### 第二轮重放（6 项开关加唯一吸取位姿）

代码 3702a25，条件同第一轮。两条记录都在 0.4–0.5 s 内结束，没有得到计划（4ab96638、06da3c04 各重放一次，再连续重放一次以检查跨轮继承）。原因相同：

- 终态预检中，接触终态的 `part_006_lip` 与目标箱下方支撑体 `rgbd_support_…` 相交（`ENDPOINT_TOOL_OR_PAYLOAD_BLOCKED`）。
- 吸盘阵列短边（唇边轮廓 0.131 m）比待吸面高度（0.110 m）大，面中心对准时上下各伸出约 10 mm。下排唇边因此压进了下面那只箱子。
- 现有规则只允许唇边接触目标面和邻箱，不允许接触下方支撑。以前的上移档位正是用来避开这一点的。

是否允许下排唇边接触下方支撑，或改用其他位置，由用户决定；本轮未做改动。没有计划就没有执行，不涉及任何设备动作。定向测试 213 项通过。物理验收 **NOT_RUN**。

## 2026-11-25 唇边可碰下方支撑（用户决定"允许唇边碰下方箱"）

- 新增可选项 `neighbor_lip_contact.observed_support_basis`（非空依据；只在 `mode=CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS` 下可用，默认无）：目标下方的实测支撑（`observed_support`，即 `rgbd_support_<目标>`）加入"连接吸盘柔性唇边可接触"的对象名单。刚性芯、工具本体和机器人的全部间隙规则不变；其他碰撞几何、阈值、压力门限不变。
- 原生 worker 只有在该依据非空时才接受 `observed_support` 类别（能力 `neighbor_lip_contact_v2`），旧 worker 由 Python 流程拒绝；开发版装入 `install/moveit-dev8`（含 dev7 全部改动），正式与在用安装未动。`m710_clearance_test optimized/reference` 新增用例 `neighbor_lip_contact_observed_support_basis` 通过，`tools/check_eco65_single_carton_native.py`（dev8）通过，定向 pytest 128 项通过。
- 现场空闲时离线重放（唯一吸取位姿 + 前述六项开关，代码 de4b121，证据 `docs/evidence/20261125_lip_support/replay.json`）：
  - 4ab96638：PLAN_READY，入口到就绪 3.1 s（之前 0.4 s 无计划；原配置 24.2 s）。但只有 part_010、part_016 两个吸盘吸上，吸持余量 0.44（需 ≥ 1，切向受限），因现场变体为 RECORD_ONLY 才未被拒绝。
  - 06da3c04：无计划（3.2 s 返回）。同一族手腕分支的 Pilz PTP 发送路径上 link_3 与工具 part_026 距离 4.999 mm，比 5 mm 工具/机器人间隙少 1 µm；推迟 Pilz 解检查（决定 B）后发送审计失败只换下一个 IK 分支，不再对同一分支做 OMPL 避让，其余分支终态被挡。
  - 跨轮继承链式两条结果相同。
- 未运行：物理验收 NOT_RUN；现场配置未替换。

## 2026-11-25 Pilz 直连被发送审计拒绝后同一分支 OMPL 回退（用户决定"加 OMPL 回退"）

- 新增可选开关 `pilz_sent_path_ompl_fallback`（布尔，缺省 false；需要 `defer_pilz_solution_check=true`；仅 PYTHON 流程）。决定 B 之前，Pilz PTP 路点未通过 worker 检查就会转同一目标的 OMPL；推迟到发送审计后，审计拒绝只换下一个 IK 分支。打开后，approach 的 Pilz PTP 发送路径被审计拒绝时，先在同一 IK 分支用原有 OMPL 回退（同一请求、预算 `native_ompl_budget_s`、统一截止时间与决定 E 规则、OMPL 自身路点检查）重新规划，再照常做完整发送审计；仍失败才轮到下一个分支，下一分支仍先用 Pilz。记录名 `approach-after-pilz-audit-ompl`，计划证据中标 `pilz_sent_path_ompl_fallback` 与 `ik_branch.approach_planner`。任何检查、阈值、碰撞规则不变。
- 离线重放（代码 69cbf8e，dev8，证据 `docs/evidence/20261125_pilz_audit_ompl/replay.json`）：4ab96638 不受影响（PLAN_READY 3.2 s，Pilz 直接通过）；06da3c04 的回退确实启动，但 OMPL RRTConnect 在 5 s 预算内未找到路径（NATIVE_SOLVER_BUDGET_EXHAUSTED），仍无计划，返回时间 3.2 s → 8.8 s。链式继承两条结果相同。定向 pytest（候选策略、2 s 规划、单箱规划三个文件）131 项通过；本次只改 Python，原生沿用 dev8。
- 未运行：物理验收 NOT_RUN；现场配置未替换。

## 2026-11-25 现场变体配置全部优化开关打开（用户决定"把优化开关全都打开"）

- `outputs/workbench/single_carton.observe_release_candidate_strategy_20261125.json`（副本 `docs/evidence/20261125_candidate_strategy/field-config.json`）：此前已打开的全部规划提速开关保持不变，另把 `cross_cycle_inheritance` 从 IK_SEEDS 改为 IK_SEEDS_AND_FAMILY_FIRST；`pilz_sent_path_ompl_fallback`、`neighbor_lip_contact.observed_support_basis`、`contact_search.single_contact` 均已打开。`prepare_processes=4` 与 `prepare_implementation=NATIVE_LIBRARY` 互斥，保留前者。配置校验无错误。需原生 `install/moveit-dev8`。
- 现场启动脚本仍用原现场配置，未替换；`dry_run_no_vacuum` 与吸持检查"只记录"保持原样。物理验收 NOT_RUN。

## 2026-11-25 吸盘整体柔性、闲置吸盘避开邻箱、下两排吸盘吸、相机俯仰座转向（用户决定）

用户原话（看完三维查看器中的 #7、#28 后）：“一是#7暴露出的第一个显著的问题是，吸盘是柔性的，可以允许它触碰下一箱……二是……现在各个吸盘只有统一控制来一起吸，没有单独控制。所以在规划时，应考虑要吸盘尽量不附着到邻箱上。对于#7路径，应该将吸具沿着+Z上移，用下两排吸盘来吸，最上面一排吸盘空着（吸盘有止回阀，可以对着没有邻箱的地方），三是#28，在layout中将视觉桅杆的底座在现有基础上绕Z轴逆时针旋转90°，然后将相机沿着+z逆时针旋转180°”；补充：“吸盘从唇边到最后到吸具的连接器，都是柔性对，刚性芯是不对的”；“现场用的标定文件先不变，改布局是为了碰撞检测”。看过按“底座连同桅杆绕 J1 转 90°、相机转 180°”生成的布局后，用户更正：“我说的相机底座是指竖直的那根杆，与J1相连的水平连接件保持现有状态不变”，“竖杆和横杆都不转，俯仰座绕Z轴顺时针旋转90°”，“竖杆不转”。第 4 项按更正后的说法实现，前一个布局已撤销，不提交。

全部是可选项，默认不设，行为不变；仅 PYTHON 规划流程（NATIVE 时配置校验拒绝）。阈值、间隙、压力门限、运动限值都不变。

1. `neighbor_lip_contact.cup_body_basis`（非空依据，仅在 `mode=CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS` 下可用）：每个连接吸盘的吸盘体（同一 CAD 吸盘零件除唇边带以外的那块碰撞体，即原来的 `part_XXX_rigid`）与唇边一样可接触邻箱对象（同一名单：其他纸箱、支撑体与支撑片、相邻接触、未识别纸箱体积与阴影、目标 10 cm 内的观测点，以及 `observed_support_basis` 时的下方实测支撑）。吸盘上的螺母（连接器，`part_003` 等奇数件）、安装板、工具其余部分和机器人照常保持全部间隙规则；对目标本身的接触规则不变。映射 `cup_body_by_contour` 由工具 CAD 绑定（`passive_cups.cup_bodies`：零件、唇边带、工具连杆逐一核对），进入过程几何。原生 worker 能力 `neighbor_lip_contact_v3`：按对象先全部唇边、再全部吸盘体，允许对必须与请求逐一相同；开发版 `install/moveit-dev9`（含 dev8 全部改动），正式与在用安装未动。`m710_clearance_test optimized/reference` 新增用例 `neighbor_lip_contact_cup_body_basis` 通过。
   - 注意：吸盘体实际可压缩行程未知（CAD 中 `real_compression_stroke_m` 为空）。许可后，吸盘伸进邻箱包络的深度只受螺母和安装板限制，最深约 5 cm，没有单独的压缩量上限。如需限制，请给出吸盘可压缩量。
2. `passive_cup_neighbour={mode: PREFER_PASSIVE_CUPS_OFF_NEIGHBOURS, basis, toward_tool_m=0.02, into_face_m=0.005}`：每个候选在接触位姿下，把各个被动（不密封）吸盘的唇边环及其中心沿吸取方向从“伸入面内 5 mm”扫到“朝工具 20 mm”，落入目标以外任一对象（盒体或凸包）即记为“对着邻箱”。在终态全部通过的候选中，对着邻箱的被动吸盘少的排在前面；只是偏好，不删候选、不改检查。记录在 `*-candidates.json` 的 `passive_cup_neighbour` 和 `candidate-priority.json` 的 `passive_cups_facing_neighbour`。20 mm / 5 mm 是实现者的取值，待用户确认。
3. `contact_search.single_contact.vertical_placement=LOWER_TWO_ROWS_ON_FACE`（需 `vertical_placement_basis`；缺省 `FACE_CENTER` 不变）：唯一吸取位姿沿面内向上（基座 +Z 在面内的投影）平移，使最下两排吸盘中心的中点落在面中心，最上一排空出。密封、接触、唇边检查不变，能完整落在面上的吸盘才算密封。候选记录 `vertical_placement` 和 `up_shift_in_face_m`（ECO65 吸具为半个排距 22.5 mm）。
4. 相机俯仰座转向（仅碰撞模型）：`configs/workcells/eco65_camera_pitch_mount_cw90_v1.yaml`（schema `eco65_pitch_mount_yaw_v1`，`yaw_deg: -90`），由 `camera_installation.apply_pitch_mount_yaw` 应用于现场碰撞快照：
   - 俯仰座（两侧立板、两个轴颈、托板）连同其上的相机绕竖杆轴线（+Z）顺时针（俯视）转 90°；相机相对俯仰座不另外转。
   - 竖杆（part_019，含杆顶卡槽）、与 J1 相连的水平连接件和安装垫都不动；只有 19 个相机碰撞体和 5 个俯仰座碰撞体位姿改变。
   - 结果：模型相机光心在 link_1 中由 (0.068, −0.037, 0.504) m 移到 (0.072, 0.032, 0.504) m，朝向由 link_1 −Y 变为 −X（手臂前方），下倾 30° 不变。
   - 生成工具 `tools/remount_eco65_field_mast.py`（也支持增量桅杆重装配置），产物 `outputs/eco65_native/camera_pitch_mount_cw90_20261125/snapshot.json`（本地，不提交，可由工具重现）。执行配置 `configs/workbench/controlled.camera_pitch_cw90_20261125.json` 只把 `snapshot` 指向新快照。
   - **现场视觉标定文件 `configs/workbench/reference/active_extrinsics.json` 未改**，感知仍用它（其相机在 link_1 中位于 (−0.022, 0.149, 0.291) m、朝 +Y 偏 8°、下倾 10°，与模型相机不同）。改动只影响碰撞模型和拍照时的自滤除，不影响箱子定位。
   - #28 中被撞的是竖杆本身（part_019），竖杆不动，这一项碰撞关系不变。

现场变体（本地，不提交）：`outputs/workbench/single_carton.pitch_cw90_cup_body_20261125.json`，在 `single_carton.observe_release_candidate_strategy_20261125.json`（全部优化开关、唯一吸取位姿、空载演练、调试模式）基础上加上第 1–4 项；`..._32cand_20261125.json` 在原现场空载演练配置（32 个候选）基础上加第 1、2、4 项。副本在 `docs/evidence/20261125_cup_body_pitch_mount/`。需原生 `install/moveit-dev9`（`M710_MOVEIT_INSTALL_PREFIX`）。

离线重放（`--frozen-scene --plan-cycle-entry`，dev9，证据 `docs/evidence/20261125_cup_body_pitch_mount/replay.json`）：

| 记录 | 起点 J1…J6（°） | 唯一位姿（下两排） |
|---|---|---|
| 38ab81b1（昨天） | 90.6, 8.6, −93.4, 78.3, 95.8, −8.9 | **PLAN_READY 15.8 s**，4 盘（010/012/016/018）密封，被动吸盘都不对着邻箱 |
| 649adfc8（今天 13:55） | 68.6, 1.4, −92.7, −85.7, −98.9, −4.3 | 终态全部通过，接触、脱离审计通过；接近 Pilz 直连 `part_018_lip`↔目标 2.3986 mm（要求 2.4 mm），同分支 OMPL 5 s 未找到；带载返回审计 载荷↔下方支撑 2.396 mm。无计划 43.9 s |
| 8ba19477（今天 13:51） | 同上 | 终态全部通过，接触、脱离审计通过；接近 Pilz 直连 link_2↔`part_008_lip` 4.995 mm（工具/机器人要求 5 mm），OMPL 5 s 未找到。无计划 23.6 s |

- 32 候选变体：649adfc8 无计划 234.5 s（接近段唇边↔目标 13、安装板↔下方支撑 5、link_3↔part_039 2；脱离后 link_3↔竖杆 7），8ba19477 无计划 208.2 s（接近段 link_3↔part_039 9、安装板↔下方支撑 8；脱离后 载荷↔观测点 6、link_2/link_3↔竖杆 7）。
- #7 一类“刚性芯压进下层箱”的终态拒绝已全部消失。
- 今天两条记录剩下的失败都发生在从今天的起点（J1 68.6°、J4/J5 与昨天正负相反，手腕在另一侧）出发或回到它的路径上；唯一位姿下的差距在微米级。从昨天的起点出发能规划成功。
- 未运行：物理验收 NOT_RUN；现场启动脚本和原现场配置未替换。

### 补充：水平连接件绕 J1 逆时针 90°（用户决定 2026-11-25）

用户原话（看过俯仰座转向后的三维查看器）：“箱位3的姿态是最好的，水平连接件 part_001要在现有基础上绕Z轴逆时针旋转90°，竖杆、俯仰座和相机都保持现有状态不变”。

- `configs/workcells/eco65_mast_bar_ccw90_v1.yaml`（schema `eco65_mast_bar_yaw_v1`，`yaw_deg: 90`，`pivot: J1_AXIS`），由 `layout_installation.apply_bar_yaw` 应用于上面的俯仰座转向快照：只有 part_001 的 145 个凸块绕 J1 轴逆时针（俯视）转 90°，它与 link_1 之间的安装垫按新位置由官方 link_1 表面重新生成（174 → 170 块，高度不变；托板最低处离 link_1 表面 3.4 mm，由安装垫填满）。竖杆（part_019）、下夹座（part_010）、俯仰座和相机位姿都不变。
- 结果：part_001 在 link_1 中由 x −0.041…0.087 m、y −0.041…0.032 m 变为 x −0.032…0.041 m、y −0.041…0.087 m（伸向 +Y）。模型中横杆与竖杆不再相连，这是按用户要求只改碰撞模型的结果。
- 产物 `outputs/eco65_native/mast_bar_ccw90_pitch_cw90_20261125/snapshot.json`（本地，不提交，`tools/remount_eco65_field_mast.py --source <俯仰座快照> --config configs/workcells/eco65_mast_bar_ccw90_v1.yaml` 重现）；执行配置 `configs/workbench/controlled.mast_bar_pitch_20261125.json`；现场变体 `single_carton.bar_pitch_cup_body_20261125.json`（唯一位姿下两排）与 `..._32cand_20261125.json`。现场视觉标定文件仍未改。证据 `docs/evidence/20261125_mast_bar_ccw90/`。
- 离线重放（dev9）：38ab81b1 **PLAN_READY 15.7 s**（脱离 OUTWARD 方案 link_3↔竖杆 2.393 mm 未过，改用 DIAGONAL_45 通过）；649adfc8、8ba19477 与上表相同，仍差微米级（唇边↔目标 2.3986 mm、link_2↔唇边 4.995 mm），无计划。物理验收 NOT_RUN。

### 补充：竖杆连同俯仰座和相机挪到横杆末端（用户决定 2026-11-25）

用户原话：“竖杆（及其上面的俯仰座和相机），挪到横杆远离J1的那一端，二者连起来”。

- `configs/workcells/eco65_mast_pole_to_bar_end_v1.yaml`（schema `eco65_mast_pole_to_bar_end_v1`），由 `layout_installation.apply_pole_to_bar_end` 应用于上面的横杆转向快照：下夹座 part_010 固定在横杆末端，随横杆绕 J1 逆时针转 90°；竖杆 part_019、俯仰座和相机整体平移到新的横杆末端，各自朝向不变（圆竖杆可在夹座中任意分度）。安装垫和横杆不变。
- 结果：竖杆轴线在 link_1 中由 (0.1045, −0.0041) m 移到 (0.0041, 0.1045) m，即横杆远离 J1 的一端；夹座 y 0.082…0.121 m 与横杆末端（y 至 0.087 m）相接。模型相机光心 (−0.029, 0.141, 0.504) m，仍朝 link_1 −X、下倾 30°。现场视觉标定文件仍未改。
- 产物 `outputs/eco65_native/mast_pole_at_bar_end_20261125/snapshot.json`（本地；资产清单同时引用俯仰座快照和横杆快照目录）；执行配置 `configs/workbench/controlled.mast_pole_at_bar_end_20261125.json`；现场变体 `single_carton.mast_final_cup_body_20261125.json`（唯一位姿下两排）与 `..._32cand_20261125.json`。证据 `docs/evidence/20261125_mast_pole_at_bar_end/`。
- 离线重放（dev9）：

| 记录 | 唯一位姿（下两排） | 32 候选 |
|---|---|---|
| 38ab81b1（箱位 3，昨天的起点） | 无计划 14.0 s：竖杆挪走后第 3 个逆解分支（J1 ≈ −147°）终态和接近直线都通过而被选中，但它的接触直线段（最后 6 cm）原生规划失败；规划器只在接近段失败时换下一分支，接触段失败直接判候选失败（第 4 分支在上一布局中成功） | **PLAN_READY 38.0 s**（候选 17） |
| 649adfc8 | 无计划：接近唇边↔目标 2.3986 mm；带载返回 载荷↔下方支撑 2.396 mm | 未跑 |
| 8ba19477 | 无计划：接近 link_3↔俯仰座立板 2.392 mm | 未跑 |

- 物理验收 NOT_RUN。是否让“接触段规划失败也换下一个逆解分支”，待用户决定。

### 补充：接触段失败也换下一个逆解分支（用户决定 2026-11-25，“加上换分支”）

- 新增可选开关 `contact_failure_next_branch={mode: NEXT_IK_BRANCH, basis}`（缺省或 `DISABLED` 行为不变；仅 PYTHON 规划流程，NATIVE 时配置校验拒绝）。原来只有接近段失败（规划失败，或推迟 Pilz 检查后的发送轨迹审计拒绝）才检查并改用下一个终态通过的逆解分支（2026-11-21 决定）；打开后，接触直线段（预接触点到接触点）规划失败或其发送轨迹审计被拒，也同样换下一个分支。各项检查不变；`ik_branch.earlier_failures` 记录失败阶段。实现在 `planner.contact_next_branch`、`plan_candidate_segments`、`replan_after`。
- 现场变体 `single_carton.mast_final_cup_body_20261125.json` 与 `..._32cand_20261125.json` 已打开（副本更新到 `docs/evidence/20261125_mast_pole_at_bar_end/`）。
- 离线重放（dev9，竖杆接到横杆末端的布局，证据 `docs/evidence/20261125_contact_next_branch/replay.json`）：
  - 38ab81b1（箱位 3）唯一位姿：**PLAN_READY 16.2 s**（第 3 分支接触段失败后换到第 4 分支；之前无计划）。
  - 38ab81b1（箱位 3）32 候选：PLAN_READY 37.2 s（候选 17，与不开时相同）。
  - 649adfc8、8ba19477：仍无计划。各分支接近段 Pilz 直连审计差微米级、同分支 OMPL 5 s 未找到，分支用完。
- 物理验收 NOT_RUN。

## 2026-11-25 优化开关改为代码缺省打开；相机下移；规划耗时核对（用户决定）

用户原话："一是除了相机沿着-Z向下移动了一段距离外，其余都按新模型改装了，所以标定文件保持不变。二是运动规划我记得改过一轮搜索策略优化，不用再搜32个点了。三是运动规划的耗时应该大幅提升了才对。四是初始位置应该是相机正对箱堆的位置，而不是箱位3，我只是说箱位3的接近构型是好的。五是所有的优化在代码里都把开关打开，而不是做到现场配置里。"；关于标定与模型相机朝向差 82°："就用现在的标定文件，先忽略"。

- **代码缺省**：新模块 `single_carton/optimization_defaults.py`，在 `config.load` 时给配置里没写的键补上"打开"：全部规划提速开关（含 `audit_chunking=WORK_QUEUE`，本次预热对比 2.41/2.41/2.86 s 对 SUBSETS 2.43/2.51/2.65 s，没有变慢）、候选搜索六项、`contact_failure_next_branch`、`pilz_sent_path_ompl_fallback`、`passive_cup_neighbour`、唯一吸取位姿（下两排）、姿态容差 20°、吸盘唇边/吸盘体/下方支撑接触、11-19 至 11-24 的全部视觉策略。配置文件里显式写的值（包括 `mode: DISABLED`、`false`）仍然优先；依赖的前提被显式关掉时不补；`planning_module=NATIVE` 不补。调试模式、空载演练、吸持力只记录、起点核对/执行前复核、执行锁、循环结构和现场参数（0.20 m 最大外形、42 N 等）不是优化，仍由现场配置决定。补上的键逐项记在 `code_defaults.applied`。
- 现场配置 `outputs/workbench/single_carton.field_camera_drop_20261125.json`（副本 `docs/evidence/20261125_code_defaults_camera_drop/field-config.json`）只保留现场项，删去 63 个优化键；加载后生效设置与原先全写满的变体逐项相同（只有依据文字不同）。
- **相机下移**（仅碰撞模型）：`configs/workcells/eco65_camera_drop_v1.yaml`，只有相机 19 个碰撞体沿 link_1 −Z 下移 0.21274 m（模型光心高 0.50372 m → 标定光心高 0.29098 m），俯仰座、竖杆、横杆、夹座不动；快照 `outputs/eco65_native/mast_camera_drop_20261125/`（本地），执行配置 `configs/workbench/controlled.mast_camera_drop_20261125.json`。标定文件未改；朝向差异按用户指示先不处理。
- **耗时**：上一节记录的 38ab81b1 "16.2 s"里约 12.8 s 是离线回放冷启动 13 个 MoveIt 进程。用 `--prewarm-workers`（与现场常驻进程相同）入口到 PLAN_READY 为 2.4–3.4 s；新模型 + 代码缺省为 3.43 s。
- **旧桅杆复核**：a08eec2 的 38ab81b1 计划放到旧快照（空场景）里，脱离段 link_3 与竖杆 2.390 mm（要求 2.4 mm），返回起点 link_3 与下夹座相交；新快照四段都通过。实物已按新模型改装，因此只作记录。
- **观测起点**：按标定外参，相机航向为 link_1 的 98.2°；箱堆中心方位约 168°，相机正对箱堆时 J1 ≈ 70°。今天的 649adfc8/8ba19477（J1 68.6°）正是这个位置，但手腕翻转（J4 −85.7°、J5 −98.9°）。新模型下两条都仍无计划。离线变体（649adfc8 的 RGB-D 与 J1，J2–J6 取 38ab81b1 起点、不翻腕）也无计划：今天的目标在另一侧（接近构型 J1 ≈ −47°，箱位 3 为 0.6°），各分支接近段末端吸盘擦过目标包络，差 0.002–0.016 mm（唇边/刚性芯对目标 2.384–2.398 mm），同分支 OMPL 5 s 未找到。
- 三维查看器：`outputs/viz/start_pose_camera_drop_20261125/`（`.claude/launch.json` 的 `start-pose-camera-drop-viewer`），含三个起点与各段路径。
- 证据：`docs/evidence/20261125_code_defaults_camera_drop/`（`replay.json`、`remount_report.json`、`field-config.json`）。测试：新增 `tests/test_single_carton_optimization_defaults.py`；原有用假 worker 固定旧缺省行为的测试改为 `load(..., code_defaults=False)`。物理验收 **NOT_RUN**。

## 2026-11-25 观测并入持续检测/分割，碰撞场景与检测同步构建（用户决定）

用户原话：“改进现有工程的流程，一是准备观测合并入检测和分割环节，软件一打开就做，二是根据现场图片和深度构建碰撞模型，和检测→分割→准备观测流程同步进行”；方案经用户“按方案开始”确认（刷新周期 30 s、未绑定观测不落盘、停止后保留复位起点，均为方案中的建议值）。

两个新开关，缺省都保持原行为：

- `observation_mode`：`OPERATOR_BUTTON`（缺省）或 `CONTINUOUS_STANDING`，后者须配 `standing_observation={refresh_s, basis}`，1 ≤ refresh_s < 计划有效期（120 s）。
  - 取帧判定从 `freeze()` 抽成 `perception.FreezeGate`，按钮路径和常驻路径共用同一份代码与阈值（停稳 0.4 s、0.02°、0.5°/s、帧龄 ≤ 100 ms、关节配对 ≤ 30 ms、同会话、RGB-D 成对）。
  - 软件打开、持续视觉启动后，后台线程 `standing-observation` 用该判定取景；合格帧的检测/分割直接接上持续推理中同一帧的任务（`LiveVision.infer_standing`，不重复推理、不排队），然后用 `TaskManager.perceive`（与按钮路径同一函数）重建箱体和现场场景，原子安装为唯一的“常驻观测”（phase TARGET_READY 或 GEOMETRY_UNRESOLVED）。
  - 只在需要时重建：没有常驻观测、会话代号变化、任一关节离开常驻 q_start 超过 0.02°（沿用现有停稳范围；就绪后每 0.2 s 检查一次）、年龄超过 refresh_s，或操作员点“立即重新观测”。
  - 暂停：任务操作中、可能持箱、停止未确认、复位计划待确认或复位中、循环 FAILED/CANCELLED（保留本次 q_start 供复位，操作员点“立即重新观测”并确认才放弃）、计划就绪且未过期、配置已改待重启。COMPLETE 后恢复，只用恢复之后收到的帧和关节样本（满足“释放后新的冻结帧”）。
  - 记录：常驻观测只在内存中；点“规划所选箱”时 `prepare_plan` 先绑定（再核会话、关节偏移 ≤ 0.02°、帧龄 < 计划有效期），这时才分配 task_id，写入与按钮路径相同的文件（observation、detections、segmentation、geometry、site-scene、layout-registration、journal），并在 journal 中记 `standing_observation`（年龄、偏移、构建耗时、依据）；布局文件的 `planner.track` 也推迟到绑定时在规划线程中执行。不能规划的构建（失败或 GEOMETRY_UNRESOLVED）按原因变化或至多每 300 s 写一份诊断记录。
  - 界面：按钮改为“立即重新观测”，状态栏显示常驻观测状态和年龄。
- `scene_build`：`SEQUENTIAL`（缺省）或 `SPLIT_PARALLEL`。`site_scene.precompute_scene` 计算与掩码无关的部分（体素可见自由空间、全部有效回波在 q_capture 的机器人自身归属、体素 8 角点自身归属），在常驻 spawn 子进程 `scene_precompute.ScenePrecompute` 中从冻结帧一到就开始，与 GPU 检测/分割并行；`build_scene(precomputed=...)` 按像素/体素取用，绑定帧号、q_capture、相机位姿和网格，不符则报 `SCENE_PRECOMPUTE_MISMATCH`。子进程损坏时本次失败（不回退），下次重建。
- 两个开关都只改变“何时、在哪里”计算，不改变任何碰撞几何、间隙、阈值、压力门限、停止语义；观测仍不可变、会话切换即作废、计划不跨任务复用、q_start 只冻结一次。现场变体（本地）：`outputs/workbench/single_carton.field_camera_drop_standing_20261125.json`（基于当前现场配置 `single_carton.field_camera_drop_20261125.json` 只打开这两个开关，合并进现场分支时生成）；开发时用的 `single_carton.mast_final_standing_20261125.json` 基于相机下移前的配置，仅供复现上面的离线检查。两个开关都不在代码缺省打开（`optimization_defaults`）之列。

等价与计时（证据 `docs/evidence/20261125_standing_observation/`）：

- `tools/check_scene_split_equivalence.py`（配置 `single_carton.mast_final_cup_body_20261125.json`，`outputs/single_carton` 中全部 49 条有冻结 RGB-D 和 SAM 掩码的记录）：顺序构建与拆分构建的场景按规范 JSON 逐字段比较，**49/49 完全相同**，源记录哈希前后不变（`scene-split-equivalence.json`）。

| 阶段（49 条记录） | 中位数 | p95 | 最大 |
|---|---|---|---|
| 原顺序 `build_scene` | 10.34 s | 12.35 s | 13.66 s |
| 与掩码无关部分（可与检测/分割并行） | 10.13 s | 12.10 s | 12.80 s |
| 拿到掩码之后的部分 | 0.44 s | 0.86 s | 1.00 s |

  主要耗时仍是机器人自身体素角点判定（约 7–8 s），拆分只是把它挪到与 GPU 推理同时进行；如需再缩短，可另行把它移到 C++（11-22 决定允许，需另立开关与等价报告，本次未做）。

离线端到端（`tools/check_standing_observation_offline.py`，保存记录 + 假设备 + 真实规划器构建/子进程/场景，帧时间戳为进程内合成 LIVE，检测分割用记录自带掩码并按现场耗时延迟）：

| 记录 | 冷启动（软件打开 → 首个常驻观测） | 操作员要求刷新 → 安装（两次） | 构建耗时 | 绑定（点规划 → 记录写入，进入规划） | 结果 |
|---|---|---|---|---|---|
| 9707b9cc | 29.2 s | 10.29 / 10.24 s | 9.87 / 9.83 s | 0.002 s | TARGET_READY，1 箱，228 个场景对象 |
| 38a5ba54 | 30.0 s | 10.48 / 10.46 s | 10.07 / 10.04 s | 0.002 s | TARGET_READY，1 箱，133 个场景对象 |

- 冷启动包含规划器构建（约 6 s）、子进程启动及自滤波器构造；之后每次刷新约 10 s，由与掩码无关部分决定，检测 1.2 s + 分割 0.35 s + 箱体重建在其中并行完成。原按钮路径在现场记录中从点击到 TARGET_READY 为 19.8–24.5 s；常驻模式下点击时观测通常已就绪，只剩绑定。
- 30 s 刷新周期按帧接收时间计，构建约 10 s，所以常驻观测在安装时约 10 s 龄，在下一次安装前最大约 40 s 龄，均远小于 120 s 计划有效期；绑定时再核年龄。
- 绑定后的任务目录含 observation.json/.npz、detections.json、segmentation.npz、geometry.json、site-scene.json、result.json、events.jsonl（本配置无注册布局，故无 layout-registration.json）。证据目录只保留 `report.json`，不提交现场 RGB-D。
- 本次开发中离线检查暴露并修正了两处问题：常驻编号在操作员刷新后会从 1 重新开始（已改为单调计数）；按钮路径一度提前读取 `planner.track`（已改为与原来一样在需要时读取）。

测试：新增 `tests/test_single_carton_standing_observation.py` 12 项（配置校验、取帧闸门截止时间、同帧接续与不被新帧挤掉、会话作废、拆分场景与顺序场景一致及绑定错误、子进程与进程内一致、常驻安装不落盘与绑定写记录、绑定时关节偏移拒绝、偏移触发重新观测、暂停规则、按钮模式不启动常驻线程）。单箱定向 pytest（`tests/test_single_carton_*.py` 与 `test_eco65_perception_binding.py`）首次 970 通过、5 失败、1 跳过，5 项失败即上面的 `planner.track` 问题，修正后这些文件与新增文件共 23 项通过。以常驻配置运行界面冒烟（`--ui-smoke`，不连设备）通过。未运行 `m710_clearance_test` 和 `check_eco65_single_carton_native.py`，因为原生代码没有改动。

合并进现场分支（ab4894c，与 7a7f698/6374e34/059930b 的代码缺省打开和相机下移合并）后：单箱定向 pytest 992 项全部通过（常驻观测测试按新的代码缺省 `async_evidence` 在读文件前先等证据写入，产品行为不变）；用 `single_carton.field_camera_drop_standing_20261125.json` 对 9707b9cc 重跑离线端到端：冷启动 29.6 s，两次刷新 10.32 / 10.33 s，TARGET_READY。

未做：现场实机运行（相机、机械臂、真空板均未连接）；常驻观测在真实设备上的连续运行和长时间负载未测；AGENTS.md 未追加本节（主工作树中另一会话的 AGENTS.md 改动尚未提交，避免冲突）。物理验收 NOT_RUN。

### 补充：俯仰座随相机下移、接近段吸盘碰目标只记录、正式原生安装更新、查看器分组（用户决定 2026-11-25）

用户原话："一是现场相机下移时，俯仰座是跟着一起下来，二是我授权从主目录重建正式原生安装 install/moveit，三是吸盘都会擦过目标包络，差 0.002–0.016 mm，吸盘是柔性的，所以只记录，不拒绝，四是箱位1和箱位2的接近姿态是OK的，箱位3像是J1绕Z轴逆时针转了90°，然后小臂在朝向箱堆，有点像'仰泳'，这是为什么？五是三维查看器里的保存的姿态下拉框，里面的标签很多，且相互之间的关系不明显"。

- **俯仰座随相机下移**：`configs/workcells/eco65_camera_drop_v2.yaml`（取代 v1），相机 19 个、俯仰座 5 个碰撞体一起沿 link_1 −Z 下移 0.21274 m；快照 `outputs/eco65_native/mast_camera_pitch_drop_20261125/`（本地），执行配置 `configs/workbench/controlled.mast_camera_pitch_drop_20261125.json`，现场配置 `outputs/workbench/single_carton.field_camera_pitch_drop_20261125.json`。
- **接近段吸盘碰目标只记录**：`target_cup_approach_contact={mode: CUPS_MAY_TOUCH_TARGET_DURING_APPROACH_RECORD_ONLY, basis}`（代码缺省打开）。仅接近段（无接触许可、未带载），所有连接吸盘的唇边和吸盘体可碰目标包络；螺母、安装板、工具其余部分和机器人对目标的全部间隙规则不变。原生 worker 只在非接触、非带载段接受这项许可，否则拒绝（能力 `target_cup_approach_contact_v1`，`m710_clearance_test` 新增 `target_cup_approach_contact_exact_pairs`，optimized/reference 通过）。计划登记前，把接近段发送轨迹去掉这项许可，用原生精确检查再并行跑一遍，每段记录首个间隙不足的状态（碰撞对、距离、关节角），写入 `approach-target-cup-contact.json` 和接近段证据 `target_cup_approach_contact`；这份记录不影响判定，额外耗时 0.2–0.4 s。吸盘伸进目标包络的深度只受螺母和安装板限制。
- **正式原生安装**：按用户授权，备份为 `install/moveit-prod-backup-20261125` 后，从当前源码重建 `install/moveit`（含本节原生改动）；`m710_clearance_test optimized/reference` 与 `tools/check_eco65_single_carton_native.py` 通过（后者改为按 worker 能力设置推迟检查，与现场一致）。
- **离线重放**（新快照 + 代码缺省 + 本节规则，预热 worker）：

| 记录 | 起点 | 结果 |
|---|---|---|
| 649adfc8 变体（今天的帧，J1 68.6°，J2–J6 取 38ab81b1 起点，不翻腕） | 相机正对箱堆 | **PLAN_READY 3.76 s**，分支 J2 10.7° J3 −134.2°（大臂竖直）；记录：接近末端 2 号吸盘体 2.396 mm、4 号唇边与目标包络相交 |
| 38ab81b1 | J1 90.6° | PLAN_READY 3.53 s，记录无接触 |
| 649adfc8 / 8ba19477（原起点，手腕翻转） | J1 68.6° | 无计划：剩下的拒绝几乎都差不到 1 µm（2.3995–2.3999 mm），多处是 link_3 与下移后的俯仰座立板，另有 part_001 与目标、带箱返回载荷与下方支撑 |

- **"仰泳"姿态的原因**：查看器里的"箱位 3"是 649adfc8 原记录（不是现场箱位 3）。它的首个逆解分支 J1 −47°、J2 −61.9°、J3 85.6°、J4 161°、J5 −130°：大臂朝正面（link_1 −X，肩部偏置一侧）前倾 62°，小臂向上翻（偏竖直 27°，略朝背面），由腕部把吸具转回朝向箱堆（2026-11-26 更正：原写“大臂向后仰 62°”，J2 的方向理解反了，见当日“J2 方向与中间点后仰符号更正”一节）。排第一是因为姿态偏好打分：J4→J5 朝 −Z（权重 2）对这个目标面只有翻臂构型能满足（偏 5°），大臂竖直的正常构型 J4→J5 都朝上（偏 175°）。按现在的权重与 20° 容差，翻臂分支得分 2.27，正常分支 4.02–4.20，所以翻臂分支排第一。箱位 3 那种好的接近构型（38ab81b1 的 J4 114°、J5 90.5°）同样是 J4→J5 朝上（偏 179°），得分 3.98，在该记录里只排第 6。是否调低或改为次级 J4→J5 朝 −Z 的偏好，由用户决定。J1 161.9° 的分支是 J1 绕到另一侧（约 209°）的构型。
- **查看器**：`outputs/viz/start_pose_camera_drop_20261125/`。记录下拉框显示记录号、起点 J1/J4/J5 和有无计划；姿态下拉框分组为 ① 起点 ② 逆解分支（每组标题含结论和姿态分：大臂偏竖直、小臂偏水平、J4→J5 偏 −Z）③ 发送轨迹审计拒绝点 ④ 规划路径（规划器、脱离方案、所属分支）；每项标 ✓ / ✗ 和碰撞对、距离（0.1 µm）。
- 物理验收 **NOT_RUN**。

### 补充：J4→J5 朝 −Z 偏好降为次要（用户决定 2026-11-25，"降为次要"）

- `posture_preference.wrist_down_priority='SECONDARY'`（代码缺省；可选 `wrist_down_secondary_band`，缺省 0.05，实现者取值）：逆解分支先按"手臂分"（大臂偏竖直、小臂偏水平、关节行程，含 20° 容差）排序；手臂分与本组最好分支相差不超过 0.05 的分支归为一组，组内再按 J4→J5 偏 −Z 排序。`WEIGHTED`（或不设）保持原来的加权和。仅 PYTHON 流程，NATIVE 时配置校验拒绝。实现在 `posture.order`；`posture_ranking` 记录新增 `arm_score`、`wrist_score`。
- 已保存逆解的重排：38ab81b1 的首位变为 J1 0.6° J2 23.7° J3 −138.6° J4 114° J5 90.5°（用户认可的箱位 3 接近构型，原来排第 6）；649adfc8 不翻腕变体首位仍为大臂竖直构型；手腕翻转起点（649adfc8、8ba19477）首位变为 J1 161.9° / 171.7° 分支，大臂前倾 62° 的翻臂分支降到第 3（2026-11-26 更正：原写“后仰翻臂”）。
- 说明：J1 161.9° 分支（J1 比起点逆时针转约 93°，肘部反折、小臂朝回指向箱堆）很可能就是用户在查看器"箱位 3"中看到的"仰泳"；旧查看器默认显示它（`endpoint-precheck-alt1.json` 排在前面）。它的大臂偏竖直 25°、小臂偏水平 27°，手臂分低，因为现有姿态分只量偏离竖直/水平的角度，不区分朝向目标还是背向目标；降为次要不会排除它。是否加"手臂朝向目标"的偏好，由用户决定。
- 重放（新快照、代码缺省、正式 `install/moveit`，预热 worker；证据 `docs/evidence/20261125_code_defaults_camera_drop/replay-wrist-secondary.json`）：38ab81b1 **PLAN_READY 3.25 s**（首个分支即采用）；649adfc8 不翻腕变体 **3.58 s**；649adfc8、8ba19477 原起点仍无计划。物理验收 **NOT_RUN**。

### 补充：手臂朝向目标偏好（用户决定 2026-11-25，"加上朝向偏好"）

- `posture_preference.arm_facing='FRONT_FIRST'`（代码缺省；仅 PYTHON 流程，NATIVE 时配置校验拒绝）。手臂正面取源 URDF 的肩部偏置方向：从 J1 轴到 joint_2 原点的水平方向（ECO65 为 link_1 −X，joint_2 原点 x = −0.086 m；J2 为负时大臂倒向这一侧，J2 为正时倒向 link_1 +X 即背面。2026-11-26 更正：原写“J2 为正时大臂也倒向这一侧”，方向反了）。朝向角是这个方向与 J1 轴到腕心（link_5 原点）水平方向的夹角。朝向角超过 90° 的逆解分支（手臂伸过背面）整体排在所有正面分支之后，两类内部仍按原有顺序；不删分支，也不拒绝任何状态。`posture_ranking` 记录 `arm_facing_deg`、`arm_faces_front`。
- 已保存逆解：正常构型（含用户认可的箱位 3 接近构型）朝向角 14–16°，J1 绕到背面的翻臂分支 164–166°。四条记录里，翻臂分支都排到了最后。
- 重放（证据 `replay-arm-facing.json`）：38ab81b1 **PLAN_READY 3.25 s**（J4 114°、J5 91°）；649adfc8 不翻腕变体 **3.38 s**（J2 11°、J3 −134°）；649adfc8、8ba19477 原起点（手腕翻转）仍无计划，剩下的拒绝都差不到 1 µm（link_3 ↔ 俯仰座立板 2.3993 mm、带箱返回载荷 ↔ 下方支撑 2.3964 mm）。物理验收 **NOT_RUN**。

## 2026-11-26 真空系统台架实测按钮

用户原话："我要真机实测一下真空系统，界面上加上相关按钮，并准备实测"。

- 单箱入口"视觉单箱任务"页新增"真空实测…"窗口（`single_carton/vacuum_test.py`）：显示四路压力表、报警和坏帧数，提供"吸附测试"、"释放测试"、"人工确认无负载"三个按钮，每个都要先确认。只发现场配置的吸附/释放序列，压力门限、阈值和超时都沿用单箱循环（−60/−30/−10 kPa、1 s、3 s），机械臂不运动。
- 吸附之后一直按"可能持箱"处理：任务和观测暂停，直到释放确认或操作员现场人工清除。停止不写阀门。真空被任务占用时，这个窗口不能用。
- 记录在 `outputs/single_carton/vacuum_tests/<test_id>/events.jsonl`；步骤与检查见 `docs/evidence/20261126_vacuum_bench_test/README.md`。离线假串口检查通过。真机第一次实测（11:49）未通过：0x12 已发出，吸具压力保持在 −2 kPa，吸附超时；压缩机约 0 kPa，待查气源和真空泵。
- 13:37–14:15 再测 22 个记录：压缩机 180–209 kPa 后吸附正常，吸具 −78 到 −82 kPa，释放回到约 −1.7 kPa。现行门限对 32 次达标的阀门动作误判超时 9 次（板卡心跳约 1 Hz，0.979–1.01 s）。
- **超时改 4 s**（用户决定 2026-11-26，"超时改 4 s"）：`VACUUM_MAX_TIMEOUT_S=4`，示例配置的吸附、释放超时都改为 4 s；停留 1 s 和三个压力门限不变。现场变体 `single_carton.field_continuous_vacuum4s_20261126.json`，重启时生效。用记录重放，32 次全部确认。
- 待查：真空泵停转后储气罐回升（28 min 内从 −78.6 升到 −22.3 kPa，泵不重启）；"人工确认无负载"在吸具仍为 −81 kPa 时也能清除，需要加限制。

## 2026-11-26 观测页放大、同帧场景提速、冻结帧按实测框显示

用户原话："一是优化观测和检测标签页，把三幅图像弄大一点，二是构建当前帧同构仿真环境那里要提速，三是准备观测输出的三维目标框按实测的来，不要放大"。

- 观测与检测页：设备连接框可折叠，单箱入口默认收起并最大化窗口；同一 1440×1000 窗口下三幅图由 150×113 px 增至 442×331 px，全屏 592×444 px。
- 同帧现场碰撞场景：`RobotSelfFilter.contains` 先用全部实体和每个连杆的包围盒预筛（只去掉不可能命中的点），逐实体判定不变；8 条现场记录新旧场景逐字节一致，顺序构建 9.4–11.1 s → 0.6–1.0 s。`scene_build=SPLIT_PARALLEL` 改为代码默认开。
- 冻结帧线框改画实测箱 `measured_box`；规划与碰撞仍用完整包络，未改。
- 单箱定向 pytest 1012 通过。证据 `docs/evidence/20261126_observation_view_scene_speed/`。现场界面未实测，物理验收 **NOT_RUN**。

## 2026-11-26 视觉连续抓放入口、紧贴实测邻箱、共用下箱（用户决定）

用户原话："当前工程要实现连续抓放箱子，一是视觉能否把多个箱子分开，现在视场中已经摆了两个箱子，二是当前的流程要改造成多箱连续抓放，上位机界面也要适应"；随后决定："落箱默认会被自动清空"、计划有效期 "30 s"、"先高后低，同一层里先中间后两边"、紧贴邻箱 "按此扩展，现在实现"、共用下箱 "按此实现"。

**视觉分箱（现场帧 296b0e51，上层两箱并排、正面共面只有一条接缝，下面压着一个大箱）**

- 检测 / 分割：远程 GPU（服务器换了地址，主机信息仍只在被忽略的本地文件里）与本机 CPU 结果一致：3 个检测（0.54 / 0.52 / 0.31），两上箱掩码各自完整、接缝处不混。
- 几何：两上箱都测成可规划目标（正面约 131×107 mm，厚度只看到一部分，碰撞包络按可见自由空间保守取 0.205 m）；下箱厚度看不全，按叠放支撑体保留。
- 规划（离线重放，worker `install/moveit-dev13`，现场变体配置）：修改前右箱在搜索前被拒（两实测包络在接缝处重叠 5.626 mm，`GEOMETRY_UNCERTAINTY_OVERLAP_AT_REST`）；只修邻箱后，左箱又被只为右箱建的下箱支撑体挡住。两项修改后：右箱 **PLAN_READY 7.22 s**（四段发送 66.1 s），左箱 **PLAN_READY 9.50 s**（47.2 s），都是另一箱仍在原位的同一帧。证据 `docs/evidence/20261126_continuous_job/replay-frame-296b0e51.json`。

**紧贴的实测邻箱（扩展 11-24 相邻接触面规则）**：规划目标 A 时，另一个也被实测的箱子 B 若到达 A 的接触面带，就修剪到接触面靠 B 一侧（即 B 自己最近的实测点），并作为 A 的 `adjacent_contact` 对象：只有 A 带箱脱离时可以贴着它，越过不超过 0.4 mm；机器人和工具对它保持完整间隙。A 的包络不变（仍到 B 的表面）。抓 B 时对称。`adjacent_contact.measured_neighbour_world`。

**共用下箱**：`stack_support.general_supports` 改为每个（下箱, 上箱）各建一块支撑体（以前一个下箱只给第一个上箱）。规划 A 时，A 的支撑体规则不变；同一下箱绑定给 B 的支撑体和碎片只保留在 B 一侧（两箱紧贴时以 A 的接触面为界，不紧贴时以 A 包络朝 B 的侧面为界）。它到达这条界线时，按相邻接触对象处理（与紧贴邻箱相同的 0.4 mm 规则），更远处仍是普通障碍物。`stack_support.shared_lower_world`。这一项的实现选择需要你复核：界线上的支撑柱按相邻接触对象处理，而不是“普通障碍物”。原因是普通障碍物在原位就和 A 的包络零间隙，没有可行解。

两项都由 `SinglePlanner.target_world` 按目标生成场景；与共享场景不同时，在该目标搜索前登记为本任务的场景（`native-scene-<目标>.json`），并写 `<目标>-target-world.json`。场景里下箱的“已占用体积”取它所有支撑体的并集。

**连续作业入口** `eco65-workbench-continuous`（`python -m unloading_sim.workbench.continuous --config <配置>`），实现 11-16 第 6 节：

- 一次点击开始一次作业。每轮都是原样的单箱循环（各自的任务记录）：释放后先等落箱清空，再拍新的静止冻结帧，按记录的顺序规划，然后执行。执行前检查的设备阻断条件与“执行单箱”按钮相同（使能、报警、数据有效、控制器负载、执行锁），只去掉“查看轨迹预览”这一条人工步骤。不跨轮复用观测、计划、IK 种子或路径。
- 配置 `continuous_job={max_cartons, receiver_clearing:{mode, clearing_time_s, basis}, plan_validity_s ≤ 30, plan_validity_basis, target_order:{mode: TOP_LAYER_FIRST_CENTRE_OUT, layer_tolerance_m, basis}, max_plan_expiries, observation_timeout_s}`。必须写 `receiver_clearing` 及其依据；`SENSOR_OBSERVED_CLEAR` 现场没有可用的实测承接区，配置校验直接拒绝。起点关节核对必须为 ENABLED。入口把 `plan_validity_s` 收紧到 30 s（只收紧不放宽）。
- 抓取顺序：按箱顶高度分层，相差超过 0.05 m（实现者取值）就算新的一层，先高层；同一层按到该层中线（含未测全箱子在内）的横向距离由近到远，距离相同时先小编号。若某个可测箱上方压着其它检测到的箱子（足迹重叠，未测全箱子按可见面向后延伸 0.40 m），这个箱不搜索，原因记为 `CARTON_RESTING_ON_TOP`。规划器的 `selected` 现在可以接收一个有序列表；所有箱子仍全部作为障碍物。
- 结束条件（不自动恢复）：操作员停止、达到箱数、本帧无检测（`NO_TARGET_DETECTED`，不代表现场已空）、无可测目标、所有候选都被压住、无完整计划、计划多次过期、循环未完成、释放未确认、可能持箱、会话或设备变化、起点偏离首轮超过到位容差、执行被拒、记录写入失败。空跑模式（`dry_run_no_vacuum`）第一轮后结束（`DRY_RUN_NO_RELEASE`），因为箱子没有被带走。
- 记录：`<record_root>/jobs/<job_id>/job.json` 与 `events.jsonl`，按顺序记录各轮任务号、目标顺序、跳过原因和结束原因。`PHYSICAL_JOB_COMPLETE` 只在每轮都有 `PHYSICAL_CYCLE_COMPLETE` 时给出。
- 界面：单箱界面原样保留，多一个“连续作业”面板：作业箱数、开始、结束（停止当前循环），以及在 OPERATOR_CONFIRM_EACH 模式下的“落箱位已清空”按钮；面板显示策略和每轮的表格（轮、任务、尝试顺序、目标、结果）。作业运行期间，单箱的观测、规划、执行、复位按钮全部禁用。停止按钮和 Esc 会同时结束作业和当前循环，不会释放已吸住的箱子。
- 现场变体配置（本地）：`outputs/workbench/single_carton.field_continuous_20261126.json`，基于 `single_carton.field_no_part001_026_20261126.json`，起点核对改为 ENABLED（0.02°），`clearing_time_s=3` 是实现者取值，待你给出实际时间。该配置仍保留空跑模式。

测试：`tests/test_continuous_job.py` 22 项（假 IO：配置、排序、每种结束原因、过期后重新观测、操作员停止、确认清空）；`tests/test_single_carton_vision_policies.py` 新增紧贴实测邻箱 1 项；`tests/test_single_carton_stack_support.py` 新增共用下箱 1 项；两项既有测试改为按（下箱, 上箱）取支撑体。界面在虚拟显示下冒烟启动和关闭，没有报错。

未做：实机连续作业（物理验收 **NOT_RUN**）；原生代码未改，所以没跑 `m710_clearance_test` 和原生组件检查；只有这一帧做了离线重放，第二轮（右箱拿走后）的画面要到现场才有。

## 2026-11-26 J2 方向与中间点“后仰”符号更正（用户决定“先改两处事实错误”）

**事实**：按固定的源 URDF（ECO65-B；官方 MDH a₁ = −86 mm）正运动学，joint_2 原点在 link_1 −X，即肩部偏置一侧、手臂正面。J2 > 0 时大臂倒向 link_1 +X（背面），J2 < 0 时倒向正面。J2 = ±20° 的直接核对见证据中的 `sign_check`。

**错误 1（代码）**：`approach_vias()` 的“大臂后仰 15°/30°”写成 J2 −、J3 +，实际是向正面前倾。这个函数同时用于接近段中间点和带箱返回的两段/三段中间点（`return_via`）。以观测起点 [68.7, 8.6, −93.4, 78.3, 95.8, −8.9]° 为起点，各中间点的法兰（link_6 原点）到 J1 轴的水平距离，减去本段终点（接近终点或脱离终点）的同一距离：

| 记录 | 中间点 | 0° | 15°（原 / 改） | 30°（原 / 改） |
|---|---|---|---|---|
| 38ab81b1 | 接近 | +2.1 cm | +8.8 / −4.3 cm | +15.3 / −9.9 cm |
| 38ab81b1 | 带箱返回 | +2.3 cm | +9.0 / −4.1 cm | +15.5 / −9.8 cm |
| 649adfc8 不翻腕变体 | 接近 | −3.2 cm | +3.1 / −9.1 cm | +9.4 / −13.8 cm |
| 649adfc8 不翻腕变体 | 带箱返回 | −2.8 cm | +3.7 / −8.7 cm | +10.0 / −13.8 cm |

正值表示比本段终点离 J1 轴更远，即朝箱堆方向。原来的 15°/30° 档把腕部和吸具（带箱返回时连同箱子）往箱堆推；改为 J2 +、J3 − 同一角度（小臂方向不变）后，这两档把手臂拉向 J1 轴，符合原意。0° 档不变。关节角取自 `replay-v2.json`，四舍五入到 0.1°。

**错误 2（文档）**：11-25 “手臂朝向目标偏好”一节写“J2 为正时大臂也倒向这一侧”，“仰泳”说明写 649adfc8 首个分支“大臂向后仰 62°”，“降为次要”一节写“后仰翻臂”。三处已在原处更正并注明日期：该分支（J2 −61.9°）的大臂是朝正面前倾 62°；用户认可的 38ab81b1 接近构型（J2 +23.7°）的大臂是向背面后仰约 24°。

**未改**：中间点仍是 0/15/30° 三档；筛选、规划、审计规则，阈值、间隙、碰撞几何和运动限值都不变；原生代码未改。修正后 15°/30° 档让肘部和腕部更靠近 J1 轴，也就更靠近装在 link_1 上的桅杆（桅杆接触目前只记录）。a305dc64 记录的 7b07fd06 离线重放如果用到了 15°/30° 档，修正后结果可能不同，需要在现场机器上重放；本次未做（需要本地现场记录和原生 worker）。

**测试**：`tests/test_single_carton_arm_gate_mast.py` 改正 30° 档的期望值，并新增 `test_via_tilt_back_moves_arm_away_from_front`。新测试用源 URDF 正运动学检查（不是复用中间点公式）：J2 的符号；后仰档越大，大臂越朝 link_1 +X，腕心和法兰越靠近 J1 轴。这两项在旧代码上失败、新代码上通过。单箱定向集 `tests/test_single_carton_*.py` 在云端 Python 3.12 环境下改动前后结果相同（改动后 787 通过，多出的 1 项是新测试；43 失败、179 错误不变）。失败和错误都由环境造成：Git LFS 实体文件未下载（`tool.json` 等，JSONDecodeError）、无显示（Tk）、缺本地检测器配置。本地 `outputs/workbench/installation.local.json` 不在仓库里，对照时用了临时替身（世界即基座、工具待测），运行后已删除。没跑 `m710_clearance_test` 和原生组件检查（原生代码未改，本环境也没有 MoveIt）。需要在现场机器上复跑定向集。

证据：`docs/evidence/20261126_j2_sign_via_fix/report.json`，由同目录 `generate.py` 在仓库根目录运行生成（只算运动学，不规划、不查碰撞）。物理验收 **NOT_RUN**。

## 2026-11-26 现场界面修复：复位确认、连续作业页布局、实时检测分割框

详见 `docs/evidence/20261126_field_ui_reset_fix/README.md`。

- 任务 01fc3f5f 中途停止，原因是 J6 没有跟随指令，跟踪误差达到 3.03°。这是硬件侧问题，没有改代码，需要现场点动 J6 检查。
- 复位和“移到观测起点”：确认后被“操作尚未完成”拒绝，所以从来没有执行过。已修复。
- 连续作业面板移到任务页文本框的右边，冻结图和轨迹预览恢复了高度。
- 设备折叠按钮的位置固定，不再随面板展开而移动。
- 观测页第三个图像框改为实时显示检测框，加上同一帧的分割结果。

测试：新增 8 项，相关定向测试共 195 项通过。原生代码没有改。物理验收 **NOT_RUN**。

## 2026-11-26 支撑判定：上箱“下方”范围延伸到隐藏深度（用户决定“按此规则来改”）

详见 `docs/evidence/20261126_support_hidden_depth/README.md`。

- 原因：正面视角下上箱的实测深度只有约 1 mm。判定“在上箱下方”时，深度方向只剩 ±3.5 mm，下箱在上箱正面后 6–16 mm 的接触点全被排除（现场 d5090aff，J1 73.7°）。
- 改动：横向仍用实测宽度 + 3 mm；深度方向改为从上箱正面一直到包络的隐藏深度上限。这修改了 11-20 的“实测投影 + 3 mm”规则，只改深度方向。
- 不通过时记录原因：`INTERFACE_POINTS_BELOW_MINIMUM`。
- 结果：d5090aff 的两只上箱都认出支撑，并能规划出完整计划；4 条历史关键帧和 4 条今天的成功帧，支撑判定都不变。物理验收 **NOT_RUN**。

## 2026-11-26 原位重叠忽略：没算出支撑也能进入运动规划（用户决定“重叠部分都忽略”）

详见 `docs/evidence/20261126_unresolved_rest_overlap/README.md`。

- 规划某个目标时，周围和目标包络重叠或靠得太近的物体（补出来的体积、实测点、实测支撑面、别的目标的支撑或贴邻），重叠部分忽略。
- 剩下的部分：底面以下作为支撑，侧面以外作为贴邻接触，规则都是“只有被抓的箱子、只在脱离段、不超过 0.4 mm”；顶面以上仍是障碍。
- 机器人和吸具的碰撞规则不变；原来已经认作支撑的物体不改动。
- 代码默认开启（`geometry.unresolved_rest_overlap_policy`），写 `mode: DISABLED` 可关闭。
- 这是现场前提，不是传感器证明那里是空的。
- 9 条现场记录完整规划重放：原来能规划的 8 条结果不变，d5090aff 变为能规划。物理验收 **NOT_RUN**。

## 2026-11-26 首次真机空载跑通后：直线外拉、吸具朝下释放、返回段碰撞只记录、发送实时调度

详见 `docs/evidence/20261126_release_down_return_record/README.md`（来源：任务 9ec45e42 和 3ffe1c25）。

- **脱离方式**：直线外拉本身的审计是通过的；被放弃，是因为之后的带箱返回段把箱子扫到了邻箱。用户决定“保留直拉，带载返回段的碰撞只记录，不否决”，范围是“返回段所有碰撞”。实现为 `loaded_return_collision={mode: RECORD_ONLY, basis}`：代码默认关闭，只在现场配置里打开。
- **吸盘不平行**：规划和执行是一致的（吸具轴和算出的箱面法向夹角 0.000°，实测接触与计划相差 0.23 mm 以内）。不平行来自测量链：算出的箱垛偏航约 −7°、仰角约 −2°，而且桅杆改装后没有重新标定，需要现场核对。只有 2 个吸盘密封是因为箱面比吸盘阵列小，吸持能力评估为不足。
- **复位“停在一半”**：实际是带箱返回段发送超时停机（`SEND_DEADLINE_MISSED`，单次卡顿超过 2 ms）；之后的复位到达了起点（偏差 0.08°）。发送线程现在会申请 SCHED_FIFO，实际拿到的调度类别写入记录，阈值不变；开权限需要用户执行系统配置。
- **释放姿态**：`release_pose={mode: TOOL_DOWN_SAME_POSITION, basis}`。吸具朝 −Z，水平位置不变；原高度够不着时自动降低高度（9ec45e42 降了 0.23 m）。在释放位姿释放后这一轮就结束，下一轮从这里观测、规划。连续作业的下一轮起点改为与上一轮结束位姿比较。
- 测试：全部相关测试 1209 项通过；11 条现场记录用新配置完整规划，全部得到计划。原生代码没有改。物理验收 **NOT_RUN**。

## 2026-11-27 基于 TCP 的相机外参重新标定（界面与算法），返回段碰撞可视化

详见 `docs/evidence/20261127_tcp_calibration/README.md` 和 `docs/evidence/20261127_return_collision/README.md`。

- “坐标、TCP 与场景”标签页新增只读标定面板：操作员用示教器点动，界面只读图像和关节角；静止判定为点击前后两次关节读数相差 ≤ 0.02°，且中间有点击之后的新帧。
- 现场相机与手臂相差约 90° 且随 J1 转，看不到吸具上的板，所以默认方式是标定板固定在场地 + TCP 尖端触点：尖端用四点法自动求解（吸具不用拆），可多个板位，外参、板位姿和尖端联合拟合。手眼方式（`A_i X = Y B_i`）只保留给能看到吸具的安装。检查项不通过时不能生成配置；新外参通过一份新配置重启后生效，原标定文件不改。
- 合成数据验证通过；现场尚未采集。物理验收 **NOT_RUN**。

## 2026-11-27 现场 STEP 静态场景：启动时构建一次，每个任务复用

用户要求“仿真环境要根据现场环境（STEP）来搭建，而不是每次执行任务前临时搭建”，并决定：升降台 **h 取行程最高 300 mm**（h = −0.046 m）；布局位置**直接用 CAD 设计变换**；STEP 已覆盖区域内的 RGB-D 非纸箱点**由 STEP 代替**。

此前状态：11-20 的 STEP 已转换（`assets/layout/derived/a4b6ed1298f7491b`，角色与升降机构见 `configs/workcells/eco65_site_layout_roles_v1.yaml`），但所有现场配置的 `site_layout` 都为 `null`，每个任务只用当帧 RGB-D 搭场景（固定障碍为空）。

实现（不设 `site_layout` 时行为不变）：
- **构建一次**：`site_layout.load_layout` 进程内缓存；所有输入文件的 dev/ino/size/mtime_ns/ctime_ns 不变就复用（同 11-16 第 3f 条），否则重建。工作台启动时后台预建（`site-layout-prebuild` 线程）；之后配置检查、场景合并、规划都取缓存（实测冷建 1.1 s，复用 4 ms）。每个原生任务仍上传自己的版本化场景（11-16 第 3c 条不变）。
- `site_layout.transform_source=CAD_DESIGN_USER_CONFIRMED`：变换取角色文件 `cad_robot_base`（官方 base_link.STL 对 CAD 底座 ICP，RMS 0.90 mm）；配置写的矩阵必须与之相同。不做逐帧 RGB-D 残差门，`layout-registration.json` 记 `USER_CONFIRMED_CAD_DESIGN_TRANSFORM`，属现场确认、非实测。缺省仍为 `RGBD_REGISTRATION`。
- `site_layout.rgbd_depth_policy={mode: STEP_PARTS_REPLACE_RGBD, margin_m, basis, margin_basis}`：目标、叠放和实测支撑认领之后，剩余落在保留 STEP 零件盒（加 margin）内的回波不再建体素，该零件的 CAD 盒作障碍；那里的人或杂物不再检查。`margin_m=0.02` 为实现者取值，待用户确认。
- 工作空间外裁剪：完全在 `site.workspace_bounds_m` 外的零件在边界墙之外，任何机器人/工具/载荷实体须先碰墙才能碰到它们，因此不导入（193 → 31，身份记录 `workspace_pruning`）。
- `site_layout.fixed_mount_interfaces=[{link: base_link, part_id, basis}]`：机器人底座落在 STEP 的“机械臂底面连接座”（`layout_part_350`）上，属精确固定安装面，与已有 `base_link/robot_mount_plate` 同类。原生能力 `layout_fixed_mounts_v1`（只允许 base_link 对 `site_layout_` 世界对象，base_link 到根全为固定关节），开发版 worker `install/moveit-dev14`；正式 install 未动。
- 离线重放工具 `tools/replay_single_carton_record.py` 按同样方式合并静态层。

现场变体（本地）：`outputs/workbench/single_carton.field_step_layout_20261127.json`，由 `single_carton.field_continuous_loaded_20261126.json` 只加 `site_layout`；需 `M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev14`。

**结果与未决：** 用这份配置重放 11-26 任务 1a5d6d89，28 个候选全部在起点被拒：link_2 与 `layout_part_466`（“侧边1^外部挡板框架”，8 mm 立板，base y≈−0.225 m，x −0.77…0.23 m，z −0.70…0.81 m）相交。11-26 全部真机运动的 320 个实际关节位置中，有 171 个落在这块板的 CAD 体积内，其他 STEP 零件一个都没碰到（底座安装板除外）。也就是说，现场在这一处与 STEP 不一致：板不存在或不在这里。这需要用户决定，代码没有自行剔除。仅作诊断地去掉 466 后，同一记录 PLAN_READY（接受候选 0，与无 STEP 时相同）；规划耗时与无 STEP 时持平（18.0/20.0 s 对 18.6/18.8 s，冷启动重放，机器负载 6–12）；这一帧的观测点都不在 STEP 零件内，所以被代替的深度点为 0，场景物体数从 346 增至 376。证据见 [report.json](evidence/20261127_step_static_layer/report.json)，11-26 真机各阶段耗时见 [field-timing-20261126.json](evidence/20261127_step_static_layer/field-timing-20261126.json)。

验证：新增 `tests/test_single_carton_step_static_layer.py`（缓存复用与改文件后重建、CAD 变换来源、深度代替、工作空间裁剪、安装面校验）；单箱与连续作业定向 pytest 1093 通过；`m710_clearance_test optimized/reference` 与 `tools/check_eco65_single_carton_native.py`（dev14）通过。物理验收 **NOT_RUN**。

### 2026-11-27 “视觉单箱任务”页内的三维仿真环境（只读）

用户要求在“视觉单箱任务”标签页里显示已建好的仿真环境，可在三维空间拖动视角，看完再定零件 466 的实际位移。按钮 **“三维仿真环境”**（再点“返回轨迹预览”）把右侧预览区换成三维视图，并占满整行；“放大窗口”在独立窗口中打开同一视图。
- 内容（base_link，m）：规划实际加载的 STEP 静态层（同一进程缓存，工作空间内 31 件实体，按角色着色，466 橙色并标注）；工作空间外的 162 件画成线框；蓝虚线为工作空间边界；最近一次任务的场景（RGB-D 障碍、支撑、实测纸箱包络）；机器人、吸具和相机支架按实测关节显示，没有实测时依次用本次 q_start、配置的观测起点。红虚线为 11-26 真机到过的最 −Y 处（y = −0.711 m）。当前配置未启用 STEP 时，按 11-27 的决定（h 300 mm、CAD 设计变换）显示，并注明不进入规划。
- 交互：左键拖动旋转，右键平移，滚轮缩放，双击复位；悬停显示零件名；Ctrl+点击切换某个零件的实体/线框（例如上盖板挡住视线时）。“466 显示位移 Y (mm)”只移动显示，不进规划。
- 只读：不改场景、计划、设备或阀门。Tk 画布自绘（面片着色、背面剔除、按深度排序），渲染约 0.4 s/帧。实现 `workbench/single_carton/scene_view.py`，测试 `tests/test_single_carton_scene_view.py`；在虚拟显示下的完整工作台 smoke 中验证过（无设备）。

## 2026-11-27 calibration touches grouped by position

Field session 20261127-203257-13455b stored touches at three different corners
under the one preselected name and the solve failed on too few photos with an
untranslated code. The calibration panel now classifies every touch before
storing it (same point by tip position, a new point needs its own corner that
matches the board distances, automatic recognition after three points), clears
the corner selection when the tip is solved and after each new point, lists
what is missing before a solve and explains solve errors in Chinese. Details:
`docs/evidence/20261127_tcp_calibration/README.md`. Not run in the field yet;
physical acceptance NOT_RUN.

## 2026-11-27 现场布局新版 layout 20261127（机械臂挪到右边、相机回到桅杆顶端）

用户 2026-11-27："我更新了一份layout … 主要把机械臂从左边挪到了右边，把d435i相机放到了视觉桅杆顶端，你更新一下仿真环境"；追问后确认"是，最近才实际挪的"（机械臂在 11-26 之后才实际挪动）、"是，已装回顶端"。

- **转换**：`assets/layout/raw/layout 20261127.stp`（sha `0b5be708…`）→ `assets/layout/derived/0b5be70827083977/`（756 件，私有、不入库）。raw 下现在有两版 STEP：`tools/convert_site_layout.py --source <STEP>` 显式选择；现场加载器只认清单自己记录的那份源文件，该文件必须仍在 raw 下且哈希不变（原先要求 raw 下只能有一个 STEP）。新版里空压机内部有 11 个拓扑无效的开放曲面体，不在任何单个有效实体的包围盒内，转换器给每个用它自己的解析包围盒作为固定盒体零件（`layout_surface_000..010`，`collision_type=analytic_surface_body_aabb`），不丢弃任何一个。
- **CAD 差异**：机械臂连同底座连接板 +0.276 m（CAD X），斜皮带、铰轴和 HG30 导轨 −0.30 m，两条 BAS01 互换；删掉 48 个纸箱、旧桅杆零件（支撑杆/底板）；新增一台 30 L 空压机（工作空间外）；外框、侧挡板、上盖板、升降板不变。**新 STEP 里没有桅杆，也没有 D435i**，相机碰撞体仍然是机器人快照里挂在 link_1 上的模型。
- **角色与变换**：`configs/workcells/eco65_site_layout_roles_20261127.yaml`。规则沿用 v1，另加一条按位置的规则：机械臂底座顶面那张零厚度曲面（`layout_part_644`）这次导出丢了名字，仍归为机械臂零件，不当障碍。新版 ICP（官方 base_link.STL 对 CAD 体 11）结果为 RMS 0.90 mm、p95 1.57 mm。base 坐标系里，两块侧挡板在 y −0.50 m（`layout_part_072`）和 +0.21 m（`layout_part_341`）。
- **相机**：碰撞模型改用 `controlled.mast_pole_at_bar_end_20261125.json`，即撤销 `eco65_camera_drop_v2`，模型光心回到 link_1 z 0.5037 m。外参用名义文件 `configs/workbench/reference/nominal_camera_mast_top_20261127_extrinsics.json`：标定外参沿 link_1 Z 上移 0.21274 m，姿态保持标定值；状态为 `NOMINAL_USER_CAMERA_BACK_TO_MAST_TOP_2026_11_27_REQUIRES_RECALIBRATION`。`active_extrinsics.json` 的字节没有改。**上现场前必须重新标定。**
- **现场变体**：`outputs/workbench/single_carton.field_step_layout_v2_20261127.json`（本地文件），内容为本版清单与角色、固定安装面 base_link/`layout_part_006`、顶端相机快照、名义外参；其余参数与 `single_carton.field_step_layout_20261127.json` 相同。
- **三维视图**：未配置 site_layout 时，默认显示这一版。零件编号每版都会重排，所以"466 高亮/显示偏移"和"11-26 最 −Y 到达线"只在旧版布局下绘制。
- **核对**（证据 `docs/evidence/20261127_layout_revision/report.json`）：
  - 11-26 真机执行过的 320 个姿态，在新布局下分别有 79 个、94 个穿过两块侧挡板；回放 1a5d6d89 时，目标包络压进 part_341 22.7 mm。这些都是挪位之前的记录，不能用来验证新布局。
  - 以旧启动姿态 [68.7, 8.6, −93.4, 78.3, 95.8, −8.9]° 扫 J1：S（J1 68.7°）碰 part_072，R（J1 −111.3°）碰 part_341；J1 在 −20..40° 和 110..170° 范围内无碰撞。**挪位后起点 S 和释放位 R 需要现场重新设定。**
- **验证**：单箱、连续作业与 site 定向 pytest 共 1109 项通过（新增 `test_multiple_step_revisions_need_explicit_source`、`test_layout_revision_20261127_loads_with_its_own_roles_and_keeps_unenclosed_surfaces`，以及视图测试里"新版不应用 466 偏移"的断言）。原生代码没有改，所以没跑 `m710_clearance_test` 和原生组件检查。未做：挪位后的现场观测、新布局下的完整规划、相机重标定；物理验收 **NOT_RUN**。

## 2026-11-28 整面卸箱仿真复审：竖吸、单点、不仰泳、直线脱离、腕部姿态簇

用户看过第 12 层查看器后提了六点：①吸具不分区、横着比单箱正面宽，"要么一次吸两箱，要么把吸具竖起来吸一箱（即吸具的长边平行于z轴）"；②每箱试很多吸取点太耗时；③C5 吸取点太靠右，"可以适当往左挪一点"；④C5 "转到了背后，用'仰泳'的姿态在抓箱子，这种姿态以后不要再规划了"；⑤"正吸的脱离方案只能是走直线"，为什么还试非直线；⑥腕部向上和向下的姿态簇哪个好。

- **竖吸、单点**（代码缺省，PYTHON 流程，NATIVE 拒绝）：`contact_search.single_contact.mode=FACE_CENTER_LONG_SIDE_ALONG_BASE_Z`、`long_side_toward=+Z`、`LOWER_TWO_ROWS_ON_FACE`（竖起后长边 4 排，最下两排压在面上，上两排露出箱顶）、`in_face_shift=LATERAL_TOWARD_ROBOT_MAX`（只横向平移，先取密封杯数最多，再取 TCP 离 J1 轴最近，按 1 mm 逐个精确检查；只用杯格中点时 C5 只挪 22.5 mm，link_3 仍压进 part_341，挪到 41 mm 才通过）。选竖吸而不是一次吸两箱：两箱 4 kg 加吸具 1.5 kg 超过 5 kg 额定，规划器也是单箱模型。横向放法（11-26 的 CUP_GRID，35 个吸取点）仍可在配置里显式选；测试里验证了横放网格有吸盘整圈落在相邻箱上的位置，竖放没有。+Z 与 −Z 只差 J6 180°，端点筛查结果完全相同。
- **不再仰泳**：C5 的仰泳计划来自"屏筛只有一个朝前分支且碰墙 → 屏筛未定论 → 接近段按位姿目标规划"，这条退路不经过 11-25/11-26 的大臂门限和朝前门限。现在位姿目标接近的终点也过这些门限，且 `arm_facing=FRONT_ONLY` 时每一段的每个探测状态和发送点都检查朝向（腕心在 J1 轴 5 cm 内时朝向无定义，不判）。
- **直线脱离**：`detach_profile_policy=FRONT_FACE_STRAIGHT_OUTWARD_ONLY`（代码缺省）。以前的五种脱离方案（OUTWARD、DIAGONAL_45、LIFT_FIRST、VERTICAL_CLEARANCE、VERTICAL_FULL_HEIGHT）各自都是一条直线 LIN，只是方向不同，前一种之后的带箱回程失败就试下一种；现在正面吸只留 OUTWARD（沿法向拉出箱长 + 1 cm，抬升至少 10 mm），顶吸不变。
- **实施者补充（待用户审）**：`release_branch=NEAREST_GRASP_BRANCH`——落箱位逆解选与抓取分支关节变化最小的那个（竖吸后按姿态优先选中的落箱分支 J5 −90°/J6 +91°，与抓取的 J5 +79°/J6 −90° 相反，第 12 层每个回程都让吸具折向 link_3）；`loaded_return_retry=VIA_THEN_OMPL_AFTER_PILZ_SENT_PATH_REJECTED`——带箱回程的 Pilz 路径审计不过时，同一脱离方案再试一次：先用接近中间点的镜像（11-26 "加入流程"），再试先抬升/后退的中间点，最后用 OMPL（11-25 "加 OMPL 回退"），审计照旧。
- **腕部姿态簇**：新增可选 `posture_preference.wrist_cluster=ANY|UP|DOWN`（缺省 ANY）。距离 20 mm 时全面端点筛查（`outputs/sim-face-20261128/screen-all`）：正吸第 10–12 层（TCP 高 0.30–0.52 m）腕上 15/15 通过、腕下 6/15；第 9 层（TCP 0.19 m，约在肩高 0.16 m 处）腕上 0/5、腕下 4/5；第 8 层正吸吸具压到抬高后的横带；第 5–7 层所有分支大臂偏离竖直 >45°；第 1–4 层无逆解。顶吸时腕部连杆水平，两簇结果相同。整面运行里不限定簇，按臂部评分自动选：左侧靠近落箱点的 L11_C2、L10_C2、L10_C1 用了腕下，其余用腕上。
- **结果**（证据 `docs/evidence/20261128_face_unloading_review/`）：第 12 层，距离 20 mm 时卸下 3/5（C4、C5 拉出后只离垛面 1 cm，往机械臂方向再退 6 cm 就超出内侧可达范围，转身就擦到旁边或下面的箱子）；距离加到 80 mm 时 5/5（每箱 1 个吸取点、4 杯、吸持力通过、裕度 2.05，规划 4–15 s，动作 52–89 s）；加到 120 mm 时两边的 C1、C5 够不到。整面（距离 80 mm）：60 箱卸下 12 箱（L12 5/5、L11 4/5、L10 3/4、L9 0/3），其中 5 箱是靠回程重试的中间点才通过；失败的都卡在带箱回程（离左右挡板、相邻箱或抬高的横带/剪叉端支架不到 1.5 mm），某一列失败后，下面几层都因为上面压着箱子而没有尝试。查看器 `outputs/viz/face_unloading_full_v2_20261128`（launch `face-unloading-full-v2`，:8777）、`outputs/viz/face_unloading_l12_v2_20261128`（:8776）。
- **仿真工具**：`tools/simulate_eco65_face_unloading.py` 新增 `--wrist-cluster`、`--front-contact horizontal-cup-grid`（对比用）、`--long-side`、`--lateral grid|max`、`--top-candidates`（顶吸取 1 个）、`--detach-clearance-m`、`--screen-only`（只做端点筛查）；上面压着箱子的箱不尝试。
- **验证**：新增 `tests/test_single_carton_face_unloading_20261128.py`；单箱、连续作业与 site 定向 pytest 1121 项通过。原生代码没有改，没跑 `m710_clearance_test` 和原生组件检查。前提仍是仿真：皮带顶面在底座高度（等效升降约 566 mm，超出模型 160–300 mm 行程），吸持力只记录不否决。物理验收 **NOT_RUN**。

## 2026-11-28 智能助手：Qwen3.5-9B 视觉大脑 + 本地 ASR/TTS

用户 2026-11-28 要求给工程加一个 Qwen VLM 作为“大脑”：判断能否开始抓放、箱堆是否有坍塌风险，并能和操作员实时语音沟通。决定：VLM 放在远程 GPU 服务器，模型用 Qwen3.5-9B（“用Qwen3.5-9B”）；结论**只做提示**；ASR/TTS 在现场 PC 本地 CPU 上跑；语音可以问答，也可以说“停止”。

- 实现见 `docs/eco65_brain.md`：模块 `workbench/brain/`，界面是连续作业页右栏的“智能助手”面板，配置在 `configs/brain/`。
- 评估结论标记为 `ADVISORY_ONLY_NO_GATE`，不进入执行条件、作业开轮条件或任何计划和检查。语音停止与“结束作业”按钮走同一个软件停止，不释放吸住的箱子，也不能代替硬件急停；语音不能启动作业。
- 实测见 `docs/evidence/20261128_operator_brain/`：评估 7–10 s，对话 2–3 s（首次约 16 s），ASR 约 0.1 s，语音停止 0.3 ms；已知局限是对纸箱外伸不敏感。
- 测试：`tests/test_brain_vlm.py`、`tests/test_brain_assistant.py`、`tests/test_brain_panel.py`，加上连续作业 UI 和远程检测测试，共 68 项通过。
- 原生代码未改，所以没跑 `m710_clearance_test`。现场麦克风和扬声器没有实测；物理验收 **NOT_RUN**。
- **追加（看完全部路径后的七个问题）**：逆解里 J6 允许 ±360°，原生 IK 有时给出 +270° 而不是离起点（−90.5°）更近的 −90°。这样排序时多算了一整圈关节行程：L11_C2 的腕上分支因此排到腕下分支后面，造成接近和回程各翻一次腕；L11_C3 带箱回程时 J6 转了一整圈，箱子扫到左挡板。新增 `ik_winding=NEAREST_TO_REFERENCE`（代码缺省，实施者修正）：排序前把多圈关节转到限位内离参考姿态最近的那一圈，位姿和构型不变。单独重跑 L11_C3、L11_C2（`outputs/sim-face-20261128/probe-winding-l11`）：L11_C3 直连回程通过；L11_C2 改用腕上，不翻腕。同时核对出：整面 12 箱里 10 箱的回程带中间点，不是此前写的 5 箱——3 箱（L12_C2、L12_C1、L11_C1）是 11-26 规则"接近走了中间点，回程按镜像走"，7 箱是直连回程审计不过后的重试；只有 L12_C3、L11_C2 走直连。腕下抓取的箱子（L10_C1、L10_C2、L10_C4、L09 三箱）在固定的腕上落箱位（J5 +90°）之间来回都要翻腕；L10_C4 回程向 +Y 甩、L09 接近时吸具 part_039 离小臂 4.995–4.999 mm（要求 5 mm），都发生在 J5 过 0° 的时候。

## 2026-11-28 整面卸箱：回程先直连、中间点保持箱子姿态、落箱跟随抓取、不翻腕优先、大臂后倒不限

用户决定（看完全部路径后的七个问题，回复）：“一是按A、B、C三条建议执行，二是取消落箱姿态固定是腕上构型，三是取消大臂向后倒的档位，改为大臂向后倒不受限制”。A＝回程一律先试直连，过不了才用中间点；B＝中间点同步补偿 J4，箱子姿态不变；C＝腕下抓的箱子用同侧腕部落箱，排序上恢复“不翻腕优先”（只要有不翻腕又通过门限的解就先用它）。这一条取代 11-25 第 6 条“取消‘不翻腕优先’”，但只改排序，不新增门限。

实现（PYTHON 流程，代码缺省开启，NATIVE 拒绝启动）：
- **A**：开启 `loaded_return_retry` 时，带载回程总是先规划直连 Pilz。11-26“接近走了中间点，回程按镜像走”只在关闭该开关时保留。直连在规划阶段或发送审计中失败，才按同一脱离方案重试：先试镜像中间点，再试抬升/后退中间点，最后用 OMPL。
- **B**：回程中间点令 J2+J3+J4 等于脱离终点的值（J2/J3/J4 轴平行，源 URDF 正运动学核对误差 3.6e-16），箱子姿态不变，只整体后退。接近段（空载）不补偿。
- **大臂后倒**：取消 0/15/30° 档位，按 5° 步长搜索到官方 J2 上限 135°（步长是搜索分辨率，不是限值）。J3 到下限 −160° 后保持不动，小臂随大臂一起后倒。同一次回程搜索里，相同的关节线检查结果复用。
- **不翻腕优先**：`posture_preference.wrist_flip=NO_FLIP_FIRST`。在朝前分支内部，sin J5 与参考同号的分支排在翻腕分支前面；参考 |sin J5| < sin 1° 时不排序。
- **落箱跟随抓取**：`release_branch=NEAREST_GRASP_BRANCH` 下不再“起点已朝下就原地落箱”，每个目标都重新求落箱逆解，保留该高度全部有效解。实际抓取后，按离抓取构型的原始关节行程排序：先用最近的那个，它的带载回程（含重试）失败再换下一个，即“先同侧，不行再翻腕”。换用的解按释放端点同样做完整校验。抓取参考分支在接近门限把接触解全部滤掉时，改用未过门限的接触解（L10_C1：接近分支 35°，接触分支 50°–116°，都超过 45°）。
- **脱离失败换分支**：`detach_failure_next_branch=NEXT_IK_BRANCH`。某分支的全部脱离方案都失败（直线脱离或其带载回程）时，检查并规划下一个端点通过的逆解分支，与接近（11-21）、接触（11-25“加上换分支”）失败相同。L10_C4 的不翻腕分支（J3 −134°）没有直线脱离解，需要这一条。
- J6 绕圈修正 `ik_winding=NEAREST_TO_REFERENCE` 见上一节追加段。

整面重跑（间距 0.08 m、去掉顶两层、皮带顶面 z 0，原生 `install/moveit-dev14`；`outputs/sim-face-20261128/full-v5`，查看器 `outputs/viz/face_unloading_full_v5_20261128`）：
- **13/60**（上一轮 12/60）：L12 五箱、L11 五箱（L11_C3 首次卸下），L10 卸下 C3、C2、C5。13 箱全部是腕上抓取、腕上落箱，接近和回程都不翻腕；L11_C2、L10_C2 改用腕上（上一轮翻腕）。
- 回程：2 箱直连（L12_C3、L11_C3）；11 箱直连没过审计，改走一个补偿 J4 的镜像中间点，大臂后倒 5–35°。规划 3.5–23 s，运动 52–96 s。
- **更正（2026-11-29）**：此前写的“直连多为 1.4931–1.4995 mm，只差几微米”是误读。发送审计按块检查，每块只报告第一个低于 1.5 mm 的采样点；采样很密，第一个越线点自然只比 1.5 mm 少一丝，不是全程最小间隙。逐块核对 `return-sent-p*-native.json`：这 11 箱和 L10_C4、L10_C1 的直连回程后续块都是 `INTERSECTION_OR_CONTACT`（真实穿透），碰到的是同层相邻箱、下层箱或左挡板 part_072；L10_C1 还有吸具 part_000、link_5 穿进左挡板。越线都发生在回程刚开始时（L10_C4 行程 4%，L10_C1 行程 0.8%）：箱子只拉出垛面 10 mm（`detach_outward_clearance_m` 0.01），列间空隙 9.5 mm，关节插补一转身，箱角就扫回相邻箱或挡板。下面 L10_C4、L10_C1、L09 的“差微米”同理更正。
- **L10_C4**：不翻腕分支没有直线脱离解，换到腕下分支后依次试了三个落箱解，都不通：
  - 同侧腕下（J5 −90°）：需要 J4 ≈ 176°，离 J4 限位 178° 只差 2°。抓取时 J4 −87°，走不了近路，带箱回程 J4 要转约 263°，箱子跟着甩。
  - J1 −86.5° 的解：也不通。
  - 腕上（翻腕）：直连回程在行程 4% 处越线（首个越线点 1.4995 mm），后续箱子穿进 C5 和场地件 part_341；中间点和 OMPL 20 s 都没找到路径。
- **L10_C1**：落箱不再照搬上一轮起点，J6 方位按本箱接触方向重算后，直连回程在行程 0.8% 处越线（首个越线点 1.4952 mm），后续箱子、吸具 part_000 和 link_5 穿进左挡板 part_072。中间点和 OMPL 都没找到，同侧腕下落箱也不通。v4（`full-v4`，还按固定起点落箱）卸下了 14 箱，其中包括 L10_C1。
- **L09**：只有腕下分支能通过大臂 45° 门限（腕上分支大臂离竖直 55°–170°）。起点是腕上，空载接近必须翻腕：J5 过 0° 时吸具 part_039 靠近小臂 link_3，首个越线点 4.991–4.999 mm（要求 5 mm），但后续最小间隙为 L09_C3 1.553 mm，L09_C2 直接穿透。这段距离只取决于 J4–J6，大臂后倒多少都没用（22 个中间点第一段全部同样失败）；OMPL 20 s 也没找到。
- 中间点不设上限以后，全部失败时一次回程搜索要 50–70 s（同一回程最多约 200 条关节线检查）。
- **追加（2026-11-29，用户“先试拉出 50 mm”）**：只在仿真里把直线脱离从“箱深 + 10 mm”改为“箱深 + 50 mm”（`--detach-clearance-m 0.05`，代码和现场配置未改），第 11、12 层视为已卸，只跑第 10 层（`outputs/sim-face-20261128/l10-pull50`，证据 `docs/evidence/20261128_face_unloading_review2/l10_pull50_vs_pull10.json`）。结果 2/5：C3、C2 仍卸下；C4、C1 仍失败；C5 反而失败，因为 50 mm 直线脱离规划不出来（Pilz LIN 降到 0.05 倍速仍失败）。C4 的直连回程不再撞 C5，但后续箱子穿进右挡板 part_341；C1 仍是吸具 part_000、link_5 穿进左挡板 part_072。两块挡板沿 X 从 −0.807 m 一直延伸到 +0.193 m（左挡板内面 y −0.497 m，右挡板内面 y +0.210 m），机器人和箱堆都在这条 707 mm 宽的通道里，基座离右挡板只有 210 mm。所以拉得更远或加大箱堆距离都不会让通道变宽；降低 1.5 mm 阈值也无效，因为这些是真实穿透。
- **追加（2026-11-29，用户“试通道中线中间点”）**：新增 `loaded_return_centre_via={mode: FREE_LANE_CENTRE_THEN_TURN, basis}`（代码缺省开启，实现者机制，待用户审阅；PYTHON 流程，NATIVE 拒绝启动；`DISABLED` 可关）。在带载回程重试里，排在镜像中间点之后、抬升/后退中间点之前：
  - 箱子沿吸附面法向直线退出 6 cm（不行再 12 cm），再保持姿态横移到“自由通道”中线，然后转身去落箱位。先试从中线直接转过去，再接镜像的保持姿态后倒中间点（两段，再三段）。
  - 自由通道：在箱子退出后所占的前后和高度范围内，取左右两侧最近的场景盒子（`free_lane`），不写死挡板编号；被盒子压住或一侧无界时不用。
  - 直线退出和横移按每 8 cm 一个逆解点（`CENTRE_VIA_STEP_M`），相邻点任一关节变化超过 30° 视为换分支，不用（`CENTRE_VIA_MAX_KNOT_STEP_DEG`）；6/12 cm、8 cm、30° 是实现者取值。每段沿用带载回程关节线检查，规划出的段做完整发送审计，门限和间隙都不变。
  - 第 10 层重跑（`outputs/sim-face-20261128/l10-centre`，拉出仍为 10 mm；证据 `docs/evidence/20261128_face_unloading_review2/l10_centre_via.json`）：**3/5，和 v5 相同**，C3、C2、C5 卸下，C4、C1 仍失败。`l10-centre-wrong-key` 是读错上下文字段（`attached`，应为 `attachment`）时跳过了中线中间点的一次运行，不作证据。
  - **L10_C1**：退出和横移各段全部通过，箱子能移到通道中线（右移 279 mm，通道 −0.4968 … 0.2097 m）。卡在之后转身：从中线直接转向落箱位，箱子撞顶部上盖板 part_125（z 0.800 m）；接后倒中间点时，大臂后倒那段 link_2 撞 link_5（72 条），后倒之后再转身又撞左挡板 part_072（29 条）或上盖板（25 条）。
  - **L10_C4**：抓取用的腕下分支腕心（link_5 原点）离 J1 轴只有 0.155 m，退出 6 cm 后为 0.095 m，已接近肩部奇异。往左横移 8 cm 的逆解 J1 要从 −38.2° 跳到 6.3°（44.5°），按换分支拒绝；退出 12 cm 无逆解。所以这箱从抓取位置就横移不出来。
  - 代价：这组中间点在失败时每箱多 0–20 s 搜索（L10_C1 正吸 178 s，v5 为 167 s）。
  - 三维回看（2026-11-30，用户“把这两箱的失败，做到三维查看器里”）：`tools/visualize_face_unloading_3d.py` 读入回程重试记录（`return-via/centre/lift-detach-retry.json`），每一类失败（同一族、同一段、同一碰撞对）画一条关节直线路径，从第一个不足点起碰撞件标红、TCP 线变红，打开时停在失败点；直连回程的 10 块发送轨迹审计各列首个不足点；中线中间点的 TCP 目标画成小方块（橙色 = 未到达）。每个采样显示带载箱体与场景箱体的重叠深度（箱体几何、分离轴计算，仅显示用；连杆和吸具是网格，不在此计算）。新增 `--only` 只取指定箱子。输出 `outputs/viz/face_unloading_l10_failures_20261129`（端口 8779）。只读保存的记录，不规划、不连设备。
- **追加（2026-11-30，用户“L10_C1 … 真就没有解法了吗？”）**：离线探测（`docs/evidence/20261128_face_unloading_review2/l10_c1_return_probe.py`，结果 `l10_c1_above_release_probe.json`）。同一仿真配置、场景和带载回程检查，规划器代码未改。
  - 找到解：落箱用规划器首选的那一个逆解 [71.8, 29.2, −111.3, −7.8, +90, −66.8]°。先 Pilz PTP 到落箱位正上方 2 cm，再 Pilz LIN 竖直下降。两段都走规划器的 `checked_segment`（原生规划、5 ms 发送网格、分块发送审计），全部通过，运动 36.7 s。上方 5 cm、10 cm 也通过。吸具最多上仰 3°，之后低头到竖直向下，箱子不朝上。
  - 规划器没找到的原因：
    - 直连关节线在 70% 处，箱子斜着扫进落箱窄缝，离纵带 part_404 只有 1.497 mm（要求 1.5 mm）。
    - 中间点、中线、抬升几类重试只改前段，最后一段仍是同一种斜扫。
    - OMPL 进不了窄缝：落箱位在两立柱之间，箱底离带面 20 mm，180 s 也失败。
    - 随后换到 J5 −90 的落箱逆解。这一支要 J4 ≈ −184°，超出 −178° 限位，只能反向转 269°，于是出现“先翻腕箱子朝天，再朝下”的路径。
  - 另外排除了两条思路：
    - 边平移边低头：会碰到 J4 限位。
    - 在 J5 = 0 处换腕：ECO65 腕部不是球腕，换腕时 TCP 会移动 220 mm。
  - 三维查看（用户“把你找到的L10_C1的解在三维查看器里给我看”）：
    - 路径存为 `l10_c1_above_release_path.json`，每 8 个发送点取 1 个。
    - 查看器新增 `--found-path`：这一箱排在第一个，打开时就选中 ⓪ 组，可播放（带箱）。每个采样显示所在段、运动时间、吸具轴线俯仰和箱体间隙；落箱位上方的中间点画成绿色小方块。
    - 只用于显示，没有执行许可，物理验收 NOT_RUN。

测试：`tests/test_single_carton_face_unloading_20261128.py` 15 项，覆盖不翻腕排序（L10_C2 实际分支）、J4 补偿正运动学、回程先直连、落箱跟随抓取与回退、脱离失败换分支；`tests/test_single_carton_arm_gate_mast.py` 改为不设档位。单箱全部定向测试 1099 项通过；改完“落箱回退/换分支”后，规划相关的 14 个文件 334 项再次通过。原生代码未改，所以没跑 `m710_clearance_test`。离线仿真不可执行，物理验收 **NOT_RUN**。

## 2026-11-29 三维仿真环境：计划回放与真机同步

用户 2026-11-29：“仿真环境已经建好，我想实现，一是规划出的路径可以在仿真环境中查看，二是真机运行时，仿真也同步运行。”

在已有的三维仿真环境视图上实现（连续抓放页右栏常驻；单箱页点“三维仿真环境”切换）。只改显示：不进入场景、计划、检查、执行条件、设备或阀门。

- **计划回放**：视图工具栏下新增回放条——“▶ 回放计划 / 暂停”、时间滑块、倍速（×0.5–×8）、“● 回到实时”。回放的是完整计划每一段实际下发的关节点（`package.prepared.points`），不是另算的插值路径。目标箱在接触段结束后随吸具移动，到释放点后留在释放位置。各段的规划 TCP 路径按段着色画出，当前段加粗。回放时实体机器人走计划，真机当前位置以半透明蓝色机器人保留在画面里；浮层第一行标明“规划回放（规划结果，不是机器人反馈）”。
- 规划完成后路径线自动显示，机器人仍在实测位置。点“查看完整轨迹预览”时，若三维视图正在显示，同时从头回放一次；该按钮仍是执行前提，条件不变。复位 / 移到观测起点的计划同样显示路径。
- 计划变化、观测作废、或真机开始执行（循环或复位）时，回放自动结束并回到实时。
- **真机同步**：执行期间机器人按实测关节显示，数据取自循环监视线程已有的 50 Hz 反馈（`cycle.last_feedback.actual_q`），视图自己不发任何设备请求；空闲时仍用机械臂视图的 10 Hz 采样。执行期间刷新 10 Hz（原 5 Hz），回放约 30 Hz。浮层显示当前阶段、本段已发送比例、最大跟踪误差；规划路径上有指令进度点，实测 TCP 轨迹以白线画在规划路径旁。
- 吸附确认后目标箱按计划的附着变换画在吸具上（不是实测箱位），从冻结场景的原位置隐藏；压力确认释放后留在释放时的位置（之后去向未建模）。停止不释放：只要“可能持箱”标志还在，箱子一直画在吸具上。空载演练（不吸附）时箱子不随动。
- **离线查看已存记录**：`.venv/bin/python tools/view_plan_in_sim.py <task_id> --config <现场配置>` 打开同一视图并回放该记录的 `complete-plan.json`，不导入也不连接设备；`--screenshot` 按时间点导出画面。
- 实现：`workbench/single_carton/scene_motion.py`（时间轴、实机跟随、每帧显示状态，不依赖 Tk 和 MuJoCo）、`scene_gpu.py`（第二套半透明机器人、路径线与箱体作为每帧装饰几何）、`scene_view.py`（回放条；无 EGL GPU 时的 Tk 画布视图同样支持，实测位置画成线框）。
- 实现者的显示取值，待用户确认：建立真空和释放在回放里各停 1 s（示意，实际按压力判定）；不做物理仿真；执行期间 10 Hz 刷新。
- 检查（`docs/evidence/20261129_sim_playback_sync/report.json`）：用 11-26 的完整计划记录 cc2546c8 在虚拟显示里回放——4 段、运动 93.7 s；吸附瞬间随动箱位与目标箱位差 3e-12，释放后箱位与计划释放位姿差 3e-15；时间轴构建 30–60 ms（每个计划一次），每帧渲染中位 27 ms。实机同步只用假循环对象驱动检查过（无设备）。连续抓放入口 `--ui-smoke` 通过。截图在 `outputs/viz/sim_playback_sync_20261129/`（含现场 CAD，不入库）。
- 测试：新增 `tests/test_single_carton_scene_motion.py` 8 项和一项预览联动测试；场景视图、单箱界面、连续作业、智能助手定向共 118 项通过。更大范围的关键字回归中有 5 项失败、8 项报错，所在文件都不引用本次改动的模块；其中 `test_continuous_job::test_expired_plan_reobserves_and_replans` 在那次高负载运行里失败一次，单独重跑三次均通过。
- 未做：没有连接真机、相机或真空；现场正在运行的工作台（现场目录 20261128-db923a6）未重启，不含本改动；原生与规划代码没改，没跑 `m710_clearance_test` 和原生组件检查。物理验收 **NOT_RUN**。

## 2026-11-30 带载返回重试：先到释放点正上方再落下（loaded_return_above_release）

用户决定 2026-11-30 “加上方落箱并重放”（现场 d4e03cad：右箱接近/接触/脱离通过，带载直连返回去的是手腕翻转的释放姿态，J4 109° → -168°，箱子扫过下方大箱、侧板 part_341 和邻箱；镜像中间点重试到 J3 下限 -160°；OMPL 5 s 超时；90 s 规划时间耗尽，左箱未搜索）。

- `loaded_return_above_release={mode: ABOVE_RELEASE_THEN_DOWN | DISABLED, basis}`，代码默认打开（PYTHON 流程；NATIVE 配置报错）。在 `loaded_return_retry` 里最先尝试：释放位姿正上方 2 / 5 / 10 cm（实现者取值）、吸具姿态不变、离释放构型最近的逆解（关节变化 > 30° 视为换分支，不用）；先各高度直连，再各高度经镜像保姿中间点；最后一段从上方落到释放位姿。每段照旧做带载关节直线筛查，规划出的整段照旧做完整发送路径审计，没有任何豁免、阈值或间隙改动。之后的镜像中间点、通道中线、抬升、OMPL 顺序不变。
- 离线重放 d4e03cad（冻结场景、现场配置 `_simSR`）：右箱 11.4 s 得到完整计划，经镜像中间点（大臂后倒 35°）+ 释放点上方 2 cm，落到手腕朝上的释放姿态（J4 9°、J5 90°），4 个吸盘密封，运动约 71.6 s，返回段审计锚点最小距离 1.66 mm（要求 1.5 mm）。证据 `docs/evidence/20261130_above_release/replay_d4e03cad.json`。
- 未做：真机运行（NOT_RUN）；左箱未搜索（右箱已成功）；m710_clearance_test 和原生检查未跑（原生代码未改）。

## 2026-11-30 连续作业计划有效期放宽到 120 s（用户"作业也放宽"）

- 现场两条记录 a0339bbf、fa6a4af8 规划都是 PASS，但从冻结曝光到规划完成已过 39 s / 27 s，超过 11-26 定的 30 s，执行按钮显示"计划已过期"而锁住；没有发出任何运动。
- `continuous_job.plan_validity_s` 代码默认值和上限由 30 s 改为 120 s（= 11-19 单箱有效期，`plan_validity()` 的上限），依据 `User decision 2026-11-30 "作业也放宽"`。入口仍只收紧不放宽；连续作业的自动轮次与手动"预览→执行"使用同一有效期。
- 现场配置 `single_carton.field_step_layout_v2_calib20261130_simSR.json`（现场目录，未入库）的 `continuous_job.plan_validity_s` 由 30 改为 120，原文件备份 `.bak-20261130-before-validity120`。
- 执行前的会话、版本、起点关节、发送路径审计、压力门限等检查全部不变；有效期只决定计划能否开始执行。测试：`tests/test_continuous*.py` 25 项通过。物理验收 NOT_RUN。

## 2026-11-30 实测接触位姿的唇口压入只记录不拒绝（用户"只记录不拒绝"）

- 现场记录 c409f612：规划 PASS，真机走完接近与接触段后，用实测关节算接触位姿，4 个密封杯有效（最大间隙 0.30 mm ≤ 0.4 mm），但边缘唇口压入箱面 0.48 mm，超过 0.4 mm 唇口限，报 `ACTUAL_CONTACT_POSE_NOT_SEALED`，吸真空前停止（停止已确认，阀门未动作，未吸住箱子）。计划中唇口压入 0 mm；实测 J2/J4/J5 比计划少走 0.055°/0.051°/0.019°（到位容差内的静态偏差），TCP 沿法向多进 0.3 mm、倾斜 0.1°。
- 新开关 `actual_contact_lip_penetration={mode: REJECT | RECORD_ONLY, basis}`，代码默认 RECORD_ONLY（`optimization_defaults`，依据 `CODE_DEFAULT_USER_DECISION_2026_11_30: "只记录不拒绝"`）；缺省或 REJECT 保持原来的合并判定。只作用于执行时用实测关节做的接触检查（`runtime.actual_contact_decision`，到位时和真空确认等待期间都调用）：唇口压入照常计算并写入 `actual_contact_fk` 记录（`policy`、`decides=false`、`record`），不再否决；密封杯的覆盖、间隙、法向仍决定是否继续，之后照常用 -60 kPa 压力门限判定。
- 规划时的唇口 0.4 mm 限、发送路径审计、所有碰撞与间隙规则不变。用 c409f612 的实测关节复核：新判定通过（密封有效，唇口 -0.477 mm 只记录）。
- 测试：`tests/test_actual_contact_lip_record_only_20261130.py` 3 项。现场目录已同步（备份 `*.bak-20261130-before-liprecord`）。物理验收 NOT_RUN。

## 2026-11-30 现场感知 / 规划变慢的诊断与修正（用户"把中间点放回最前，其余按你的意见来改"）

现场 a0339bbf / fa6a4af8 / c409f612（19:12–19:24）：感知 10.8–14.0 s、规划 13.6–19.6 s；11-26 的 9ec45e42 为 3.2 s / 5.9 s。离线重放感知同样 14.9 s，所以不是界面、语音或三维视图抢 CPU。证据 `docs/evidence/20261130_latency_regression/report.json`。

- **感知**：`runtime.perceive` 对每个被拒检测面（下面的大箱子）算一次接触候选，只作附带证据（`contact_candidate_check`，不参与任何判断）。11-26 / 11-28 单触点改为“朝机器人每 1 mm 检查”后，大面每个 0.9–2.5 s，每帧 3–4 个串行，共 6.3–8.3 s。新开关 `rejected_contact_check_processes`（代码默认 4，0 = 原来串行）：在规划器建好后立即交给常驻 spawn 子进程并行计算，与场景构建重叠，写 `site-scene.json` 前汇合；同一函数 `rejected_contact.check`、同一输入，记录格式与内容不变；子进程不可用或损坏时在本线程照原样计算。
- **带载返回重试顺序**（用户决定）：镜像中间点 → 释放点正上方 → 通道中线 → 抬升 → OMPL。三条记录都在第 8 个镜像中间点选项通过，返回段运动 27.6 s（原正上方方案 29.4–29.5 s）。
- **中间点贴限位的数值问题**：镜像中间点把 J3 钳在正好 -160°；发送网格插值后为 -2.7920000000000003 rad，超出下限一个舍入单位，审计报 `JOINT_BOUNDS`（a0339bbf 9 次重放 8 次失败、最终 NO_PLAN）。`approach_vias` 改为钳在限位内 `VIA_BOUND_INSET_RAD = 1e-6 rad`（0.00006°），并严格在限位内筛选；官方限位不变。接近段中间点用同一函数，一并生效。
- **有序并行筛选**：新开关 `ordered_parallel_via_screen`（代码默认开）：镜像中间点、正上方、抬升三组选项的关节直线筛查同时分到最多 6 个原生进程，按原顺序取第一个通过的，记录行与串行一致（之后同时筛的选项不记入汇总，但其原生请求文件仍在）；排在被选项之前的选项出错时照常报错。重放：a 23.8 → 18.8 s，f 18.2 → 14.7 s，c 34.5 → 25.9 s（选中的选项相同）。
- **测过但未保留**：只记录审计（桅杆 / 吸盘接近）在决策审计通过后提前开跑，没有收益（进程已满载：a 18.8 vs 18.6 s、23.3 vs 23.8 s），已撤回。
- 重放说明：20:23 现场工作台启动后负载 4.7–5.0，之后的计时偏大、只能粗略比较；现场界面运行期间停止了测量。按镜像中间点优先，这三条记录的规划仍比原“正上方优先”慢（a0339bbf 18.6 s vs 15.4–15.6 s，负载不同）；被拒面证据并行化的收益在感知侧，重放工具不经过 `perceive`，没有用重放量到。
- 测试：新增 `tests/test_latency_fixes_20261130.py`；整面卸箱、优化默认值、未知尺寸、桅杆、静止重叠、唇口只记录定向共 71 项通过。未做：`m710_clearance_test` 和原生检查（原生代码未改）。物理验收 NOT_RUN。
- 2026-12-01 补充：现场界面关闭后，用现场配置的真实工具数据核对三条记录的被拒面接触证据：4 个子进程结果 = 本线程串行结果 = 现场原记录，逐字相同（串行 5.7–7.2 s，子进程 1.8–2.0 s，`docs/evidence/20261130_latency_regression/rejected_contact_pool_equivalence.json`）。随后同步现场目录：`config.py`、`optimization_defaults.py`、`planner.py`、`runtime.py`、新文件 `rejected_contact.py` 及两个测试文件（同步前逐一比对，现场与主目录只差本节改动；备份 `*.bak-20261130-before-latency`）；现场目录 `--check-config` 通过，同一组 71 项定向测试通过。界面需重启才用上新代码；新代码尚未在现场运行。

## 2026-11-30 接近段临时多走 6 mm（相机外参现场修正）与真空复位按钮

用户原话："现在标定所用的针尖的末端刚好到吸盘唇边，按此标定的结果，接近段吸盘只运动到箱子面前很近的地方就停下了，吸盘未'压入'箱子，导致无法吸附。我准备新买一个更长的针尖来做标定，在我买回来之前，接近段需多运动6mm保证吸盘与箱子充分接触。二是真空系统吸附出问题时，要添加复位按钮。"

- 现场记录 2fa38e5b：实时优先级已生效（SCHED_FIFO），接近、接触完成，实测接触检查通过；压缩机 182 kPa，阀门打开后储气罐 -79 → -67 kPa，吸具只有约 -3 kPa（漏气），4 s 后 GRIP_PRESSURE_TIMEOUT，进入"可能持箱"锁定，界面无法退出、无法真空实测。
- `camera_extrinsics_field_correction={mode: DISABLED | SHIFT_ALONG_HORIZONTAL_HEADING, distance_m (0 < |d| ≤ 0.02), basis}`（`coordinates.apply_field_correction`，两个界面入口加载外参后应用）：把 link_1 相机坐标系沿光轴在 link_1 水平面上的投影平移 distance_m，所有测得的箱子、支撑和点云一起远离 distance_m，规划的接触点随之多走同样距离，接触、密封、唇口、碰撞检查都按平移后的几何计算，阈值不变。原标定文件字节、SHA-256、状态不变；修正、朝向和原矩阵写进 `raw.field_correction`（状态 FIELD_CORRECTION_NOT_CALIBRATION_EVIDENCE），界面外参说明显示"现场临时修正"，每个任务记录 `camera_extrinsics_field_correction` 事件。不是代码默认；现场配置 `single_carton.field_step_layout_v2_calib20261130_simSR.json` 设 0.006 m（备份 `.bak-20261130-before-cam6mm`）。用当天外参与 q_start 核对：测得点在基座系平移 (-5.99, +0.38, 0) mm，即沿箱面法向远离机器人。换长针尖重新标定后应把 mode 改为 DISABLED。STEP 布局是 CAD 设计变换，不受影响。
- 真空复位按钮"⟲ 真空复位（释放）"（`TaskManager.vacuum_reset`）：仅在任务停止已确认（FAILED/CANCELLED）、吸具处于可能持箱且真空归该任务占用、没有其他操作时可用。点击后先弹确认框（提示若确有箱子会脱开），再对该任务的真空占用发送配置的释放指令，用原释放门限判定（≥ release_above_kpa、新鲜读数保持 release_dwell_s、release_timeout_s 内）；确认则解除持箱锁定（可退出、真空实测、复位回起点），未确认则保持锁定。机械臂不运动；任务记录 `vacuum_reset_start` / `vacuum_reset_result`。压力门限函数提为 `vacuum.pressure_gate`，真空实测共用。停止、故障、关闭仍不自动释放。
- 测试：`tests/test_vacuum_reset_and_camera_correction_20261130.py` 6 项（假串口），与真空台架、几何、连续作业测试共 55 项通过；现场目录无设备启动检查通过。现场目录在界面关闭时同步：`coordinates.py`、两个 `ui.py`、`vacuum.py`、`vacuum_test.py` 整文件复制；`runtime.py`、`config.py` 只叠加本次改动（主目录另有未提交的延迟优化改动未带入），备份 `*.bak-20261130-before-vacreset`。未做 6 mm 修正下的离线重放；物理验收 NOT_RUN。

## 2026-12-01 吸附失败只记录、继续走完流程；连续抓放 2 箱

用户决定 2026-12-01："以后若是吸附不成功，只记录但不停下，把完整的流程走完"，"我想连续抓放2箱"。

- `grip_failure_policy={mode: STOP | RECORD_RELEASE_AND_CONTINUE_EMPTY, basis}`（`single_carton/cycle.py`）。缺省或 STOP = 原来的停止（load_may_be_held）。这是关掉一个门限，不是优化开关，所以不做代码默认值，只写在现场配置里。
- RECORD_RELEASE_AND_CONTINUE_EMPTY（实现者的安全读法，待用户审核）：吸附压力超时时记 `grip_failure_recorded`，立刻发释放指令（19），在接触位等释放规则成立（≥ -10 kPa 持续 1 s，4 s 超时），之后才继续脱离、搬运、释放、撤回、空载返回；这几段不判持箱压力丢失；本轮结果 `CYCLE_COMPLETE_GRIP_NOT_CONFIRMED_NOTHING_CARRIED`，不是 PHYSICAL_CYCLE_COMPLETE。释放没有确认时仍按原规则停止并锁定可能持箱。吸附成功时流程和持箱监视都不变。
- 不选"阀门保持吸附继续走"：699ca6fa 里吸具在超时后 14 s 才吸住（-81 kPa），弱吸附带箱搬运可能半路掉箱。
- 连续作业：`max_cartons` 只数吸附成功的轮次；吸附失败的轮次记 `grip_failed`；连续 3 轮吸附失败（`MAX_CONSECUTIVE_GRIP_FAILURES`，实现者的值）作业结束 `GRIP_FAILED_REPEATEDLY`。现场配置 `continuous_job.max_cartons=2`。
- 测试：`tests/test_grip_failure_record_and_continue_20261201.py`（7 项，假设备，不连设备、不写阀门）。实机未运行，physical acceptance NOT_RUN。

## 2026-12-01 真空板断线后可以重新连接（持箱锁定时）

用户报告 2026-12-01："软件无法关闭，这个问题出现几次了，二是真空板连接不上，刚刚还能连上的"。真空实测 vacuum-test-20261201-141908-432：吸附 -81 kPa 后发释放指令（0x13，6 字节已写出），0.13 s 后内核记录 USB 串口（CH341，3-6.4.4）断开，2 s 后重新枚举为 ttyUSB0。释放结果 RELEASE_PRESSURE_ERROR，测试保持持箱标志；重连被 `VACUUM_TASK_OWNS_CONNECTION` 和"可能持箱不得切换设备"拒绝，释放、复位、关闭都要连接，于是锁死。

- `VacuumOwner.connect` 在已有占用（任务或实测）时也允许重连：不写阀门，保留占用和持箱标志，写入保持禁止，直到操作员点释放（实测"释放测试"或"⟲ 真空复位"）才重新允许；记 `vacuum_reconnected_while_claimed`。
- `SingleBackend.command` 在持箱/任务锁定时只放行"重连已断开的真空板"；相机、机械臂、断开真空板仍拒绝。
- 断线原因是硬件（电磁阀切换时 USB 串口掉线），软件只能让恢复可行；建议检查 USB 线/集线器、电磁阀线圈续流和电源。
- 测试：`tests/test_vacuum_relink_while_held_20261201.py`（2 项，假串口）。实机未运行。

## 2026-12-01 下午：压力判据不能证明持箱；释放高度 0.20 m；单箱并入作业；接触位密封检查只记录

用户决定 2026-12-01 "按建议改"（针对：落箱前箱子靠近机械臂下方支撑框架；单箱与连续流程合并；10 mm 后仍未吸住；吸附时间是否太短）。

- 发现：作业 00eca8ee 第 1 轮 bf0ab8b6 记为 PHYSICAL_CYCLE_COMPLETE，吸具压力开阀后 0-2 s 为 -3 kPa（有气流），第 2 s 起 -80~-82 kPa 一直到释放，但用户现场确认箱子没有被吸起（只被推后约 2 mm）。12 个吸盘的被动单向阀在没有密封时关闭，吸具管路随即到满真空，所以吸具压力表到 -60 kPa 不能证明持箱。"只吸一下子"是单向阀关闭、气流停止；阀门一直保持吸附直到释放点。该轮的 PHYSICAL_CYCLE_COMPLETE 不代表搬运了箱子。真空实测 vacuum-test-20261201-141827/141845/141908 在 0.5-0.8 s 内到 -80 kPa，若当时吸盘前没有遮挡也是同一现象。建议用手把同款纸箱按在 4 个吸盘上做实测，区分"吸盘/单向阀与纸箱不匹配"和"定位误差"；单靠这一个压力通道无法区分空吸和持箱。
- 释放点 TCP 高度 `release_pose.start_height_m` 0.13 → 0.20 m（现场配置）。按 bf0ab8b6 的计划计算，0.13 m 时 0.206 m 深的带载包络底部在 z -0.072 m，离机械臂下方支撑框架杆件 3.6 cm（layout_part_285）/4.1 cm（211）/4.7 cm（555）/4.8 cm（283）；离线重放 bf0ab8b6（--frozen-scene，0.20 m）6 s 得到完整计划，包络底部 z -0.002 m，8 cm 内只剩 283（侧向 4.8 cm）和 211（6.4 cm）。落到皮带的高度增加 7 cm。
- 单箱并入作业（`continuous/ui.py`）：作业窗口隐藏"执行单箱"按钮，只保留"▶ 开始作业"，箱数 1-20（默认取配置 max_cartons，上限 20 为实现者的值），设 1 即单箱；"查看完整轨迹预览"改为可选的"查看轨迹（三维回放，可选）"，不再是执行前提；执行时三维视图按实测关节同步（LIVE）。单独的单箱入口不变。这取代 11-29 "查看完整轨迹预览 stays the execute precondition" 在作业窗口中的效力。
- `actual_contact_seal={mode: REJECT|RECORD_ONLY, basis}`（`runtime.actual_contact_decision`）：RECORD_ONLY 时接触位实测 FK 的密封检查（间隙 0.4 mm、法向、覆盖）只记录不停机，之后由压力判据和 grip_failure_policy 处理；缺省 REJECT。属于检查关闭，只写现场配置，不做代码默认值。原因：作业 a9ebf736 / ca7aee32 在开阀前因实测间隙 0.435 mm 停机。规划阶段的密封规则不变。
- 测试：`tests/test_actual_contact_seal_record_only_20261201.py`（4 项）；连续作业/循环相关 62 项通过；作业窗口在虚拟显示中检查（执行按钮未显示、箱数 1-20、按钮文字）。实机未运行。

## 2026-12-01 吸盘摆放：尽量多的吸盘完整落在箱面上

用户决定 2026-12-01："把摆放规则从'只用下两排'改成'让尽量多的吸盘完整落在箱面上'"（箱子实际 177 × 134 × 113 mm，177 × 134 面朝机械臂；"箱体 3 维尺寸恢复不准"另开对话处理，这里用现有测得尺寸继续测试）。

- `contact_search.single_contact.vertical_placement=MOST_CUPS_ON_FACE`（代码默认值，取代 11-25 的 LOWER_TWO_ROWS_ON_FACE，后者仍可在配置里选）：竖放阵列（4 排沿 Z、3 列沿 Y）每一段连续的排都试着以箱面中心居中，再配合横向规则会考虑的位置（不移、每列、相邻两列中点）数完整密封的吸盘；吸盘最多者胜，同数时阵列更高者胜（空出的排在箱顶上方），再取位移较小者。之后横向仍按 `in_face_shift`（LATERAL_TOWARD_ROBOT_MAX）。密封、接触和所有检查不变。
- "完整落在箱面上"按 CAD 密封圈（直径 41.1 mm，排距/列距约 45 mm）加 3 mm 留边判断：12 个全部需要约 186 × 143 mm 的面；12 个唇口合起来 180 × 137 mm，比真实的 177 × 134 面每边大约 1.5 mm。所以测得的 171 × 130 面（以及真实的 177 × 134 面）按规则最多 6 个（3 排 × 2 列）。
- 离线重放 0289b141（现场配置，--frozen-scene）：完整计划，密封吸盘 008/010/014/016/020/022（原 4 个：014/016/020/022），最小留边 3.5 mm，规划 23.0 s（现场该轮 19.9 s；慢在第一个逆解分支脱离未通过后换分支，与新规则无关）。另试过"整个阵列中心对准箱面中心、不横移"（FACE_CENTER + in_face_shift NONE）：也能完整规划，但按规则只有中间列 2 个算完整密封。
- 测试：`tests/test_most_cups_on_face_20261201.py`（171×130→6、104×129→4、200×160→12；3 排居中、空排在上；代码默认值与校验）；两个旧默认值断言改为 MOST_CUPS_ON_FACE。实机未运行。

## 2026-12-01 密封判据改为中间通气孔；三维查看器显示吸附情况

用户决定 2026-12-01："一是让吸盘中间真正通气的地方能附着到箱面，吸盘唇边可超出箱面，二是每个直径 41 mm，再留 3 mm 边，为什么要留3mm。三是把吸附情况，在3维查看器里给我看"。

- `contact_search.seal_contour={mode: CAD_LIP_RING|CENTRE_OPENING, opening_radius_m, basis}`（`geometry.seal_contour_policy`；只写现场配置，属于判据放宽）：CENTRE_OPENING 时，所有密封规则（落在箱面内且留边 3 mm、间隙、法向、深度支撑；规划候选、C++ 接触段/带载段审计、接触位实测检查）判断的圈换成吸盘中间通气孔：CAD 吸盘接头通孔（FG42S-G2M，圆柱半径 3 mm），画在唇口接触平面上、以唇口圈中心为圆心（`opening_ring` 把 CAD 唇口圈按比例缩到 3 mm，同平面、同点数）。C++ 端用的是同一份 process geometry 的 contours（规划器 `_build` 里替换），不需要重新编译；唇口仍是独立的碰撞体，碰撞和穿透规则不变。持力计算的倾覆凸包改用通气孔圈（更保守）。
- 横向位置：CENTRE_OPENING 时，在吸盘数相同的位置里先选唇边超出箱面最少的（居中），再选 TCP 离 J1 轴最近。原因：重放 0289b141 时原规则把阵列推到边上，一列唇边超出 14.4 mm。
- 离线重放 0289b141（现场配置 + CENTRE_OPENING，--frozen-scene --plan-cycle-entry）：PLAN_READY，12/12 个吸盘算作吸附，唇边最多超出 4.6 mm，通气孔离箱边最少 12.8 mm（先试的 carton-0 脱离段支撑穿透未通过，与本次改动无关）。
- 3 mm 留边（11-19 不变清单"CAD seals and 3 mm edge band"）的作用：纸箱棱边是圆角/压溃的，最外几毫米不是平面；箱面边界由深度图测出，约 1 px ≈ 1 mm、深度噪声 3 mm；还有标定和定位误差。现在它作用在通气孔圈上。
- 三维查看器（`scene_gpu.py`，`scene_motion.suction_layout`）：箱面边框（蓝）和规划接触位每个吸盘的唇口圈与通气孔（算作吸附绿色，否则橙色）；右上角"吸附情况"平面图（从机械臂一侧看）、判据、算作吸附数、唇边超出量、判据圈最小留边、实时（回放或实测关节）吸盘到测得箱面的距离（负 = 压入）、吸具压力（并提示压力不能证明持箱）。只显示，不进入场景、计划、检查、设备或阀门。Tk 备用视图（`scene_view.py`）未加。
- 测试：`tests/test_seal_centre_opening_20261201.py`（7 项）；相关 75 项通过；截图 view_plan_in_sim 离线检查。实机未运行。

## 2026-12-01 恢复"执行单箱"；携箱段离布局至少 2 cm（不行再 1 cm）；相机修正加竖直分量

用户 2026-12-01："一是单箱执行的按钮还是要恢复，现在只能点击'开始作业'来执行，二是刚刚执行的那一次，吸具没有完全对准箱面，偏向-Z方向，三是加入携箱段箱子离挡板至少2cm，如果轨迹规划不出来，再减少至1cm"。

- 作业窗口恢复"▶ 执行单箱"（一个单箱循环，执行条件不变），放在作业面板"▶ 开始作业"旁边：观测这一行在三维视图旁边放不下全部按钮，原位置会被挤出可见区。轨迹预览在这个窗口仍可选（`preview_optional`，"查看轨迹（可选）"）。单独的单箱入口不变。
- `loaded_payload_layout_clearance={mode: PREFERRED_THEN_MINIMUM, preferred_m: 0.02, minimum_m: 0.01, basis}`（`single_carton/payload_clearance.py`，现场配置）：带载返回/转运段规划出来后，按发送点检查整个携带包络（flange × attachment，包络尺寸）到任务世界里每个 STEP 布局物体（category site_layout_cad，有向长方体，和碰撞检查同一几何）的精确距离（GJK，长方体对长方体）；包络角点每移动 1 mm 检查一次，报告值 = 最小检查距离 − 1 mm（下界）。≥ 2 cm 直接采用；1-2 cm 的第一条先记作备用，继续试后续的带载返回方式（中间点、释放点正上方、通道中线、OMPL、下一个释放位姿）找 ≥ 2 cm 的；都没有才用备用并记 `used_as=MINIMUM_FALLBACK_AFTER_ALL_OPTIONS_FAILED_PREFERRED`；< 1 cm 按带载返回失败处理。只加要求，原有碰撞规则、间隙和审计都不变。脱离段不在此列。
- 吸具偏 -Z（记录 16729295）：规划按测得箱面上下居中（测得箱面 z 0.272-0.445 m，唇口阵列 0.270-0.446 m）；测得底边与下方箱顶（0.271 m）一致，按真实高 177 mm 真实箱面中心只比测得高约 2 mm，所以主要偏差判断为相机外参竖直方向。`camera_extrinsics_field_correction` 增加可选 `vertical_m`（沿 link_1 +Z，正 = 测得的箱子上移，|z| ≤ 0.02 m），数值待用户实测。
- 测试：`tests/test_payload_layout_clearance_20261201.py`（GJK 字面值、随机旋转长方体与暴力采样对比、检查下界与最近物体、策略校验，11 项）；竖直修正 1 项；作业窗口按钮在虚拟显示中检查。实机未运行。

### 2026-12-01 补充：离障按真实箱子尺寸、竖直修正 42 mm、两次中途停止的原因

- 用户决定 "离障检查按真实箱子尺寸 177×134×113 来算"：`loaded_payload_layout_clearance.carton_size_m=[0.177, 0.134, 0.113]`（[面长边, 面短边, 深度]），`payload_clearance.carried_box` 把真实箱子放在包络里：前面与包络前面（测得箱面）重合、面内居中、深度向后；碰撞检查仍用包络。最近 7 次现场计划的带载返回（351f1175、cd9da9ce、420ff275、16729295、bf0ab8b6、0289b141、a4fd78b6）：按包络离侧挡板 072 只有 2.3-4.0 mm（bf0ab8b6/a4fd78b6 为 22-24 mm），按真实尺寸 27.7-55.7 mm，都 ≥ 2 cm。（曾口头报过真实尺寸 10.4 mm，那是把真实箱子往后放的方向错误，已更正。）
- 用户实测 "吸盘阵列中心比箱面中心低 42mm"：`camera_extrinsics_field_correction.vertical_m=+0.042`（测得的点整体上移 42 mm），竖直分量上限放宽到 0.06 m（`FIELD_CORRECTION_VERTICAL_MAX_M`），临时修正，不是标定证据。
- 16:50 的 420ff275（接近段 ROBOT_FAILED:SEND_DEADLINE_MISSED）和 16:54 的 cd9da9ce（接近段 LIVE_ROBOT_STALE_DISCONNECTED_OR_FAULT）发生在实现者在同一台现场 PC 上运行离线重放期间（16:50:17-17:03:57，13 个规划进程 + 10 个审计进程），判断为 CPU 抢占导致 5 ms 发送和反馈超时；现场界面运行时不再在现场 PC 上跑重负载。351f1175 是吸附失败后发释放指令时真空板 USB 再次掉线（与 14:19 相同的硬件现象）。

## 2026-12-01 带载返回：镜像中间点 → 正上方 → 直连 → OMPL，去掉通道中线 / 抬升（用户"按建议改"）

依据：11-30 与 12-01 现场记录中的 27 次带载返回规划（`docs/evidence/20261201_return_retry_chain/field_retry_usage.jsonl`）。
- 直连 Pilz 返回 25 次全部被发送路径审计拒绝：被抓箱子离下方那只箱子 1.49–1.50 mm，要求 1.5 mm（24 次是 `rgbd_resting_support_*`）；每次白花约 0.3–1 s（规划 + 审计）。
- 12-01（镜像中间点排第一）13 次带载返回全部由镜像中间点解出，大臂后倒多为 20°–25°（0°–15° 几乎总被拒，一次 0°、一次 40°）。
- 释放点正上方：11-30 晚排第一时 10 次"通过"，全部是最后的"正上方 20 mm + 镜像中间点"组合，三个单纯正上方选项从未通过。
- 通道中线从未找到通道；抬升 / 外退只在 d4e03cad（修 J3 边界之前）跑过，132 个选项 0 通过、约 41 s；OMPL 同一次，失败。

改动（代码默认，PYTHON 规划流程；现场配置未显式设置这些键）：
- `loaded_return_retry.mode=VIA_THEN_DIRECT_THEN_OMPL`：每个脱离方案先筛镜像中间点，再筛释放点正上方（与原来相同的关节直线筛查、Pilz 链、完整发送路径审计；接近段与筛查同时规划）；没有通过筛查的选项、或规划/审计失败时，走直连 Pilz；再失败走 OMPL（同一终点和预算）；再失败换下一个释放选项（从镜像中间点重新开始），没有则这个方案被拒。规划和审计失败都按同样的顺序前进（`replan_after`）。证据 `planner.loaded_return_retry={order, planner, failures, after}`，`planner` 为 `MIRRORED_VIA_POINTS` / `DIRECT_PILZ` / `OMPL_SAME_GOAL`。
- `loaded_return_centre_via` 代码默认 `DISABLED`；抬升 / 外退选项只在旧模式 `VIA_THEN_OMPL_AFTER_PILZ_SENT_PATH_REJECTED` 下保留；二者和旧模式都仍可在配置里显式打开。
- 释放点正上方（`loaded_return_above_release`）**保留**，在镜像中间点之后、直连之前：同一天另一项决定"释放时 J1 与起点相同"（`release_pose.j1=SAME_AS_START`）把释放位姿绕 J1 转了约 18°，此后离线重放 16729295 / 351f1175 / 8e3bee4a 都没有可用的镜像中间点，只有"正上方 10 cm + 大臂后倒 60°"解出；最初按 11-30/12-01 现场数据提出的"去掉正上方"因此撤回（只关它时这 3 条都是 NO_PLAN）。
- 未改：所有间隙、阈值、筛查与审计规则，镜像中间点的生成和顺序，OMPL 预算 5 s。
- 离线对比（现场目录配置 + 现场记录，`--frozen-scene --plan-cycle-entry --prewarm-workers`，每条各 1 次，`docs/evidence/20261201_return_retry_chain/ab_return_order_prewarmed.json`；旧 = 12-01 现场顺序：直连 → 镜像 → 正上方 → 通道中线 → 抬升 → OMPL）：
  - 镜像中间点直接解出的 3 条：f2482243 9.8 → 8.6 s，bf0ab8b6 11.5 → 10.2 s，a0339bbf 17.9 → 16.4 s（各省约 1.2–1.5 s）。
  - 要靠正上方解出的 2 条：16729295 16.2 → 18.5 s，351f1175 17.6 → 21.7 s（筛查内容相同，新顺序里筛查与接近段审计同时抢 CPU，单次测量）。
  - 8e3bee4a：旧顺序这次 NO_PLAN（前一次 291 s，通道中线 + 抬升空跑 140 个选项），新顺序 144 s 成功；第一个目标没有任何带载返回，6 个释放选项各花约 20–28 s，这是"无解目标放弃太慢"，留待后续。
  - 返回段路径与旧顺序逐条相同（发送时长一致）。
- 测试：`tests/test_loaded_return_via_first_20261201.py`（默认值与校验、镜像中间点后接正上方、五种成功路径的顺序与证据、全部失败、审计失败按步前进再换释放选项、接近段与筛查同时规划，10 项）；`test_single_carton_face_unloading_20261128.py` 中旧模式的测试改为显式旧模式配置。实机未运行。

## 2026-12-01 释放时 J1 与起点相同；连续作业的视觉/规划串联评估

用户决定 2026-12-01："释放时 J1 与起点相同"；问题："连续规划，若不考虑真空（现在真空问题只记录不否决），在视觉和运动规划方面去考虑，能串起来吗？"

- 原因（作业 801436ff / 00eca8ee / 82aeba37 / d7b30228）：第 2 轮在释放位姿观测，J1 71.8°，起点 J1 89.5-90.3°；相机装在 link_1 上，朝向只取决于 J1，箱堆被截在画面左边缘（检测框 x 0-224/640，第 1 轮 46-469），4 个箱子都以 HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD 被拒，作业以 NO_PLANNABLE_TARGET 结束。
- `release_pose.j1=SAME_AS_START`（+ `j1_basis`，现场配置；`release_pose.py`，`planner.release_at_start_j1`）：先按原方法在配置点求释放解，再把整个释放位姿（点与吸具姿态，也就是携带的箱子）绕基座 Z 轴（J1 轴）转 Δ = 起点 J1 − 释放 J1；转后位姿的每个逆解 = 原解 J1 + Δ、J2-J6 不变（用真实 URDF 字面数值验证），分支选项一起转，转后再做 FK 核对。以 cbf75e19（起点 J1 89.5°）为例：Δ = 17.8°，释放点 TCP 从 (-0.040, -0.310, 0.20) 移到 (+0.056, -0.307, 0.20)，仍在皮带上方（皮带 x -0.19-0.80，y -0.418 至 -0.168）。按相机内参和外参投影，起点、原释放位姿、新释放位姿下机械臂都不在相机画面里。
- 串联评估（不含真空）：第 2 轮在新释放位姿观测 = 相机与第 1 轮起点同一位姿，画面相同；作业以释放位姿作为第 2 轮的期望起点（release_q），起点检查与冻结不变；第 2 轮从释放位姿规划到下一箱 —— 这一步还没有离线验证（离线重放在现场 PC 上需要 20 多个进程，下午曾导致两次真机中途停止，本次未运行）。真空无效时箱子没有被搬走，第 2 轮仍看到同一个箱子并再试它；连续 3 轮吸附失败作业结束（GRIP_FAILED_REPEATEDLY）。
- 测试：`tests/test_release_j1_same_as_start_20261201.py`（URDF 字面数值：J1 + Δ 等于 TCP 位姿绕基座 Z 转 Δ；策略校验）。实机未运行。
- 补充（18:40，用户 "现在跑，界面已关"）：现场目录代码离线串联两轮，记录 cbf75e19（--frozen-scene --plan-cycle-entry）。第 1 轮：起点 J1 89.5°，释放 J1 89.55°（Δ 17.76°，释放点 (0.056, -0.307, 0.20)），PLAN_READY 26.8 s，12 个吸盘，带载返回离布局 32.2 mm（侧挡板 072，按真实尺寸，≥ 2 cm）。第 2 轮：起点 = 第 1 轮释放位姿（同一帧图像，相机 J1 相同），PLAN_READY 26.5 s，接近段从释放位姿出发 39.2 s（第 1 轮 28.7 s），其余段与第 1 轮相同，释放位姿不变（每轮稳定）。没有验证的：真实搬走第 1 箱后的第 2 帧（目标换成另一个箱子）。

## 2026-12-01 SEND_DEADLINE_MISSED 根治：执行进程所有线程实时优先级 + 专用 CPU

用户 2026-12-01："执行过程中又报出SEND_DEADLINE_MISSED，这个问题已经出现多次，必须要根治。二是复位回起来，第一次没回到位，第二次才到位"。

- 证据（ee697260）：接近段第 1698/4327 点、第一次复位第 922 点停止；两次都是最后一次发送准时（抖动 < 0.8 ms，全程 p99 0.6-0.7 ms），之后发送线程 8.4 ms / 7.8 ms 没有运行，而同进程的 UDP 接收线程在 +5.2 ms 收到并处理了反馈。发送线程已是 SCHED_FIFO 20（controller.json sender_scheduling obtained SCHED_FIFO），切换间隔 0.5 ms，GC 停顿 0.03 ms。判断：发送线程在等 Python 解释器锁，而持锁的是同进程的普通优先级线程（UDP 接收、记录写入、命令循环、停止通道），它被系统调度去运行其他进程（界面、三维视图、视觉、规划）——优先级反转，0.5 ms 切换间隔管不到被抢占的持锁线程。第一次复位没到位是同一原因（RESET_STOPPED:FAILED:SEND_DEADLINE_MISSED），第二次复位走完。
- 修复（`controlled/service.py`，`controlled/transport.py`；代码默认，可用 `execution.helper_realtime` / `execution.execution_cpus` mode DISABLED 关闭）：
  - 执行进程里每个可能持有解释器锁的线程（命令循环、记录写入、UDP 接收、停止通道）设 SCHED_FIFO 10（低于发送线程 20），普通进程无法抢占持锁线程；结果记在 controller.json `thread_scheduling`。
  - CPU 预留：16 核时最后 2 个核（14、15）留给执行进程（`pin_execution_process`，worker 启动第一步）；界面进程启动时让出这两个核（`leave_execution_cpus`，两个入口 main 里），之后它创建的线程和子进程（规划、视觉、三维）都继承；记在 `execution_cpus`。不改系统配置（rtprio 20 已有）。
  - 阈值不变（2 ms 抖动、9 ms 最大间隔）。
- 验证：`tests/test_execution_scheduling_20261201.py`（4 项）及执行相关 57 项通过。`tools/sender_stall_bench.py` 模拟执行进程的四个线程并加满 CPU 负载，对比修复前后超过 2 ms 的迟发次数和最大发送间隔 —— 要在界面关闭时运行（会占满 CPU），尚未运行。实机未运行。

### 2026-12-01 补充：压力对比结果，CPU 预留默认关闭

`tools/sender_stall_bench.py`（无设备；模拟执行进程四个线程，24 个普通优先级满负载进程，另每 3 秒 `nvidia-smi -L` 唤醒独显）：

| 模式 | 时长 | 迟发 > 2 ms | 间隔 > 9 ms | 最大迟发 |
|---|---|---|---|---|
| 修复前（只有发送线程 FIFO） | 60 s | 30 | 9 | 13.6 ms |
| 所有线程 FIFO（发送 20，其余 10） | 60 s | 0 | 0 | 1.4 ms |
| 所有线程 FIFO（无独显唤醒） | 30 s | 0 | 0 | 0.58 ms |
| 只预留 CPU 14-15 | 30 s | 3 | 0 | 2.9 ms |
| FIFO + 预留 CPU | 60 s / 30 s | 205 / 0 | 2 / 0 | 863 ms / 0.71 ms |

- 预留 CPU 那一次 863 ms 停顿：线程被限定在 2 个核，内核在这些核上做不可抢占的工作时（内核为 PREEMPT_VOLUNTARY；本次开机 `pm_runtime_work hogged CPU for >10000us` 已 64 次，上次开机 512 次），实时调度无法把等待中的发送线程挪到别的核。所以 `execution_cpus` 改为默认关闭（mode RESERVED 才生效），`leave_execution_cpus` / `pin_execution_process` 默认什么也不做。
- 现场采用：所有线程 FIFO（代码默认）。每次执行的 controller.json 记 `thread_scheduling`（各线程实际调度类）和 `execution_cpus`。
- 系统层面（需用户 sudo，未做）：独显 `0000:01:00.0` 与声卡 `0000:00:1f.3` 的运行时省电（power/control=auto）会在唤醒时产生长时间内核工作；内核启动参数 `preempt=full` 可让实时线程抢占大部分内核代码。两项都是进一步加固，不是本次修复的前提。
- 现场目录曾在 19:48 同步过"FIFO + 预留 CPU"版本，压力对比发现 863 ms 停顿后已恢复为修复前版本，界面在此期间未启动。
- 20:15 用户做了系统加固并重启：内核启动参数 `preempt=full`（已生效），udev 规则 `/etc/udev/rules.d/80-eco65-no-runtime-pm.rules` 与 `/etc/modprobe.d/eco65-audio-no-powersave.conf`（PCIe 桥 00:01.0 常开生效；独显 01:00.0 与声卡 1f.3 的驱动在初始化后又设回 auto）。重启后同一压力对比（60 s，24 个满负载进程，每 3 秒唤醒独显）：修复前 迟发 > 2 ms 7 次、间隔 > 9 ms 2 次、最大 10.9 ms；所有线程 FIFO 0 / 0，最大 0.57 ms（preempt=full 之前 1.4 ms）。本次开机 `hogged` 记录 0 次。

## 2026-12-01 中间点姿态：接近不仰头，带载返回箱子朝下

用户 2026-12-01："一是接近前，先仰头是为什么，不仰头行不行，二是携箱转运时大臂向后倒得太多，这是为什么，不倒这么多行不行"，决定"两项都改"。

- 原因：中间点由 `approach_vias` 生成（起点的 J2/J3，终点的 J1 和手腕，再按 5° 一档把大臂往后倒）。3709759c 从吸具朝下的释放位姿出发，中间点 [12, 29.2, -111.3, 114.6, 75.6, -89.6]° 让吸具朝上 26°（轴 z 分量 +0.44），TCP 抬到 0.61 m 再降回 0.40 m —— "仰头"。带载返回：直接返回被离挡板 2 cm 检查否掉（真实箱子扫过侧挡板 072，0 mm），中间点保持箱子水平朝外（11-28 "中间点同步补偿 J4"），只能把大臂倒到能绕过挡板为止：c2d4e64c J2 86.6°、J3 -157.8°，3709759c J2 92°。
- `approach_via_attitude`（代码默认 KEEP_TARGET_ATTITUDE，START_ARM 为旧做法）：接近中间点按终点补偿 J4（J2+J3+J4 = 终点的），中间点处吸具已是对准箱面的姿态；第二段 J2/J3/J4 线性插值时 J2+J3+J4 不变，姿态保持。
- `loaded_return_via_attitude`（代码默认 RELEASE_ATTITUDE，KEEP_DETACH_ATTITUDE 为旧做法）：带载返回的镜像中间点、释放点正上方中间点、通道中线后的中间点、抬升后的中间点，手腕取释放位姿并按释放位姿补偿 J4（`return_via_wrist`），中间点处吸具朝下、箱子挂在下面（吸具朝下绕 Z 转动仍朝下），转 J1 时离 J1 轴的半径更小。释放点本身就是这个姿态，持力检查已覆盖。
- 测试：`tests/test_via_attitude_20261201.py`（真实 URDF + 现场关节角：新接近中间点吸具轴与预接触相同、z≈0；返回中间点各档吸具朝下、J1 仍在脱离终点、半径小于旧做法；开关与校验）。现场重放（c2d4e64c、3709759c）待界面关闭后运行：`~/eco65-field/pending/apply-attitude-20261201.sh`。实机未运行。
- 现场代码离线重放（21:2x，界面关闭，`~/eco65-field/pending/apply-attitude-20261201.log`）：

| 记录 | 段 | 改前 | 改后 |
|---|---|---|---|
| c2d4e64c（从起点） | 带载返回 J2 最大 / J3 最小 | 86.6° / -157.8° | 44.2° / -126.3° |
| | 带载返回离布局（真实箱子） | 31.6 mm | 89.2 mm |
| | 带载返回时长 | 41.7 s | 44.5 s |
| 3709759c（从释放位姿） | 接近吸具轴 z 最大（+ = 朝上） | +0.52 | -0.02（不再仰头） |
| | 接近 TCP 最高 / 时长 | 0.631 m / 39.5 s | 0.528 m / 32.2 s |
| | 带载返回 J2 最大 / J3 最小 | 92.0° / -152.4° | 44.2° / -126.3° |
| | 带载返回离布局 / 时长 | 42.9 mm / 46.6 s | 89.4 mm / 45.1 s |

  两条都 PLAN_READY；接触、脱离段不变。补丁已打到现场目录（planner.py / config.py，备份 *.bak-20261201-before-attitude）；`check_payload_layout_clearance` 调用改为对测试替身兼容（现场 face_unloading 测试此前因此失败一项）。

## 2026-12-01 过中间点不停（via_blend）

用户 2026-12-01："接近段和携箱返回段都分成了两段，不连贯"。经中间点的接近/带载返回原来是两（三）段 Pilz PTP 在中间点"停住再接上"（rule TWO_PILZ_PTP_JOINED_AT_REST），手臂在中间点减速到零。

- `via_blend={mode: BLEND_THROUGH_VIAS, fractions}`（代码默认，`single_carton/via_blend.py`，`planner.blend_via_path`）：两段 PTP 照常规划后，把关节空间折线 起点→中间点→终点 的每个拐角换成二次 Bezier 圆角（从中间点前 f×较短一段处开始、到其后同样距离结束，切线连续，在拐角内侧），整条路径（0.5° 一个样本）先用和关节直线筛查相同的原生 validate 一次检查；按 f = 0.4、0.2、0.1 依次尝试，通过就按关节空间弧长做时间最优参数化（关节速度/加速度 ≤ 执行限值 × joint_limit_fraction 0.95，首尾静止，过中间点不停），rule VIAS_BLENDED_SCREENED_PATH_TOPP；都不通过保持原来的停顿方式（JOINED_AT_REST_NO_BLEND_PASSED）。之后照常 prepare() 和完整发送路径审计。fractions 0.4/0.2/0.1 为实现者取值，待用户审核。
- 测试：`tests/test_via_blend_20261201.py`（圆角在拐角内侧、端点精确、限值内、中间点附近不停、检查失败时退回停顿、开关校验）。现场重放：`~/eco65-field/pending/apply-blend-20261201.sh`（界面关闭后运行）。

## 2026-12-02 观测位与释放位分开、释放区域、直连接近和直连带载转运

用户 2026-12-02 先否定了"圆角过渡""两段式接近/带载返回"和"镜像中间点 → 正上方 → 直连 → OMPL"，要求找到直连失败的根因、"脱垛后直接到释放点"，允许挪机械臂和箱堆。根因（`docs/evidence/20261202_direct_segments_root_cause/README.md`）：起点 = 释放位（12-01"释放时 J1 与起点相同"），吸具朝下的释放位离左挡板 part_072 只有 19 cm，直连接近和直连带载返回都扫到它；挪机械臂、挪箱堆都解决不了。随后用户决定：一是观测位和释放位分开，释放后"J1 绕逆时针再转一点"回观测位；二是释放点沿皮带前移；三是"同意脱垛直线多拉出 6–10 cm"；四是关掉圆角过渡；五是"释放位置可以不固定，在当前区域内就行"，并问这样能否提升规划效率。

实现（PYTHON 规划流程）：

- `cycle_structure={mode: OBSERVATION_RELEASE_SEPARATE, basis}`（现场配置，不是代码默认值）：观测起点 S（相机看箱堆）→ 接近 → 接触 → 脱垛 → **带载一段直连 PTP 到释放位 R** → 释放 → 空载回 S（用户随后决定"去掉退离6cm"：`cycle_structure.withdraw: NONE`，五段；不设时仍是先沿吸附面法向直线退离 6 cm 再回 S 的六段）。执行、界面、三维回放沿用 11-22 START_RELEASE_SEPARATE 的实现；区别是 R 不再由 S 的 J1 偏移得到，而是 `release_pose` 的吸具朝下位姿；`transfer_j1`/`return_j1` 可不填（不检查 J1 方向，直连 PTP 本身单调）。此模式下 12-01 的"释放时 J1 与起点相同"不再适用（配置校验会拒绝 `j1: SAME_AS_START`）。
- `release_pose.position_region={x_m, y_m, step_m, basis}`（只在上述模式下可用）：区域网格点，配置点 `position_xy_m` 排第一，其余按离它的距离排序（`release_pose.region_points`）。每个候选在脱垛终点确定后依次筛点（`planner.region_transfer`）：释放位逆解（离脱垛终点关节行程最少的解）→ 带载终点碰撞 → 脱垛终点到 R 的关节直线（原生筛查、越肩门、携箱离布局）→ 退离终点逆解与回 S 的关节直线（已释放箱按原位保留为障碍）。第一个全过的点：转运用一段 Pilz PTP 规划，再规划退离和回 S；规划被拒换下一个点；发送路径审计被拒（`replan_after`）也换下一个点。没有中间点、没有 OMPL。只达到 1 cm 离布局的点先作备用，全部点都没有 2 cm 时才用它。证据 `release-region-<脱垛档>.json`。
- 代码默认值：`via_blend` 不配置就关闭；`approach_via_point` 改为 DISABLED（接近直连被挡时照旧换下一个逆解分支、再到 OMPL 回退）；`detach_outward_clearance_m` 代码默认 [0.06, 0.10]：先拉出"最大尺寸 + 6 cm"，这条链失败再试 10 cm（两条都是直线；不用代码默认值的配置和 NATIVE 流程仍是 1 cm）。四段式循环的带载返回重试链没有改。
- 执行端：`Cycle.ready` 对此模式核对计划里的 `release_pose`（q_release 一致、FK 检查通过、转运终点 = q_release、六段首尾相接、回到 q_start）。连续作业的下一轮起点：分离循环结束在 q_start，修正了原来误用 q_release 的问题（会以 START_MOVED 结束作业）。流水线审计（pipelined_audits）通过后也应用候选自己的释放位（原来只在顺序审计里应用）。
- 携箱离布局检查改用姿态模块的批量正运动学（与坐标模型逐点正解数值相同，测试覆盖），每次不再逐个发送状态算 Python 正解。
- 重放工具 `tools/replay_single_carton_record.py --start-arm-deg J2 J3 J4 J5 J6`：保持记录的 J1（相机视角不变）换手臂姿态，作为观测起点离线重放。
- 现场配置变体（主目录，未同步到现场目录）：`outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json`：释放点 (-0.10, -0.30) m、高度 0.20 m 不变，区域 x -0.16…-0.04、y -0.32…-0.28、2 cm 网格 21 点（实现者取值，待现场确认落箱）；`observation_start` [92.4, 60, -110, 30, 90, -87.3]°（界面"移到观测起点"的目标）。其余同 simSR 配置。
- 区域筛点：每个候选的第一个待筛点（通常是配置点）单独筛；不过时，其余点按本车道的规划进程数（3）一批并行筛，按区域顺序取第一个通过的，结果和逐点筛一致。流水线审计下，筛点前、规划转运前、规划回观测位前各看一眼本脱垛档的发送审计：已判不通过就立即放弃这一档（`DetachAuditRejected`，和最终审计不通过后的处理相同），不再为注定不能用的脱垛选释放点。
- 离线重放（`docs/evidence/20261202_observation_release_separate/`）：12-01 起点 J1 89–94° 的 22 条真机记录，冻结场景、生产入口 `plan_cycle`（含 `Cycle.ready`）、常驻进程预热；起点 = 记录的 J1 + 观测起点 J2–J6。

| | 现场实际（12-01，四段式） | 新模式 · 固定释放点 | 新模式 · 释放区域 |
|---|---|---|---|
| 出计划 | 19/22 | 20/22 | **22/22** |
| 规划耗时中位 / 最长 | 14.8 s / 58.1 s | 10.7 s / 16.4 s | **9.6 s / 18.8 s** |
| 接近、带载段 | 晚间记录两段（经中间点） | 各一段直连 PTP | 各一段直连 PTP |
| 运动时长中位 | 70.8 s（不含回观测位） | 89.8 s | 88.8 s |

  - 区域的作用：固定点不能出计划的 2 条（0289b141、f3af28e1）有了计划；另有 5 条固定点规划不出先搜的那个箱，只能换后面的箱，区域让先搜的箱直接成功，规划也更快（3ce03836 15.8 → 9.4 s、8e3bee4a 15.7 → 9.3 s、c3752a7c 13.1 → 9.4 s、ca7aee32 16.3 → 13.9 s；a4fd78b6 持平）。配置点就能用的 13 条，两种设置耗时相同（只筛 1 个点）。代价：某一档脱垛在脱垛终点附近就撞相邻箱、与释放点无关时，区域要把 21 个点筛完才放弃这一档（21610fb9、f2482243 多约 3 s）。
  - 运动：12-01 晚间三条记录现场 94–103 s → 81–83 s。下午的四段式记录 67–72 s 不含回到相机能看见箱堆的位置（下一轮在 J1 71.8° 处观测时看不全箱堆，才有了 12-01"释放时 J1 与起点相同"）；新模式每圈多出退离 4.4 s 和回观测位约 11.7 s。带载转运 25–31 s 主要是 J4 转约 121°（吸具朝下释放），直线段（接触、脱垛、退离）由 0.10 rad/s 关节限值决定，未改。
  - 脱垛先 6 cm 后 10 cm 与先 10 cm 后 6 cm 相比：都能出计划，每圈运动少 1–4 s，所以代码默认取先 6 cm。
- 测试：新增 `tests/test_observation_release_separate_20261202.py`（模式与区域校验、区域点顺序、两档脱垛、区域选点与备用、并行筛点与逐点一致、脱垛审计已失败即放弃、审计被拒换下一个点、`Cycle.ready`、连续作业下一轮起点、批量正解与坐标模型一致）；更新因默认值改变的旧断言（接近中间点、圆角过渡、脱垛余量）。原生代码未改，未跑 `m710_clearance_test` 和原生组件检查。
- **去掉退离 6 cm**（用户 2026-12-02 "去掉退离6cm"，`withdraw: NONE` + `withdraw_basis`）：释放压力规则需要两次新鲜心跳、跨度 ≥1 s，箱子在手臂动之前已经离开吸盘落下，所以空载回 S 直接从释放位开始。回程场景里已释放的箱子按"从释放位竖直下落，停在脚下最高的场景表面上"放置（`cycle_structure.landing_pose`，证据 `released_carton_in_return_world`；原生规划器要求目标箱留在场景里，不能直接删掉）。这是用户决定的现场前提，不是传感器证据。区域筛点相应改为检查释放位到 S 的关节直线。22 条记录（`results-final-no-withdraw.txt`）：全部出计划，规划中位 8.5 s、最长 17.9 s；五段，一圈运动中位 88.8 → 81.6 s，回 S 8.6–9.8 s。
  - **落箱提醒**：ffbc8032 在 (-0.10, -0.30) 释放时，碰撞包络的投影 x -0.206…0.011、y -0.421…-0.184，几乎占满纵带宽度（侧框 y -0.418…-0.168），一个角落在机架立柱 part_285（x -0.147…-0.087、y -0.196…-0.136，顶面 z -0.108，比箱底低约 15 cm）上方；落点计算的支撑面就是这根立柱。22 条记录里 18 条的落点支撑是这根立柱，其余 4 条是工作空间底面（-0.15 m，比该处皮带面 -0.24 m 还高，偏保守），落差 0.11–0.15 m（按包络）。真实箱子比包络小，但现场要看箱子会不会磕到立柱或皮带侧框；若磕到，可把区域 y 往 -Y 挪 1–2 cm（另一侧是皮带侧框 y -0.418）。
- **手动起点不准也能用**（用户 2026-12-02 "启动时的姿态以及J1的角度，都是我手动的，无法做到那么精准，算法要有适应性才行"，"不止是J1,J2–J6我也搞不到那么准"；`cycle_structure.return_to: OBSERVATION_START_KEEP_J1` + `return_to_basis`）：每一轮的空载返回终点不再是本轮冻结的 q_start，而是 `observation_start` 的 J2–J6 加本轮自己的 J1（相机视角保持操作员摆的方向）。手动起点只影响第一轮的接近：从手动姿态直连能过就直连；被挡时（`OBSERVATION_START_VIA`）接近段经过这个观测姿态再到预接触位（两段 Pilz PTP 在观测姿态处接起来，完整审计）。第二轮起点就是观测姿态。计划里记 `q_return` 和 `observation_return`；`Cycle.ready` 重新推导并核对，回到位按 `q_return` 判断；连续作业下一轮起点期待值改为上一轮计划的终点（`Cycle.end_q`）。
  - 离线重放 8 条记录、各用记录里操作员 12-01 实际手动摆的起点（8 个不同姿态，J1 89.5–94.0°，J2 24–44.5°，J4 −7.8–94.1°）：全部出计划，规划中位 8.8 s、最长 19.5 s；6 条直连接近，2 条（cbf75e19、ffbc8032，后者是旧的吸具朝下起点）经观测姿态接近，接近段 28–33 s；回观测姿态 8.6–9.8 s（`results-manual-starts.txt`）。
- 未做：现场目录未同步，现场界面未运行新代码；落箱点前移后的实际落差和箱子落稳情况、观测起点下相机实际画面、`observation_start` 的"移到观测起点"运动都未在现场验证。物理验收 **NOT_RUN**。

## 2026-12-02 脱垛与带载转运合成一段（用户"合成一段"）

用户在 2dceba8 两次真机循环后说"持箱转运还是分了两段"。诊断（`docs/evidence/20261202_detach_transfer_one_segment/README.md`）：转运本身是一段匀速 PTP，看到的"两段"是脱垛直线段结束后的停顿（减速、停稳判定 0.4 s、约 0.7 s 后提交下一段、再加速，约 1.5–2 s）；另外五段全部按 ×1.25 发送（五次插值在加速度切换处超限）。用户选择"合成一段"。

- `cycle_structure.loaded_motion: DETACH_TRANSFER_ONE_SEGMENT` + `loaded_motion_basis`（只用于 OBSERVATION_RELEASE_SEPARATE，现场配置；不设 = SEPARATE_SEGMENTS，原来的分段）：阶段变为 接近 / 接触 / `detach_transfer` / （退离）/ 空载返回，执行状态 `DETACH_TRANSFER_LOADED`。
- 规划（`planner.plan_detach_transfer`，`loaded_merge.py`）：本档脱垛 LIN 照常规划和单独审计（不执行，仍决定这一档）；释放区域筛出释放点后，不再规划单独的转运 PTP，而是把脱垛直线在终点前 2 cm（不行 1 cm、0.5 cm；实现者取值，待确认）平滑转入"脱垛终点 → 释放位"的关节直线，转弯先按转运规则原生筛查；整段一次时间最优参数化（关节限值 0.95，直线部分加 Pilz 笛卡尔限值），降低加速度分数直到插值后不超限，按 ×1.0 发送。都不过时同一段里在脱垛终点停一下再走。发送路径审计分两部分：转弯前按脱垛规则，转弯起按转运规则；前者不过放弃这一档脱垛，后者不过换下一个释放点。
- 其余检查不变：越肩/姿态、携箱离布局（从转弯起）、J1 方向（配置了才查）、保持能力（用执行的这一段）、`Cycle.ready` 核对终点 = q_release、带载压力保持与停止语义。
- 审计分块：一段可以按多个部分、各自的上下文分块（`audit_parts`）；块数可能比进程数多一个，`run_chunks` 让每个进程依次执行自己的块；排队审计、流水线审计按实际块数计。发送准备抽成 `send_preparers` / `prepare_send`（`plan_segment` 行为不变）。
- 现场配置变体（主目录）`single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json` 已加 `loaded_motion`。
- 离线重放（真实规划进程，现场界面关闭后；`docs/evidence/20261202_detach_transfer_one_segment/results-merged-vs-separate.txt`）：25 条记录（12-01 的 22 条 + 12-02 的 3 条），合成一段 25/25 出计划，全部用 2 cm 转弯；规划耗时中位 10.2 s 与分段相同；带载段中位 44.1 → 35.7 s（逐条省 7.6–10.2 s，另外省掉现场两段之间 1.5–2 s 的停顿），整圈运动中位 80.7 → 72.4 s；25 条选的箱、脱垛档、释放点与分段完全相同。主要的省时来自这一段按 ×1.0 发送（其余各段仍是 ×1.25）。
- 测试：`tests/test_detach_transfer_one_segment_20261202.py` 14 项。引用单箱/连续作业的全部测试文件：非界面 1562 通过，69 失败 + 15 错误全部在历史 FANUC/M710/仿真文件（test_eco65_native、test_eco65_evaluation、test_m710_*、test_poc_*、test_layout_single_carton 等），在干净的 2dceba8 上同样失败；仅 `test_review_lifecycle.py` 两个截止时间用例在满负载下失败，空闲重跑 19 项全过。界面测试 8 个文件逐个在 xvfb 下 39 项通过。
- 现场目录 `/home/jd/eco65-field/20261202-2dceba8-wip`（2dceba8 + 本次未提交改动，`start-field.sh`）：配置 = 20261202-2dceba8 的同名配置 + `loaded_motion`（外参指向本目录的同一份标定文件）；配置检查、`--ui-smoke` 通过，用它重放 98dc1d9d 6.7 s 出计划（接近 18.0 / 接触 4.7 / 脱垛并转运 34.1（×1.0）/ 回观测姿态 9.3 s）。
- 未做：原生检查（原生代码未改）、真机。物理验收 **NOT_RUN**。

## 2026-12-03 软件间隙压缩（批量抓放任务，阶段一）

用户 2026-12-03 决定 L/M/N/P/Q/R、B1–B8（AGENTS.md 顶部一节）。已完成并提交、全部为显式开关（缺省不变）：

- `continuous_job.receiver_clearing.wait_position: BEFORE_TRANSFER`：清空等待移到下一箱带箱进入释放区那一段之前（`WAIT_RECEIVER_CLEAR`，静止持箱、压力监视照常）；接近/接触/脱垛按上一箱落点包络作障碍规划。合成一段时门在吸附确认之后（实施者读法，待确认）。
- `standing_observation.after_cycle: RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE`：COMPLETE 即取帧，停稳用释放确认后的样本（阈值不变）。
- 作业线程改为条件变量等待；`live_inference_during_cycle: PAUSED`；`detector.reuse_encoded_frame`；`record_only_audits: AFTER_PLAN_READY_ASYNC`。
- 工具：`tools/software_gap_fake_job.py`（假 IO 连续作业，真实调度代码）、`tools/software_gap_report.py`（G_batch/G_box 报告）。

测量（`docs/evidence/20261203_software_gap/`）：0d 假 IO 调度开销从 3.42 s 降到 0.01–0.03 s；0e 落箱位在观测位相机画面中完全不可见（29/29）；0a 进行中（阶段中位 11.5 s，其中只记录审计 2.8 s、释放区域筛点 4.0 s）；0c 因 GPU 服务器 SSH 拒绝连接未能测（ICMP 往返约 46 ms）。

未做：0a 终值、0b、0c、0f、0g，4c–4f，5b–5f，批量抓放 6a–6h；未跑原生检查（原生未改）；开关未打开在现场变体；物理验收 NOT_RUN。

## 2026-12-03 软件间隙压缩（阶段二：批量抓放）

在阶段一之后又完成并提交（全部为显式开关，缺省不变；详见 `docs/evidence/20261203_software_gap/README.md`）：

- 隔离规划上下文（`plan_cycle_isolated`/`PrePlan`），执行中预规划不碰当前计划的许可、证据写入器和场景。
- `continuous_job.target_order: TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT`（先中间→左→右，左 = 面向箱堆左手）、`continuous_job.batch: SINGLE_VIEW_BATCH`（一帧成批、边执行边规划、箱间本地深度复核、帧 300 s / 计划 120 s、起点偏差只重规划接近段）。
- `fast_planning`（快速档 2.0 s/目标、不启 OMPL、整帧无解走完整链；批内只用快速档）、`rejected_contact_evidence: AFTER_PLAN_READY_FILE`。
- 视角表格式、加载与左右核对（`single_carton/view_table.py`）及离线验证工具 `tools/validate_view_table.py`；视角表未到，换视角未打开。
- 工具：`tools/batch_feasibility.py`（0f）。0g：规划负载下发送迟发 0 次。
- 开关全开的现场变体：`outputs/workbench/single_carton.field_obsR_software_gap_20261203.json`（本地，未用于现场）。

测量：第一次 0a 因在改动中的主目录上运行而作废，已改在固定工作树 `/home/jd/eco65-measure/20261203-381e8c2` 上重跑；0b、0f、开关全开的对照排在其后自动运行。0c 等 GPU 服务器开机。物理验收 NOT_RUN。

## 2026-12-04 软件间隙压缩（阶段三）

详见 `docs/evidence/20261203_software_gap/README.md`。

- GPU 服务器换了入口（同一实例，密钥登录，未用密码；主机信息只在本地被忽略的文件里）。0c 实测：检测加分割每帧中位 0.64 s，其中 GPU 推理 0.49 s；ICMP 往返 28 ms。4c `detector.single_round_trip`（缺省关）：25 帧逐位相同，每帧省 0.031 s。4d：现链路满足要求，链路不是瓶颈。
- 0a 基线（381e8c2）中位 9.59 s，p95 17.2 s。开关全开（含快速档）12.28 s：5a 把只记录审计移出了关键路径，但快速档 2.0 s 时间盒在 0f 里 49/49 个目标都没搜完，反而更慢。0b：现行布局下 5/25 条记录的首选目标都在脱垛审计被另一上层箱的支撑体拒绝，每次白花中位 4.5 s。
- 用户 12-04"可以，按建议裁"：批量预测场景里被取走箱子的支撑体横向裁到它的包络（已记入 AGENTS.md）；16729295 上两箱包络仍重叠 7 mm，第 2 箱仍被拒，后续规则待用户决定。
- 新开关（缺省关）：`detach_end_precheck`（5f，脱垛终点在选释放点前按同一审计规则先判）、`job_cache`（5d，作业内对字节相同的纯函数请求复用回复，`ECO65_VERIFY_JOB_CACHE=1` 逐次重算核对，不一致时整个任务报错）。修正：快速档时间盒到期后放回空闲进程（`80f135f`）；缓存核对不再比较进程记账字段（`750a01c`）。
- 假 IO（真实调度代码，每帧 2 箱）：按第 1 节目标软件耗时，G_batch 3.41 s、G_box 0.006 s、平均每箱 1.15 s；按现在的软件耗时，G_batch 12.0 s。帧 300 s 上限在实际运动时长下按设计结束批次。
- 待用户决定：快速档时间盒；5c 多目标并行；5e 第 3 步（C++ 进程内候选循环）；支撑体重叠 7 mm 的处理；以及原有的清空门位置、观测模式、面朝方向。
- 运行中：0f（裁剪/5f/5d）、批量关闭的 0a 等价核对、4f 场景构建耗时、只开 5f 的对照、原生检查、去掉快速档的 12-04 变体、缓存核对重跑。物理验收 NOT_RUN。

## 2026-12-04 软件间隙压缩（阶段四：测量结果）

详见 `docs/evidence/20261203_software_gap/README.md`（"12-04 对照第 1 节目标"一节）。代码没有新改动，只有测量和证据。

- 批量关闭等价：固定工作树 2f0f63f 用 12-02 现场配置重放 25 条，目标、候选、每段发送点表与碰撞路径、审计结论 **25/25 与基线逐位相同**（`scripts/compare_equiv.py`）。模型指纹不同只是因为工作树路径（`robot_description` 的网格路径）。
- 12-04 变体不含快速档（5a、4e、5f、5d、4c 等）：入口→PLAN_READY 中位 **7.69 s**（基线 9.59 s），25/25 轨迹与审计结论与基线相同。含快速档 11.79 s。
- 0f（裁剪 + 5f + 5d）：成批 2 箱 **12/25**（裁剪前 5/25）；剩下 7 帧第 2 箱都因被取走箱子的支撑体与下一箱包络仍重叠而被拒。5d 命中 3/259，核对 3/3 相同。5f 在 0b 的 5 条记录上每条平均省 1.0–2.3 s（这一遍只跑 5 条，跨轮继承输入不全，仅作参考）。
- 4f：掩码之后约 3.4 s（箱体恢复 1.9 + 场景 1.5 s）。任务书要的"关节逐位相同"自滤波缓存在现场不会命中（50 次现场观测两两不同），每帧自滤波本身只有约 0.29 s，未实现，待用户决定。
- 原生检查：`m710_clearance_test optimized/reference`、`tools/check_eco65_single_carton_native.py` 在 dev14 安装上通过（队列里第一次没加载 ROS 环境，已改脚本重跑）。
- 对照第 1 节：调度、取帧、执行衔接已达到（假 IO）；检测 0.61 s（目标 0.5 s）；箱体 + 场景约 3.4 s（目标 0.5 s）；首箱规划 7.7 s（目标 2.4 s）。批首合计约 11.7 s，箱间约 0.03 s；按 12/25 成批平均约 7.9 s/箱。
- 待用户决定：支撑体重叠的处理（共用下层箱规则）、快速档、5c、5e 第 3 步、4f、箱体恢复与场景提速是否列入本任务。物理验收 NOT_RUN。

## 2026-12-05 软件间隙压缩（阶段五：共用下层箱、5c、5e 内核）

证据：`docs/evidence/20261203_software_gap/README.md` 的"12-05 新增"一节，测量 `measurements/0a_20261205_kernels_multi.json`。

- 批量预测场景里被取走的箱子按原有共用下层箱规则处理（用户 12-05，`d427299`）：0f 成批 2 箱 18/25（前一轮 12/25），剩下 1 帧是外拉脱垛 1 cm 世界 Z 补抬碰到倾斜贴邻面（待用户决定，README 第 12 项）。
- 5c `multi_target_planning`（缺省关）：修正 `043688e` 后 25/25 与串行计划相同，但首目标成功时中位慢约 2 s（抢核），首目标失败时也没有变快；实施者建议不开。同一原生逆解请求在 CPU 抢占下可能给出不同解（容差内），负载不同时的逐位相同目前没有保证。
- 5e 第 3 步按内核搬进 C++（`libm710_kernels.so`，每个内核一个开关，缺省 PYTHON；`ECO65_VERIFY_NATIVE_KERNELS=1` 逐次核对）：带载布局间隙（0a 25/25 相同，中位 7.69 → 7.08 s）、TOPP 核心（与 Python 逐位相同）、朝向检查（到舍入）。加已有 C++ prepare 中位 6.64 s。三个内核全开（`e7a7e38`）：与 payload + prepare 变体 25/25 相同，逐次核对 0 处不一致，中位 6.62 s（波动以内，后两个内核调用次数少）。
- `e7a7e38` 上原生检查通过，定向 pytest 1342 + 32（界面文件各自单独进程）全过，测量 `measurements/0a_20261205_kernels3.json`。
- 未运行 / 未验证：进程内候选循环未做；新开关都只在带日期的变体里，现场配置未改；真机未运行，物理验收 NOT_RUN。

## 2026-12-05 软件间隙第二轮（用户决定 D1–D7）

任务书 `docs/evidence/20261205_round2/task_eco65_software_gap_round2_20261205.md`，证据 `docs/evidence/20261205_round2/`（索引见其 README）。
决定已写入 AGENTS.md 顶部一节。提交 37e2e68 起（本地，未推送）。

- 第一批（已提交，每项单独提交带测试）：2.1 箱间复核"已取走空间"改为名义箱体内缩 10 mm 且不在剩余箱包络内（合成取走 18 帧误报 18 → 0，
  邻箱移动/掉落一箱 162 例报出 160，漏报两例在说明里）；2.2 过期重规划后对新计划重做复核；2.3 落点包络未知时预规划等释放 + 清空时间，
  否则 `DROP_ENVELOPE_UNKNOWN`；2.4 只记录审计可放独立 nice+10 进程（`record_only_audits.worker`），并修正预规划进程池归还窗口里冷启动
  新进程池（`preplan_pool_handback`）；2.5 四处小问题；2.6 原生库启动时检查、计划记录 `native_libraries`；2.7 外拉补抬沿近竖直箱棱
  （`detach_outward_rise`，不倾斜时逐位相同）；2.8 面朝 −X、偏差角只记录，STEP 挡板通道 [−0.210, 0.497] m；2.9；2.10 新变体
  `outputs/workbench/single_carton.field_obsR_software_gap_20261206.json`（需要 `M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev14`，
  配置校验无错误，与 12-02 现场配置逐键差异表在 `2_10_variant/README.md`）。
- 第二批（已提交）：3.1 `cycle.ready` 0.58 s 的原因是任务副本的 Authority 没有签发 memo，已修（结果不变）；摘要优化实现 25 份逐位相同、
  快 28%；PLAN_READY 前每条记录 202 个文件、29.6 MB，计划记录写 0.44 s（规则不改，收窄作为问题列出）。3.2 箱体恢复按检测并行
  （`box_recovery_processes`，缺省串行）。3.3 两个尾部是同一件事：拉出不够远的脱垛档在释放网格上逐点试到带载直线；`LINE_FIRST`
  结果不变、更早拒绝。3.4 原生逆解没有会改变解的墙钟预算（KDL 单次尝试），确定性模式只供测试。3.5 暖启动只做测量开关。
- 第三批：第 0 步清单与设计已交（`4_0_design/README.md`，预计 6.62 → 约 2.9–3.3 s，到 2.4 s 差约 0.5–0.9 s）；第 1 步未开始编码。
- 测量队列（现场 UI 关闭后自动开始，UI 再打开会自动停）：`outputs/software-gap-20261203/q20261205r2-ec84e1d`（原生检查已通过、
  2.4、0f 补抬对比、0a 结果不变开关等价、变体 0f/0a、报告、pytest）和 `q20261205r2b-<最新提交>`（3.2 逐位核对、2.4 归还等待、
  3.5、3.4 两遍、原生检查、pytest）。目标表等结果出来后更新。真机未运行，物理验收 NOT_RUN。

## 2026-12-05 软件间隙第二轮（测量结果与两处调度修正）

证据：`docs/evidence/20261205_round2/README.md`（目标表、各项目录、`measurements/`）。队列 q20261205r2（ec84e1d）、
q20261205r2b（28e56ca）、q20261205r2c（cd4211c）。

- 结果不变开关（3.1 摘要、3.3 LINE_FIRST、2.4 独立进程）：0a 25/25 与 kernels3 相同，首箱中位 6.62 → 5.65 s。
- 新变体 20261206：0a 首箱 5.53 / 9.49 / 6.16 s（中位 / p95 / 平均），25/25 PLAN_READY；0f 成批 2 箱 22/25（d427299 18/25），
  首箱中位 5.48 s、第 2 箱 6.70 s，无失败。计划差异全部来自 2.7 补抬方向（f11ee239 第 2 箱规划成功；另 3 帧首箱换成顺序里
  更靠前的目标，原因同 f11ee239）。
- 3.2 箱体恢复并行：25 帧逐字节相同，1.84 → 1.04 s（变体里未打开）。3.4 确定性模式两遍 25/25 相同，且与生产模式 25/25 相同。
  3.5 暖启动无可测收益，建议不采用。
- 复测中发现并修正（只改调度，结果不变）：917351e 预规划提升时把任务副本里已置位的旧归还事件写回，第 3 个预规划起又会冷启动
  新进程池（复测后每批 5 次规划只起 1 套）；99cb6c2 只记录审计在计划记录落盘前就启动、与写盘抢解释器锁（kernels3 写盘 0.44 s），
  改为落盘后启动（决定 M 的本意）。
- 批首合计约 9.5 s（12-04 11.7 s），平均每箱约 5.1 s（12-04 7.9 s）；离 3.8 s 差约 5.7 s：规划约 3.1 s、箱体恢复 + 场景约 2.8 s。
- 未运行 / 未验证：第 4 节第 1 步刚开始；场景构建提速未做；变体未在现场跑；真机未运行，物理验收 NOT_RUN。

## 2026-12-06 用户决定 D8：三处串行检查进 C++、箱体恢复并行（实测）

证据：`docs/evidence/20261205_round2/4_1_step1/README.md`（实现说明与 25 条 0a 实测），队列 q20261206d（dffb20d）。
提交 9b173d4..d5c0f26 及本节证据提交，本地，未推送。

- 箱体恢复并行 `box_recovery_processes: 4` 已写入变体 20261206；在用的现场配置不改。
- 新开发前缀 `install/moveit-dev15`（从当前源码完整重建）；`m710_clearance_test` optimized/reference、
  `check_eco65_single_carton_native.py` 通过；定向 pytest 1391 + 界面 7 个文件通过。
- `tcp_fk_implementation: NATIVE_LIBRARY`（LIN 重定时的正运动学，`libm710_kernels` 接口 4，与 Python 逐位相同，启动时 4096
  状态自检）；`concurrent_native_checks: REGION_POINT_AND_DETACH_END`（worker `sc_validate_group`，释放网格每点三项检查与 5f
  预检同组并发，判定按原顺序）。两个开关缺省关。
- 0a 25 条：dev15 基线、D8 逐项核对、D8 生产三遍都与 ec84e1d 的 0a 变体逐条相同。重定时中位快 0.09 s；并发检查组在要试
  很多释放点的帧里因投机检查和 10 个审计进程抢满 CPU 而变慢（规划中位 5.29 → 5.50 s，p95 7.87 → 10.79 s），所以保持关闭。
- 未运行 / 未验证：变体仍写 dev14，未打开 `tcp_fk_implementation`；按需投机与核心分配未做；第 1 步整条车道 C++ 未开始；
  真机未运行，物理验收 NOT_RUN。

## 2026-12-06 第二轮第 1 步：候选车道三片进 C++（实测）

用户决定"直接做整条车道"（2026-12-06）。证据：`docs/evidence/20261205_round2/4_1_step1/README.md`（实现说明与"三片的 25 条 0a 实测"），
队列 q20261206e（9ff6312，dev16）、q20261206f / g（091df30，dev17 / dev18）。提交 589fe53..091df30 已推送到 756bc8a 为止，之后的本地提交未推送。

- 开关 `candidate_loop_implementation: {mode: NATIVE_IN_PROCESS, parts: [SEGMENT | DETACH_TRANSFER | REGION_POINT], basis}`，缺省
  PYTHON；worker 请求 `sc_plan_segment`、`sc_detach_transfer`、`sc_validate_chain`；新开发前缀 `install/moveit-dev16/17/18`，
  `install/moveit` 未动。C++ 重定时与合成段对 Python 逐位相同，规划器启动时逐位自检，不一致拒绝启动。
- 0a 25 条：两个基线、两遍逐段核对（`ECO65_VERIFY_CANDIDATE_LOOP=1`）、三遍生产都与 ec84e1d 的 0a 变体逐条相同；
  pytest 1395 / 1400 + 界面 7 个文件通过；原生检查在 dev16、dev17、dev18 上通过。
- 计时（对无干扰的基线 dev16 逐条配对，规划中位）：SEGMENT +0.02 s，SEGMENT+DETACH_TRANSFER +0.08 s，三片 +0.25 s。车道里的
  Python 少了 0.15–0.31 s，但 worker 用 JSON 回传发送数组和子请求结果，往返多了 0.14–0.37 s；REGION_POINT 在尾部帧多做
  Python 步骤（GIL 串行），释放网格慢 1.6–2.3 s。基线 dev17 那段时间有另一个会话装包，比 dev16 慢 0.32 s，不作依据。
- 三片在现场配置与变体 20261206 里都不打开。剩下的时间主要是原生检查本身（尾部帧释放网格的转运直线检查，三个 worker 合计 5–7 s）。
- 未运行 / 未验证：紧凑回复、转运直线检查提速未做；真机未运行，物理验收 NOT_RUN。

## 2026-12-05 批内预先规划改到独立进程（batch_preplan_process）

证据：`docs/evidence/20261205_plan_process/README.md`。用户决定“改成独立进程规划”。起因：现场作业 eb2f57f6 中，界面进程里的周期检查在同一进程预先规划时卡住 0.39 s，0.1 s 的实时状态检查（未改）把接近段停了。

- 开关 `batch_preplan_process: {mode: SEPARATE_PROCESS, nice, basis}`，缺省时不变。打开后，批内预先规划在常驻的独立规划进程里做；许可由界面进程在提升时重新签发，并核对 binding；规划进程出错只报错，不退回界面进程。
- 离线测量（现场帧 978aac04、2d3fd8e5）：本进程预先规划时，界面侧 20 ms 线程最大间隔 94–184 ms（10 次中 9 次超过 0.1 s）；独立进程时为 20–41 ms（不含两次紧跟在本进程规划之后的运行，那两次是前一轮留下的回收）。计划逐位相同（同输入、继承文件相同）。
- 未运行 / 未验证：真机、开关打开的假 IO 整条作业、批首规划对象引起的回收、内存。物理验收 NOT_RUN。


## 2026-12-06 软件间隙第三轮（用户决定 D9–D11）

证据：`docs/evidence/20261206_round3/README.md`。任务书副本在同目录。D9 "切片按到舍入相同"、D10 "独立规划进程 nice 5"、D11 "箱体恢复要做但要提速"写进 AGENTS.md。

- **现场用哪份变体（临时规则）**：3.1、3.2 验收完成前，现场跑批量用独立进程那份变体（现场树 `~/eco65-field/20261205-1cf8fed`，`single_carton.field_obsR_batch_plan_process_20261206.json`），不用主线变体 20261206——主线变体的批内预规划仍在界面进程里，可能再像 eb2f57f6 那样停车。
- **合并**：`feat/eco65-plan-process-20261205` 合进主线（`8ccdb86`）。合并后的变体 `single_carton.field_obsR_software_gap_20261207.json` = 主线变体 + `batch_preplan_process` SEPARATE_PROCESS nice 5 + `tcp_fk_implementation` NATIVE_LIBRARY，需要 `M710_MOVEIT_INSTALL_PREFIX=<repo>/install/moveit-dev18`；三个车道切片不开。
- **界面进程在运动期间的 Python 工作（3.2）**：新开关 `record_only_audits.runner: PLAN_PROCESS`（批首计划的只记录审计交给独立规划进程跑，界面进程只在 PLAN_READY 时打包一次）、`rejected_contact_evidence.writer: CHILD_PROCESS`（拒收接触证据由子进程算完并写文件）、`ui_gc`（回收记录进作业记录；周期开始前机械臂静止时 `gc.collect()` + `gc.freeze()`）。端到端假 IO 工具 `tools/e2e_fake_io_job.py`。
- **D9 到舍入相同**：`tolerance.py`（发送点 1e-12 rad、时间 1e-9 s、箱体 1e-9 m/rad，标签和判定逐项相同）；各 `ECO65_VERIFY_*` 核对和 tcp_fk、LIN 重定时、合成段、停顿衔接的启动自检都按容差比较：末位不同只记录，超出容差才拒绝。
- **数值库锁定**：`configs/workbench/numeric_lock.txt`（numpy 2.2.6、scipy 1.15.3，各自自带 OpenBLAS 0.3.29 / 0.3.28，本机动态派发为 Haswell 内核）。安装：`.venv-workbench/bin/pip install -c configs/workbench/numeric_lock.txt numpy scipy`。升级前要重跑原生检查和 0a 对比。每份计划记录带 `numeric_libraries`。
- **其它新开关（缺省关）**：`cpu_affinity`（车道 worker 绑性能核、审计 worker 绑能效核，空出一个性能核）、`box_recovery_early_reject`、`box_recovery_implementation: PYTHON_VECTORIZED`、`box_recovery_transport: SHARED_MEMORY`、`scene_build_implementation: PYTHON_VECTORIZED`（都是结果不变的提速，现场帧逐字节核对）、`detach_profile_switch`（6.1 报告用，只允许离线配置）。
- **离线专用开关的拦截**：`deterministic_search`、`release_region_warm_start`、`detach_profile_switch` 在任何有 `field_variant_basis` 的配置里都拒绝；离线配置必须带 `offline_configuration: {basis}`。
- **已知限制（箱间复核盲区）**：批内箱间复核看不到"一个新箱子正好齐平落回原位"——位置误差不到 10 mm（落在收缩 10 mm 的取走区之外那一圈）且表面不比原来靠前 4 mm。不加新判据；现场遇到有人把箱子放回原位，需要停止作业或重新开始一批。
- **注意**：测量队列用 `pgrep -f "python (-u )?-m unloading_sim.workbench"` 判断现场界面是否在运行；`python -m unloading_sim.workbench.continuous.ui --check-config` 也会被匹配到，会让正在跑的重放被杀掉。队列运行时检查配置请用 `config.load` + `issues()`。
- 未运行 / 未验证：真机；Tk 窗口和 3D 视图对周期检查的影响（假 IO 工具里没有窗口）；箱体恢复和场景的 C++ 版；释放点整条链进 C++（只出分析）。物理验收 NOT_RUN。

## 2026-12-07 软件间隙第三轮（测量结果）

证据：`docs/evidence/20261206_round3/README.md`（目标表、待用户决定）和各节 README。队列 `queue_4_round3.sh`（`q20261206r3c-e2a85f7`）、`queue_5_box.sh`（`q20261206r3d-273b140`）。机器：i5-12500H，4 个性能核（带超线程，CPU 0–7）+ 8 个能效核（CPU 8–15），16 线程；内核 6.8.0-149-generic，`PREEMPT_DYNAMIC`，`preempt=full`。

- **4.1 三个车道切片**（合并变体，0a 25 条）：判定 25/25 相同，核对模式下没有不一致、没有舍入差；0f 25/25 相同。都没变快：入口 → PLAN_READY 配对中位 SEGMENT +0.33、DETACH_TRANSFER +0.17、REGION_POINT +0.35、全开 +0.26 s。往返开销抵掉了 Python 的节省。不写进变体。
- **4.2 `cpu_affinity`**：判定 25/25 相同。车道 −0.23 s，等审计 +0.16 s（能效核上审计变慢），总的 −0.07 s，在噪声内，p95 变差。审计进程数不减，不写进变体。第二轮"第 2 步后约 2.9–3.3 s"重估为本机约 4.4–4.6 s：单点接触一个目标通常只有一个候选，没有可并行的第二条车道。
- **5.2–5.5**（54 帧，逐字节相同）：
  - 箱体恢复（4 子进程）每帧中位 1.01 → 0.74 s（提前判拒 + `PYTHON_VECTORIZED`）；
  - 共享内存传输没有收益（1.013 vs 1.021 s，剩下的差是子进程负载不均），保持 pickle；
  - 场景 1.35 → 1.16 s（`PYTHON_VECTORIZED`）。
- **3.2 补充**：`batch_recheck_sweep: PLAN_PROCESS`（变体 `_ui_sweep`）把批内箱间从 2.98 s 降到 0.65 s（假 IO 6 箱，作业与规划进程的扫掠逐位核对相同）。
- **6.1 外拉档换档**（只报告）：
  - k=5：0a 平均 −0.23 s、p95 7.90 → 7.47 s，改 3 条计划（改用 100 mm 档），0a/0f 不丢箱；
  - k=3：0f 丢 1 箱（0289b141 第 2 箱：60 mm 档第 5 点本来能过，100 mm 档的脱垛直线规划失败）。
  - 不打开，待用户定。
- **目标表**：
  - 批首（逐帧相加）中位 / p95 / 平均：8.35 / 11.13 / 8.93 → 7.90 / 10.78 / 8.45 s；
  - 平均每箱（按 0f 25 批、47 箱）：5.83 → 4.51 s（按批首中位），按批首平均 6.14 → 4.80 s。
- **测量方法注意**：0a 单独补跑一条记录时，跨周期继承（`IK_SEEDS_AND_FAMILY_FIRST`）读的是整遍跑完后的 `cross-cycle-inheritance.json`，和按顺序跑时不同，计划会不同（3.1 的 420ff275）。比较只用按顺序整遍跑的结果。
- **待用户决定**：
  - 下一次现场批量用 `_ui_sweep`（需新现场树和 dev18 前缀），还是继续用独立进程 / 临时 INLINE 变体；
  - 6.1 选 k=5 还是不改；
  - "4 s"按平均每箱（本机可达）还是批首 ≤ 3.8 s（判定、点序都不变时本机到不了）。
- 未运行 / 未验证：确定性模式 0a（第四轮已排）；4.4 ThreadSanitizer；真机。物理验收 NOT_RUN。
- **2026-12-07 用户决定"换 _ui_sweep"**：现场批量改用 `single_carton.field_obsR_software_gap_20261207_ui_sweep.json`。
  - 现场树 `/home/jd/eco65-field/20261207-c3051ff`，启动脚本 `start-field.sh`，前缀 `install/moveit-dev19`（与第四轮队列 F 假 IO 跑这份配置时的源代码和前缀相同：6 箱全完成，实时状态过期 0 次）。
  - 只读配置检查 0 个问题；界面未启动，物理验收 NOT_RUN。
  - 本树不含 `taken_gone` 复核（主目录未提交）。

## 2026-12-06 软件间隙第四轮（用户决定 D12）

证据：`docs/evidence/20261206_round4/README.md`。任务书 `task_eco65_software_gap_round4_20261206.md`（正文写"第三轮 / D9"，按 756bc8a 写的）在同目录；用户决定记成 D12 写进 AGENTS.md（D9–D11 已被第三轮占用），新变体名用 20261208（20261207 是第三轮的合并变体）。

- **新开关（缺省关，都是结果不变的提速，现场帧逐字节 / 逐位核对）：**
  - `candidate_generation_implementation: {mode: PYTHON_BATCHED, kd_workers}`：外拉横移 1 mm 网格和行窗口的各个吸盘摆位，k-d 树查询合成一次（每点最近距离与批无关），可配线程数；25 条记录 50 个箱子的候选逐位相同，每个目标 0.188 → 0.104 s（4 线程）。
  - `binding_track_reuse: {mode: REUSE_WHILE_DEV_INO_SIZE_MTIME_NS_CTIME_NS_UNCHANGED, basis}`（需要 `binding_hash_cache`）：`track()` 按 AGENTS 3f 的同一规则复用文件哈希（设备、inode、大小、mtime_ns、ctime_ns 都不变；刚改过的文件不缓存）；原来每次规划都要给 1515 个 STEP 布局输入算哈希（0.21 s）。预热时在后台先算一遍。
  - `scene_build_implementation: PYTHON_FAST`：第三轮 PYTHON_VECTORIZED 加两处去重（同一箱位姿的整幅局部坐标只算一次、与遮罩无关的网格内判断移出循环）；10 帧场景逐字节相同，中位 1.43 → 1.35 s。
  - `box_recovery_implementation: NATIVE_LIBRARY`（第三轮预留的值，本轮实现）：第三轮的向量化加两个 C++ 内核（`libm710_perception.so`，RANSAC 内层循环、自由射线见证），逐位复刻 numpy 的运算顺序，进程首次使用和箱体恢复子进程启动时自检，任何一位不同即拒绝；库的路径和 SHA-256 写进 `geometry.json` 的 `box_recovery_native`。54 帧逐字节相同。需要 `install/moveit-dev19`（本轮新前缀，正式 `install/moveit` 未动）。
- **换机核对（1.3）**：`tools/machine_equivalence_check.sh`（一条命令：机器身份与数值库锁定、全部启动自检、原生检查、5 条参照记录的确定性重放对比；第一处不过就报"MACHINE_NOT_USABLE: <步骤>: <库 / 内核 / 记录>"）。参照记录的输入是现场图像，不进 git：放在 `outputs/machine_reference/`，清单和 SHA-256 在 `configs/workbench/machine_reference_manifest.json`；换机时把 `outputs/machine_reference/` 一起拷过去。进程数、线程数、绑核集合都是配置项（证据 README 有表）。
- **测量结论**：三个车道切片判定全部相同但无收益，保持关；`cpu_affinity` 中位 −0.07 s（噪声内）；被拒工作每帧 0a 中位 0.54 s、p95 3.07 s，A/B 类提前拒收在 0a/0f 上都没有超出噪声的收益，C 类两个选项列给用户（证据 `4_1_rejected/`）。
- 未运行 / 未验证（写这一节时）：dev19 原生检查、确定性模式 0a、2.1 真实路径 25 帧实测、0g、变体 20261208 都在本轮队列 `queue_r4_{a,b,c}.sh` 里；真机未运行，物理验收 NOT_RUN。

## 2026-12-07 软件间隙第四轮（测量结果）

证据：`docs/evidence/20261206_round4/README.md`（各项状态、目标表、待用户决定）和各节 README；队列 `scripts/queue_r4_{a..g}.sh`，结果在 `queue_{a..f}/`。机器：i5-12500H，4 个性能核（带超线程，CPU 0–7）+ 8 个能效核（CPU 8–15），16 线程；内核 6.8.0-149-generic，`PREEMPT_DYNAMIC`，`preempt=full`；Python 3.10.12。

- **2.1 箱体恢复 + 场景的真实路径**（"分割结果到达 → 场景就绪"，常驻观测 + 4 个子进程，25 帧 × 3，中位）：20261206 变体 2.300 s → 第三轮开关 1.802 s → 加场景 `PYTHON_FAST` + `binding_track_reuse` 1.528 s → 加 `NATIVE_LIBRARY` 1.444 s；逐帧配对每一步 25/25 变快。到不了 0.5 s。子进程加到 6 个、8 个没有收益（每帧约 5 个检测）；恢复段的开销几乎都在等子进程结果（子进程算得比主进程慢），不在派发和传数据上。剩下的部分和各选项见 `2_1_path/`。
- **2.2 / 2.3 结果不变**：54 帧 `boxes` / `rejected` JSON 逐字节相同（`NATIVE_LIBRARY`，dev19 库启动自检逐位相同）；54 帧场景世界对象逐字节相同（`PYTHON_FAST`）。串行每帧中位：恢复 1.863 → 1.264 s，加提前判拒 1.217 s；`build_scene` 1.381 → 1.036 s。
- **3.2–3.4 规划**：三个车道切片判定全部相同、无收益，保持关；候选生成批量查询 0a 25/25 相同，配对中位 −0.05…−0.08 s；`cpu_affinity` 0a −0.08 s、0f 在漂移范围内。都在噪声内。确定性模式 0a：base 与三片全开 + 逐段核对 25/25 相同。`binding_track_reuse` 在 0a 重放里不起作用（每条记录一个新进程、只规划一次），常驻进程里实测批首规划 −0.22 s（假 IO 端到端）。
- **3.5 进程内多线程**：只交预计，本机中位约 −0.2 s，不做；等 8 个以上性能核的机器再测。
- **3.6 / 0g**：发送 300 s，同时跑生产 0a：60001 次发送，迟到 > 2 ms 0 次，间隔 > 9 ms 0 次。
- **4 提前拒收**：A、B 类在 0a / 0f 上都没有超出噪声的收益，不做；C 类两个选项（C1 外拉档换档、C2 用近似接触先审脱垛终点）只报告，待用户定。
- **变体 `single_carton.field_obsR_software_gap_20261208.json`**：第三轮现场候选 `_ui_sweep`，加提前判拒 + `PYTHON_VECTORIZED` 恢复、场景 `PYTHON_FAST`、`binding_track_reuse`。队列 F 实测：场景路径 1.521 s；0a 25/25、0f 25/25 帧与基线相同；假 IO 6 箱端到端与 `_ui_sweep` 的记录相同，活动期间 tick 最大 27.4 ms，0 次 > 20 ms 回收，0 次过期；批首箱间 6.81 → 5.94 s，批内 0.67 s。
- **目标表**（第三轮的方法：批首逐帧相加，批内用端到端，按 0f 25 批 / 47 箱）：
  - 批首中位 / p95 / 平均：7.63 / 12.00 / 8.23 → 7.32 / 11.77 / 7.95 s（0a 用同一基线）；
  - 平均每箱：4.37 → 4.21 s（按批首中位），按批首平均 4.69 → 4.54 s；加上常驻进程的 −0.22 s，估计约 4.1 s；
  - 变体自己那遍 0a 还低 0.3 s，但那是两遍之间的漂移，不算收益。
  - 第三轮表的 7.90 s 用的是串行的感知计时，本轮改用真实路径重算第三轮结束为 7.63 s。
- **测量方法注意**：变体的只记录审计交给规划进程跑（`record_only_audits.runner: PLAN_PROCESS`）。0f 工具里没有规划进程，这些审计记为 `PLAN_PROCESS_NOT_AVAILABLE`，没有跑，所以变体 0f 第二箱的规划计时（6.59 → 4.71 s）不能和基线比。判定不受影响；批内时间看端到端。
- **换机核对**：队列 E 第 1 步（机器身份、数值库锁定）和第 2 步（全部启动自检）通过。第 3 步停在脚本本身：`set -u` 下读入 ROS 环境脚本时读了未设置的变量。已修（`c3051ff`），整套在队列 G 重跑。队列 G（6324be2）第 4 步 5 条里 2 条差 1.2e-7 / 2.3e-6 rad（判定相同）：参照取自队列 A 连跑 25 条，回放用了前面记录的 IK 种子（跨轮继承），核对只跑 5 条，种子不同。不是机器或代码的差别（参照提交上单独重跑与队列 G 逐位相同）。核对改为每条单独回放（`161aae9`），队列 G2 按此重存参照后整套 **MACHINE_EQUIVALENT**（`docs/evidence/20261206_round4/queue_g/`）。
- **待用户决定**：
  - 20261208 变体里场景 `PYTHON_FAST` 和 `binding_track_reuse` 是一起测过 0.17 s 的（−0.30 s），各自单测都不到 0.17 s，是否按"一起收"；
  - `NATIVE_LIBRARY`（结果相同、只快 0.08 s，要 dev19 库）是否进现场；
  - 箱体恢复 + 场景到 0.5 s 的各个选项；
  - C1 / C2；
  - 本轮没做、可以再做的不改结果的线索：箱体恢复子进程绑性能核、释放网格各点共用已搭好的场景（要 dev20 和原生检查）。
- 未运行 / 未验证：换机核对只在本机跑过（新机器上未跑）、`NATIVE_LIBRARY` 的端到端作业、ThreadSanitizer；真机未运行，物理验收 NOT_RUN。

## 2026-12-07 吸附失败的箱子跳过、同一帧接着抓下一箱、两箱并排先右后左

起因：现场作业 11d94875 连续两次抓了右箱。

- 第 1 轮按层中线选了右箱，只近 0.7 mm。吸附没建立起真空（−2 到 −4 kPa），本批随之结束，左箱的预规划被丢掉。
- 重新观测后，右箱还在原处，又近了 1.2 mm，于是再次被选中。

用户决定："吸附失败的箱子下一轮就跳过，继续下一箱"；"先右后左"；"应该是看一次，把视场中能看全的箱子都规划出来"（已是 B1–B6 的批量）。两个开关都是显式的，缺省不变：

- `continuous_job.grip_failed_target {mode: SKIP_REST_OF_JOB, match_tolerance_m: 0.05, basis}`：
  - 失败的箱子留在场景里，但本次作业不再搜索它。之后的帧按实测中心在 0.05 m 内认出它。
  - 批内不再结束本批：丢掉"按已取走"做的预规划，用同一个批首帧、把失败箱留在原处，重新规划队列里的下一箱。机械臂停在观测位等这次规划。
  - 箱间复核照旧做，只有"该箱被留在场景里"时才放行这一轮。
  - 连续 3 次失败仍结束作业；只剩失败过的箱子时，以 ONLY_GRIP_FAILED_TARGETS_LEFT 结束。
- `target_order.middle_tie {prefer: RIGHT, tolerance_m: 0.02, basis}`：
  - 离中线的距离相差 2 cm 以内算等距，取右侧那箱作"中间"；之后仍是先左后右。
  - 两箱并排时就是先右后左。
  - 0.02 m 是实施者取的值。
- 变体 `single_carton.field_obsR_20261207_default_size_skip_right.json` = `_default_size` + 这两个开关。现用现场配置和正在运行的现场树没动。
- 验证：
  - `tests/test_grip_failed_skip_right_tie_20261207.py` 28 项全过；
  - 假 IO 端到端（`tools/software_gap_fake_job.py --grip-fail-at 1 --grip-failed-target SKIP_REST_OF_JOB`，真实 Cycle 的吸附失败路径）：一批 4 轮，同一帧完成；
  - 11d94875 的排序重放：失败的右箱在后两帧里分别离原中心 3.7 mm、5.4 mm，都被认出并跳过。
- 证据：`docs/evidence/20261207_grip_skip_right_tie/README.md`。
- 未运行 / 未验证：
  - 真机，物理验收 NOT_RUN；
  - 真空本身（两次都只有 −2 到 −4 kPa）要现场查气路；
  - 主目录里未提交的 taken_gone 复核改的是同一个文件：2026-12-08 合并时一起处理，taken_gone 成为显式开关、缺省关闭。

## 2026-12-07 进现场：支撑体碰撞只记录、不做已取箱复核、先右后左、吸附失败跳过、观测起点放宽

- 用户决定（15:2x）："一是支撑体碰撞只记录、已取箱不再做复核、先右后左、吸附失败跳过都进现场，二是观测起点不要做那么严格的要求，
  也没必要做那么严格的要求，重点不是回到观测点，重点是尽快开展下一轮观测和规划"。
- 原生规划进程加能力 `payload_support_record_only_v1`，编进 `install/moveit-dev20`；dev20 上 `m710_clearance_test` optimized / reference、
  `check_eco65_single_carton_native.py` 都通过。脱垛+转运段的"只记录"复查改为按两部分各自的规则查（只影响记录内容）。
- 已取箱复核（taken_gone）不合入。先右后左、吸附失败跳过合入 84af7a3。
- 观测起点：`standing_observation.start_rebind`（LIVE_JOINTS_AT_BIND，现场 0.5°）——常驻帧在 0.5° 内不作废，开始规划时偏离超过 0.02°
  就用当时的实测关节作起点；帧、拍摄关节、相机位姿不变；执行前起点核对不变。起因：作业 b1646022 / 634ed48a 第 3 轮因 0.071° / 0.079° 结束
  （回到观测起点后 J2/J4 还在走最后约 0.08°，帧已经拍了）。
- 新变体 `single_carton.field_obsR_20261207_support_skip_rebind.json`。离线回放（dev20）：帧 6071ad08 用现场在用配置无计划（复现现场），
  用新变体 PLAN_READY 18.8 s；帧 be8ad081 PLAN_READY 21.3 s。
- 证据：`docs/evidence/20261207_field_support_standing/README.md`。
- 未运行 / 未验证：真机，物理验收 NOT_RUN；观测起点放宽只用假设备测过；同帧两箱批量没有用新变体回放。

## 2026-12-06 取走箱背后原帧没看到的空间：整块不加（实测）

证据：`docs/evidence/20261206_batch_unseen_behind/README.md`。用户决定：背后空间"看不到就无法正确估计"，范围"整块不加，且箱间复核先不做"。

- 开关 `continuous_job.batch.hidden_behind_taken: {mode: OBSTACLE | NOT_ADDED, basis}`，缺省 OBSTACLE（与以前逐字节相同）。
  NOT_ADDED 时预测场景里不加 `batch_hidden_behind_<taken>`，只把它的几何记为 `NOT_ADDED_NOT_SENSOR_FREE_SPACE`；箱间复核不变。
  变体 `single_carton.field_obsR_software_gap_20261207_unseen.json`；现场配置未改。
- 0f 25 帧：调试模式（11-24）开着时开关不改变任何计划（25/25 相同，成批 2 箱 22/25）；调试模式关掉时第 2 箱 7/25 → 12/25，
  因背后空间失败的 6 帧里有 5 帧能规划，没有帧变差。其余少的第 2 箱都是目标附近的 RGB-D 观测点造成的，与开关无关。
- 定向 pytest 157 passed。未运行 / 未验证：箱间复核看不到背后空间（用户决定先不做）；分支 2026-12-08 合入主干（开关缺省不变）；真机未运行，物理验收 NOT_RUN。

## 2026-12-08 合并主干、建现场树 20261208-a86f6eb

- 用户决定："除了'放箱改到横带'和'双相机视觉重叠区融合'这俩外，其余都合并并建树，K=1不打开，你提到的可清理的东西都可以清掉"。
- 合进主干：现场分支 `feat/eco65-field-20261207b`（支撑体碰撞只记录 dev20、吸附失败跳过、先右后左、观测起点放宽）、远程检测 / VLM 短读修复、
  已取箱背后不加（`hidden_behind_taken`）、support_front_pull 查看器和 scene_gpu 旋转修复（只影响显示）、外拉 k=1 证据；
  taken_gone 做成开关 `continuous_job.batch.taken_presence`，不写 = 关（"已取箱不再做复核"不变）。没合：横带放箱、双相机。
- 现场变体 `single_carton.field_obsR_20261208_field_merge.json` = `_support_skip_rebind` + 支撑体正面竖直对齐 + 外拉 = 厚度 + 6 cm + 厚度核对
  + 已取箱背后不加；不含 `detach_profile_switch`、`taken_presence`。现场树 `/home/jd/eco65-field/20261208-a86f6eb`（`start-field.sh`，dev20）。
- 验证：原生检查 3 项通过；定向 pytest 573 + 界面 12 通过，4 个失败在合并前 936dbb0 上原样存在；树内配置检查、`--ui-smoke` 通过；
  回放 6071ad08、be8ad081 左右、0a a4fd78b6 / f2482243 都 PLAN_READY（6071ad08 在现场无计划）。
- 清理：`/home/jd/eco65-measure` 下 32 棵测量树、两个已合并的 worktree（约 122 GB）。
- 证据：`docs/evidence/20261208_field_merge/README.md`。未推送。未运行 / 未验证：真机，物理验收 NOT_RUN。

## 2026-12-09 释放后直接去下一箱、释放时箱边平行 x/y 轴

起因：现场作业 86949658（现场树 20261208-bf91403）。两轮都是负压超时（−2 kPa），箱子没被带走；每轮之间机械臂都回到观测起点，再拍照或做箱间复核。

用户决定：
- "先解决问题一，前箱释放完，直接去下一箱"；
- "释放时要求箱子的边要平行于x轴或y轴，这样才能被纵带很好的运走"。

两个开关都是显式的，缺省不变，没有原生改动：

- `continuous_job.batch.next_carton_start {mode: RELEASE_POSE_DIRECT, basis}`：
  - 批内下一箱从本箱计划的释放位开始预规划，回程仍回批首观测位的 J1。
  - 释放确认后，机械臂空载停在释放位（`WAIT_NEXT_CARTON_AT_RELEASE`），等下一箱计划就绪。随后本轮在释放位结束，下一箱的接近段从这里开始。
  - 这样的箱子不做箱间复核：相机在 link_1 上，只有批首 J1 才看得到箱堆。
  - 以下情况仍按原计划空载回观测位：吸附失败、没计划或计划过期、帧过期、起点偏离超过硬上限。
  - 本批最后一箱照旧回观测位。
- `release_pose.edge_alignment {mode: CARTON_EDGES_PARALLEL_TO_BASE_XY, basis}`：
  - 工具仍朝 −Z、同一区域点。
  - 释放姿态绕竖直轴补转最小角（不超过 45°，不行再试 ±90°、180°），使箱子水平边平行基座 X/Y。
  - 正运动学核对箱边夹角在 0.5° 以内。
- 新变体 `single_carton.field_obsR_20261209_direct_next.json` = multi_type + 两个开关（`docs/evidence/20261209_direct_next/make_variant.py`）。
- 验证：
  - 新测试 28 项通过，其中 2 项是假 IO 端到端：3 箱一帧只发 1 次空载回程；吸附失败时回观测位走原流程。
  - 现有定向测试通过；4 个失败在改动前已存在。
  - 变体配置检查干净。
- 证据：`docs/evidence/20261209_direct_next/README.md`。
- 未运行 / 未验证：
  - 真实帧离线重放已跑（8 帧，见证据 README）：批内可规划情况两变体一致，直接模式全部不经观测位；释放时箱边 0.00°（对照 −34°～+43°）；
    每个批内箱省约 2.6–2.8 s（个别 11 s）。省得不多的原因：直接走时 J4 一段要转约 130°，成了最慢的关节。
  - 真机，物理验收 NOT_RUN；
  - 真空问题；
  - 底排“被压”判断的修复。

## 2026-12-09 停止后"立即重新观测"不再被作废；14:24 SDK_SEND_OVERRUN 是电脑内存耗尽

- 现场（树 20261208-bf91403，14:24，任务 b767173e）：接近段第 778 点一次 `rm_movej_canfd` 调用 2.83 ms > 2 ms，`SDK_SEND_OVERRUN` 停机；
  反馈包、压力读数都准时；14:24:43 起系统四次 OOM（32 GB 全满、交换 14/16 GB）。用户当时在开气泵和空压机，记录里没有它们影响的证据。阈值未改。
- 停止后 4 个作业都拿不到常驻观测（3 次操作员停止、1 次 `OBSERVATION_TIMEOUT`）：`standing.py` 在构建前清掉强制标志，
  构建的作废检查又看到 FAILED 循环 → 每次 CANCELLED。修复：强制随构建带到安装；运动中、持箱、停止未确认仍作废。回归测试一项。
- 用户决定"提交并建新现场树"：分支 `fix/eco65-standing-force-after-stop-20261209`（从 80cbcbf，提交 5f64ab1）；现场树
  `/home/jd/eco65-field/20261209-5f64ab1`（`make_field_tree.sh 5f64ab1`，参考 20261208-bf91403：配置只差外参路径一行，连接文件、标定、链接相同，dev20），
  `/home/jd/eco65-field/start.sh` 已指向它（备份 `start.sh.bak-20261209-bf91403`）。树内配置检查、`--ui-smoke`（xvfb）、`start.sh --check` 都通过。
- 证据：`docs/evidence/20261209_standing_force/README.md`。未运行 / 未验证：真机，物理验收 NOT_RUN；内存问题没有软件改动（锁内存、减 worker 待用户决定）。

## 2026-12-09 晚 内存防护；接近段再多压 5 mm

- 用户决定："一是内存耗尽导致停机这一点，要从软件上加防护，二是接近段需要吸盘再多压向箱体5mm，你改一下标定文件"。
- 开关 `memory_guard`（不写 = 不变）：执行进程锁内存（锁不住或余量不足不发运动）；可用内存 < 4 GiB 不启动循环（计划保持有效）；
  运动中 < 2 GiB 取消批量预规划（本批 NEXT_NOT_PLANNED，留到下一次观测）；规划进程和规划 worker 的 oom_score_adj 调到 500。
  取值是实施者的，待确认。2 ms 停机阈值不变。
- 多压：`camera_extrinsics_field_correction.distance_m` 0.010 → 0.015 m（外参文件不改；所有测得的点沿相机朝向远 15 mm）。
- 新变体 `single_carton.field_obsR_20261209_memory_press15.json` = multi_type + 这两项（只差三个键）；现场树
  `/home/jd/eco65-field/20261209-ecfa1c1`（提交 ecfa1c1，dev20），`start.sh` 已指向它（备份 `start.sh.bak-20261209-5f64ab1`）。
  树内配置检查、`--ui-smoke`、`start.sh --check` 通过；执行进程用现场配置真锁定成功（假传输层，不连设备）：常驻 168 MB，余量 2.4 GB。
- 证据：`docs/evidence/20261209_memory_guard/README.md`。未运行 / 未验证：真机，物理验收 NOT_RUN；门限没有在真实内存紧张时触发过。

## 2026-12-09 现场树 20261209-a1fb97b：释放后直接去下一箱 + 释放箱边对齐 + 内存防护 + 多压 5 mm

- 代码：
  - `feat/eco65-direct-next-20261209` 合入 `fix/eco65-standing-force-after-stop-20261209`（合并 19a2cd3），建树提交 a1fb97b，未推送。
  - 底排"被压"判断还没修，不在这棵树里。
- 变体 `single_carton.field_obsR_20261209_direct_edge_press15.json` = memory_press15 + `batch.next_carton_start` RELEASE_POSE_DIRECT + `release_pose.edge_alignment`。dev20 不变。
- 检查：
  - 合并后定向 pytest 293 passed；
  - 树内配置检查、`--ui-smoke` 通过；
  - 执行进程内存锁检查通过（余量 2.43 GB）；
  - `start.sh` 已指向新树（备份 `start.sh.bak-20261209-ecfa1c1`），`start.sh --check` 通过。
- 证据：`docs/evidence/20261209_direct_next/README.md`。
- 未运行 / 未验证：真机，物理验收 NOT_RUN。

## 2026-12-09 晚 下层顶边、并排侧边两处包络；三维查看器显示规划不出来的原因；现场耗时统计

- 起因：现场作业 9bfd2c65 和 16:38–16:53 的几次作业，大多卡在“所有候选箱都没有完整计划”。主要原因是箱子包络和别的箱子静止重叠 6–34 mm：
  - 下层大箱只拍到正面，没被认作“被压”，它补长的顶边伸进了上层箱；
  - 并排的两箱都往对方那边补长。
- 用户决定："一是修这两处包络（下层顶边、并排侧边），二是把规划不出来的原因做到三维查看器里，三是统计最近几次执行时的耗时，看前期的改进是否落实到位"。
- 开关 1 `geometry.resting_lower_policy`：只拍到正面的箱子，“被压”判断用包络投影，上下两面在上层箱中心处比高度；作业的“上方压着”也用同一投影，问题二（底排被当成可抓）一起修好。
- 开关 2 `geometry.measured_neighbour_seam_policy`：并排实测箱相邻那条边没有本箱自己的深度边界时，截到两测量面之间缝的中线，这条缝同时作为相贴邻箱的接触面。
- 常开修复：
  - 凸包网格只保留面上的顶点（原生进程曾因此拒绝整帧）；
  - 规划成功时也记录前面各箱的失败原因（`skipped-target-failures.json`）。
- 新变体 `single_carton.field_obsR_20261209_rest_seam.json`；三维查看器 `tools/view_field_failures_in_sim.py`。
- 离线重放（今天 18 帧）：第一层同一帧规划出的箱数 24/48 → 32/48，没有变差的帧；15:56 那一帧 1/3 → 3/3。
- 耗时统计：`docs/evidence/20261209_timing/README.md`。
- 证据：`docs/evidence/20261209_rest_seam/README.md`。
- 未运行 / 未验证：真机，物理验收 NOT_RUN；还没建现场树。


## 2026-12-10 脱垛段允许被抓箱与临箱接触；规划不出来的 16 箱逐箱原因

- 用户决定："一是脱垛段允许被抓箱与其临箱接触，这可以解决重叠、相交的问题。现实中的箱子，是不可能出现重叠、相交的。二是原生规划超时、
  原生规划失败的原因是什么。三是转运线离侧挡板太近，是不是又规划了J1顺时针转运的线路而撞到了右挡板……"。
- 开关 `payload_neighbour_contact`（不写 = 不变）：只在脱垛段（直拉，以及脱垛+转运合段里的脱垛部分），被抓箱与临箱之间允许接触；
  机械臂、吸具、吸盘的规则不变，其他段不变。临箱 = 目标包络 2 cm 内的实测箱、贴邻块、未定箱体体积、邻箱阴影体（本箱自己的支撑体照旧）。
  开始搜索前的静止重叠检查，对临箱的重叠只记录不否决；脱垛段发送路径去掉这条许可再查一遍，只记录。
- 原生能力 `payload_neighbour_record_only_v1`，编进 `install/moveit-dev21`（不动 `install/moveit`、dev20）；dev21 上
  `m710_clearance_test` optimized / reference、`check_eco65_single_carton_native.py`、`tools/check_payload_neighbour_native.py` 都通过。
- 新变体 `single_carton.field_obsR_20261210_neighbour_detach.json` = `_rest_seam` + 这个开关，要配 dev21。
- 离线重放（同一批 18 帧、同样的重建场景）：第一层同一帧规划出的箱数 32/48 → 42/48，没有变差的帧。
- 逐箱原因（只分析，没改）：
  - 接近段"超时"3 箱、接触段失败 3 箱：都是左侧箱、从观测位出发的批首。第一个逆解分支的接近线（直连、经观测位、Pilz）在 J1 63–65°
    处让吸盘唇边离左侧挡板 layout_part_072 不到 1.5 mm，随后 OMPL 5 s 预算内找不到路（超时）；或换到第二个分支，6 cm 压入直线让
    J3 走向伸直，Pilz 报 joint_2 / joint_3 速度、加速度超限（降到 5% 速度仍超）。
  - 转运：大多数释放点是 J1 逆时针（增大）转运，不是顺时针；每个目标只有 2 个释放点的逆解取 J1 −86~−90°，是顺时针，碰右侧挡板
    layout_part_341（y +0.21 m）。逆时针的线：J5 为负的抓取分支，J4 要转约 280°（限位 ±178°，走不了短的那边），把箱子抬到
    0.80–0.85 m，碰上盖板 layout_part_125（底面 z 0.800 m）；J5 为正的分支横扫过去，碰到左边还没拿走的箱子（102f3c75）或已拿走
    箱子留下的缝里小块点云（466f306f）。
- 证据：`docs/evidence/20261210_neighbour_detach/README.md`。未运行 / 未验证：真机，物理验收 NOT_RUN；还没建现场树。
- 三维查看器（用户 2026-12-10 "把现在成功和失败的，都做到三维查看器里"）：`tools/view_field_failures_in_sim.py` 加了失败线路回放
  （`tools/viewer_failure_paths.py`）。失败箱多一个"失败线路"下拉框，每类被否掉的线路（段 + 碰到的对象）可以回放，播到失败的那一刻为止，
  碰到的对象（挡板、上盖板、临箱、点云块、吸盘唇边）标红；成功箱回放计划，脱垛段允许接触的临箱标橙，并写出静止重叠（只记录）和去掉许可的
  复查结果；每箱显示它自己搜索时用的场景。只读，不连设备，失败线路是规划器否掉的线路，从未下发。命令：

  ```bash
  M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 .venv/bin/python tools/view_field_failures_in_sim.py --config outputs/workbench/single_carton.field_obsR_20261210_neighbour_detach.json --replay "outputs/neighbour-detach-20261210/new=改后" --replay "outputs/neighbour-detach-20261210/branch1=只用第一分支（探查）" --records outputs/neighbour-detach-20261210/records
  ```

## 2026-12-10 晚 已取箱的残块删掉；一层两箱先左后右（接近段大臂后倒已撤回）

- 用户决定："一是删掉已取箱的残块，二是若一层只有两箱，那就先左后右"。第三条"接近段大臂往后倒"实现后又撤回：
  "到后倒点停一下，这不可接受，我会手动调整初始时的姿态，让直线接近不会再撞到左壁"。`approach_via_point` 仍是代码默认的关闭。
- `continuous_job.batch.taken_carton_pieces`（不写 = 不变）：批内预测场景里，观测点云做成、绑在未取箱上的贴邻块，
  离它最近的另一只实测箱已取走且相距不超过 1 cm 时，跟着删掉。1 cm 是实施者取的值。
- `continuous_job.target_order.two_carton_layer {order: LEFT_THEN_RIGHT}`：一层正好两只箱子时先左后右，取代这种层里的中间规则和
  12-07 的"中间并列先右"；一层一只或三只以上不变。
- 新变体 `single_carton.field_obsR_20261210_order_pieces.json` = `_neighbour_detach` + 这两个开关，配 dev21。
- 只重放有失败的 5 帧（不等内存，无内存保护）：5/12 → 7/12。466f306f、5303a106 都到 3/3；102f3c75、96cc70b2 仍 0/2，
  fd7b6a12 仍 1/2，原因是左箱批首从记录里的观测起点出发压入失败，要等调整后的起始姿态。原来 2/2 的 4 帧一层两箱，
  现在左箱先抓，没有重放。
- 证据：`docs/evidence/20261210_order_pieces/README.md`。未运行 / 未验证：其余 13 帧、调整后的起始姿态、真机（NOT_RUN）、现场树。

## 2026-12-10 夜 靠壁箱先横移再外拉（备用脱垛方案）；新现场树

- 用户提议"靠箱壁的左箱或右箱，若走直线会碰到箱壁，可以考虑先沿着y轴横向移动再沿+x脱垛"，按回复的方案做（"按这个做，然后生成新的现场树，做真机测试"）。
- `detach_side_step`（不写 = 不变）：所有直线外拉方案都失败后才试。
  - 靠壁箱离开侧壁横移，取 3 cm 与“空隙 − 5 mm”中较小的一个，不到 1 cm 不用。
  - 被抓箱自己的贴邻接触面在横移一侧时，也不用。
  - 横移后照常外拉；两条原生直线之间用不停车的圆角连接，整条脱垛路径一起审核，再平滑转进转运。
  - 对这个备用方案，取代 11-28 的"正吸的脱离方案只能是走直线"。所有数值都是实施者取的。
- 新变体 `single_carton.field_obsR_20261210_side_step.json` = `_order_pieces` + 这个开关，配 dev21。
- 重放：
  - 仍失败的 3 帧结果不变（1/6）：试过横移的两次都被自身贴邻面拒，现在会先判掉，不再去试。
  - 47 只箱子里只有 1 只能横移。
  - 强制只走横移的诊断重放（d2cb0744 的 3 号箱）规划出 3/3，转角和转弯都不停车，审核全部通过。
- 重放里的原生请求超时，是因为和同机另一会话的模拟进程同在默认 ROS 0 号域；新现场树的启动脚本设 `ROS_DOMAIN_ID=42`。
- 证据：`docs/evidence/20261210_side_step/README.md`。未运行 / 未验证：真机（NOT_RUN）。

## 2026-12-11 吸附失败箱下一轮照常规划；箱间深度复核放宽

- 用户（现场作业 5d1d12cc 之后，真空泵没开）："三是抓取失败是正常的，'箱间深度复核'是不是太严格了，四是'本次作业吸附失败过'，
  这条取消，失败箱子仍然要进下一轮的规划"。
- `continuous_job.grip_failed_target` 新模式 `SEARCHED_AGAIN_NEXT_OBSERVATION`：
  - 批内照旧：失败箱留在原处，同一帧的下一箱带着它重新规划、复核；
  - 下一次观测起，它照常进入搜索顺序；
  - 连续 3 次吸附失败仍结束作业。
- `continuous_job.batch.recheck_tolerance`（不写 = 不变）：
  - "下一箱没动"去掉箱子轮廓 7 px 边带再判，4 mm / 5 % / 颜色 / 覆盖不变；
  - 掠过空间的新点连通 ≥30 px 才算（原 9 px）。
  - 作业 5d1d12cc 第 1 批失败的两项（7.5 % 轮廓噪声，12 px 噪声块）都通过。数值是实施者取的。
- 大臂门、吸盘没对准：只分析，等用户回答。详见证据。
- 新变体 `single_carton.field_obsR_20261211_grip_retry.json` = `_side_step` + 这两个开关，配 dev21。
- 证据：`docs/evidence/20261211_grip_retry/README.md`。未运行 / 未验证：fake-IO 作业、离线重放（现场界面开着）、现场树、真机（NOT_RUN）。

## 2026-12-11 中午 机械臂速度提到额定的一半；跟随监控允许沿路径落后 0.15 s

- 用户："三是打开新做的第三和第四条，四是把机械臂运行速度提到正常速度的0.5。改完后重新建树"。跟随监控问过一次，选了"0.5 + 允许滞后"。
- `motion_limits`：关节速度、加速度 = 控制器自报额定值的一半，即 J1/J2 90°/s，J3–J6 112.5°/s，加速度 300°/s²。
  原来是 5.7°/s、11.5°/s²。直线段（压入、外拉）的 0.10 m/s 不变。
- 发送准备的步长上限改为取 0.002 rad 与“速度限值 × 周期”中较大的一个，原限值下不变；C++ 版没改，所以提速变体用 Python 准备。
- `tracking_lag_allowance`：
  - 跟随误差改为“实际角度与 0.15 s 内各指令的最小偏差”，仍按 3° 持续 0.1 s 停车；
  - 实测反馈落后指令 17–72 ms（p95），最大 125 ms。
- 新变体 `single_carton.field_obsR_20261211_speed_half.json` = `_grip_retry` + 这两个开关 + Python 准备，配 dev21。
- 离线重放第 1 轮那帧（95dddafb）：两箱都规划成功。运动时长 66.8 s → 7.2 s、74.9 s → 7.8 s，最高 106.9°/s。
- 证据：`docs/evidence/20261211_speed_half/README.md`。未运行 / 未验证：真机（NOT_RUN），高速下的跟随、停车距离、持箱。

## 2026-12-11 下午 作业停下的原因做进三维查看器

用户："把作业停下的原因，做到三维查看器里"。

- `tools/view_field_failures_in_sim.py` 新增作业下拉框（时间、抓走几箱、停止原因），停下那一轮单独一项。
- 文字面板写出停止原因、每批怎么结束（箱间复核没过时写下一箱后退了几 mm）、没吸住的轮，以及停下那一帧每只箱看不全 / 被压 / 上面压着几号。
- 三维里画出被压的下层箱（浅紫）和看不全的箱（琥珀，只画看得到的部分）；选中被压箱时，压在上面的箱变红。
- 作业停在观测那一轮（还没有任务记录）时，现在会把这一帧写盘（`stop_frame`，只记录），下一棵现场树起生效；之前的作业缺这一帧，三维显示上一批批首帧去掉已取箱，并注明。
- 打开方式和三个作业的停止原因见 `docs/evidence/20261211_job_stop_viewer/README.md`。真机验收 NOT_RUN。

## 2026-12-11 傍晚 第 4 轮 0 号 / 1 号：顶吸够不到；纵带不行时放横带

用户："对于第4轮，一是0号和1号可以尝试顶吸，吸具的长边平行于x轴或y轴都行，二是0号和1号可以放横带，两条短的，平行于y轴的传送带，都是横带"。

- 顶吸没做：吸具竖直朝下时，在 z 0.29 m 处 TCP 离 J1 轴最远 0.556 m；0 号、1 号的顶面在 0.66–0.79 m，最外的吸盘也差约 3 cm。
- 新开关 `release_pose.transverse_belts`：
  - 纵带 21 个点都不行时，再筛横带 356、387 上的点（2 cm 网格，从带中心往外）；
  - 原有检查都不变；
  - 被吸箱子的测得箱投影要整个落在带面内（四边各留 1 cm），在 IK 前判。
- 横带在工作空间地面以下，没有进规划；落下的箱子仍按落在地面建模。387 在 STEP 里是沿 X 的，待用户确认。
- 新变体 `single_carton.field_obsR_20261211_belt_release.json` = `_speed_half` + 这个开关，配 dev21。
- 离线重放第 4 轮：
  - 1 号放到横带 387 上，规划成功（8.0 s）；
  - 0 号还是脱垛终点 link_1 与 link_5 相交。两只箱的面 228–229 mm 对不上箱型，外拉按最大尺寸拉了 0.30 m，和释放点无关。
- 证据：`docs/evidence/20261211_belt_release/README.md`。未运行 / 未验证：箱子落到横带上、其他帧、现场树、真机（NOT_RUN）。

## 2026-12-11 晚 233 箱型；箱堆拉近后，顶层正吸和第二层顶吸（离线）

用户："一是加入233×160×133mm 的箱，二是尝试把箱堆拉近后，再测试第二层的顶吸和第一层的正吸"，补充"第一层说的是顶层，第二层说的是顶层
下面的那一层"。作业 51dcb764：顶层 3 箱（第 1–3 轮，帧 0860883c），第二层是第 4 轮的 0、1 号（帧 ae234be9）。

- 箱型 LARGE_233 [0.233, 0.160, 0.133]，`max_carton_extent_m` 0.23 → 0.25（实现者取值）。变体
  `single_carton.field_obsR_20261211_box233.json` = `_belt_release` + 这两项。第 4 轮 0、1 号都匹配到它。
- 只做离线：
  - 重放工具 `--stack-closer-m D` 把冻结相机位姿沿基座 +X 移 D，实测场景整体靠近机器人；STEP 布局、工作区、机器人不动；
  - `--top-grip` 把实测箱改绑到它的实测顶面（`single_carton/top_grip.py`），被吸顶面按 11-21 被吸面的规则收边。
- `contact_search.top_contact`（顶面中心候选，从 a2137ed 移植，只支持 PYTHON 规划流程）及其 `detach`：顶吸住的箱子先沿实测正面
  水平拉出（尺寸 + 0.06 m，抬 1 cm），再走原有脱离方案。实现者的提议，待用户定。变体 `_box233_top`、`_box233_top_front`，只用于离线。
- 离线结果：

  | 拉近 | 顶层正吸 | 第二层正吸 | 第二层顶吸（原有脱离） | 第二层顶吸（先水平前拉） |
  |---|---|---|---|---|
  | 0 m | 3/3 | 1/2 | — | — |
  | 0.05 m | 3/3 | 1/2 | — | — |
  | 0.10 m | 2/3 | 0/2 | — | — |
  | 0.15–0.20 m | 2/3 | 0/2 | 0/2（够不到） | — |
  | 0.25 m | 1/3 | 0/2 | 0/2 | 1/2 |
  | 0.30 m | 0/3 | 0/2 | 0/2 | 2/2 |
  | 0.35 m | — | — | 0/2 | 1/2 |

  没有一个拉近距离两层都行。若每层可以拉到不同距离：顶层 0–0.05 m 正吸，第二层 0.30 m 顶吸并先水平前拉。
- 证据：`docs/evidence/20261211_stack_closer/README.md`。
- 未运行 / 未验证：
  - 相机看近处箱堆时的图像、遮挡；
  - 离线批次里的只记录审核；
  - 其他帧；
  - 现场树；
  - 真机（NOT_RUN）。

## 2026-12-12 第二层顶吸、箱堆不拉近时没有逆解：够不着，不是大臂门

用户："如果箱堆不拉近，则第二层的顶吸没有逆解，原因是够不着还是大臂门限制了？"（第二层 = 作业 51dcb764 第 4 轮的 0、1 号）。只分析，没改。

- 规划器不拉近重跑：接近终点（顶面上方 6 cm，离 J1 轴 0.727 / 0.757 m）的原生逆解（KDL，只解运动学，不查碰撞）65 个种子 0 解；
  大臂门（45°）`removed: []`，什么也没去掉。失败标签"接近段原生规划超时"是之后的位姿目标规划把时间用完。
- 只算运动学：吸具竖直朝下，只按关节限位，同高同向最远 0.486–0.496 m（接近终点）/ 0.556–0.561 m（接触），差 13–19 cm；
  加大臂门后最远不变（接触处最远时大臂 45.8–47.3°，压到 45° 差不到 1 mm）。门放开也够不着。
- 要再近约 0.24 m（0 号）/ 0.26 m（1 号），和 12-11 的拉近扫描一致（0.25 m 时 0 号行、1 号不行，0.30 m 两只都行）。
- 证据：`docs/evidence/20261212_top_grip_upper_arm_gate/README.md`。未验证：数值逆解是"找不到"不是证明；斜着吸顶面没试；
  真机 NOT_RUN。

## 2026-12-12 底座沿 -X 移多少能顶吸碰到第二层 0、1 号箱；不拉近时正吸为什么失败（离线）

用户："如果可以移动机械臂的底座，其沿-x移动多少可以保证对0和1箱的顶吸…成功（长边沿x轴还是y轴灵活选择；不要求吸盘全都附着，先保证吸具能碰到
箱子），二是若不拉近箱堆，0和1箱正吸失败的原因是什么，是大臂门吗还是其他原因"。

- 底座沿 -X 移 D，按整台设备（机械臂和它的皮带、侧板、顶盖）一起移动来算，等价于 12-11 的"箱堆拉近 D"。
- 新的离线选项 `contact_search.top_contact.placement`（IN_FACE_GRID_NEAREST_THE_J1_AXIS_PER_SEALING_COUNT）：
  - 吸具长边按 +X / -X / +Y / -Y 沿基座轴；
  - 阵列在顶面内按 1 cm 网格平移，每种"落在顶面上的吸盘数"取离 J1 轴最近的位置；
  - 吸盘落面规则不变；
  - 变体 `_box233_top_touch`。
- 带碰撞的完整规划（1 cm 一档）：
  - 两只都能碰到：0.13 m（0.12 m 接近终点没有逆解）；
  - 完整规划：0 号 0.13 m，1 号 0.15 m；
  - 1 号在 0.13 / 0.14 m 卡在脱离：先水平前拉到终点时，大臂碰吸盘；
  - 每一档最后用的都是长边沿基座 X；
  - 0.13–0.15 m 时只有 2–3 个吸盘落在顶面上，0.20 m 时 5–6 个，保持力没有评估。
- 不拉近时正吸失败，不是大臂门：
  - 门 45° / 65° / 90° 时，规划器都用大臂 28° / 38° 的同一分支；
  - 1 号箱：转运线小臂碰吸具电磁阀（< 5 mm）；
  - 0 号箱：0.30 m 外拉到终点，腕部 link_5 碰底座 link_1；
  - 去掉门：先选肘下分支，直线外拉规划不出来。
- 证据和三维查看器：`docs/evidence/20261212_base_shift_top_touch/`（`view.sh`）。
- 未验证：
  - 只移机械臂、侧板不动的情况；
  - 吸住 2–3 个吸盘时能否拉动箱子；
  - 被门去掉的中间分支没有逐一往下试；
  - 真机 NOT_RUN。

## 2026-12-12 底座沿 -X 移 0.15 m：顶层、第二层正吸，最底层顶吸和正吸（离线）

用户："在底座沿 -X 移0.15m处，尝试两件事，一是顶层3箱和第二层的2箱，正吸能否成功，二是最底层的3箱，其尺寸和第二层的2箱一致，只是其长边沿着
x轴，试试这3箱的顶吸和正吸能否成功。"

- 顶层正吸 2/3：中、左成；右箱 0.25 m 直线外拉到头时腕心到 J1 轴附近（肩部奇异，J1 要跳 20°），规划不出来。
- 第二层正吸 0/2：
  - 1 号箱转运时没有释放点能过（纵带 25 个点里 20 个是小臂 link_3 碰吸具阀件 part_039）；
  - 0 号箱外拉终点腕部 link_5 碰底座 link_1。
- 最底层没有真实帧（被第二层压着、下沿出图），按用户给的尺寸做了离线合成帧：
  - 每只是正面宽 × 高 0.156 × 沿 X 长 0.228 的长方体，顶在它正面上沿的位置；
  - 新露出的顶面按相机射线渲染。
- 顶面一露出来，箱体恢复就把它们绑到顶面上，正吸流程直接拒掉：现场变体（不开顶吸）一只也不会抓。
  为了试正吸，加了离线选项 `--front-grip`（`top_grip.rebind_to_front_face`，改绑回实测正面）。
- 最底层顶吸 3/3：
  - 一批连续：中、左长边沿 X，9 个吸盘；右长边沿 Y，6 个吸盘；
  - 先水平前拉 0.29 m 再转运。
- 最底层正吸 0/3：
  - 中、左：TCP 只有 8 cm 高，直线外拉 0.30 m，肘关节 J3 折到 -160° 限位也拉不完；
  - 右：接近终点小臂撞右侧挡板 part_341；
  - 去掉大臂门也是 0/3。
- 证据和三维查看器：`docs/evidence/20261212_base_shift_layers/`（`view.sh`）。
- 未验证：
  - 合成帧的顶面是假定的；
  - 只移机械臂、侧板不动的情况；
  - 6–9 个吸盘能否拉动箱子；
  - 真机 NOT_RUN。

## 2026-12-13 底座沿 -Y 移、第二层 1 号箱吸具平行 YZ 放横带、第二层顶吸吸盘数（离线）

用户 2026-12-13 的三问；全部离线，现场树和现场配置未改，物理验收 NOT_RUN。详见 `docs/evidence/20261213_base_shift_y/README.md`。

- 底座沿 -Y 移（在 -X 0.15 m 的基础上，机器人单独移 0.05 / 0.10 / 0.15 m）：
  - 顶层右箱的直线外拉在每一档都断在外拉 0.225 m、TCP x -0.284 处：吸具水平朝 -X 时 J5 和 J1 锁定，这条界线与 Y 无关；
  - 中箱、左箱在 0.05 m 时成功；0.10 / 0.15 m 时，被搬着的箱子在转运线上碰右侧板 part_341。
  - 离线选项：`site_layout.offline_robot_base_shift`，重放 `--stack-shift-y-m`，变体 `_box233_ybase{05,10,15}_analysis_20261213`。
- 第二层 1 号箱吸具平行 YZ 放横带：新开关 `release_pose.transverse_belts.tool_orientation`（TOOL_FACE_PARALLEL_TO_BASE_YZ，
  默认关），变体 `_box233_belt_tool_yz` / `_low`。两种高度都规划不出：
  - 横带 356 把 TCP 限在 x -0.26 ~ -0.30，正好在同一条锁定界线上；
  - 横带 387 太窄，放不下这只箱子；
  - 吸具朝 +X 够不着。
- 第二层顶吸（-X 0.15 m）：每箱 3 个吸盘落在顶面上；保持力检查（只记录）判为不够，抗翻转余量 0.155 / 0.171。

## 2026-12-13 缩短外拉、提前转身（离线）

用户 2026-12-13 "尝试缩短外拉、提前转身这两个办法"。底座沿 -X 0.15 m，全部离线；现场树和现场配置未改，物理验收 NOT_RUN。
详见 `docs/evidence/20261213_pull_short_early_turn/README.md`。

- 缩短外拉：变体 `_box233_pull_short_analysis`，`detach_outward_clearance_m [0.06, 0.02, 0.005]`（6 cm 不行再 2 cm、0.5 cm），不改代码。
- 提前转身：新开关 `detach_transfer_early_turn`（TURN_AT_THE_PULL_EXTENT，默认关），变体 `_box233_early_turn_analysis`。
  加一个外拉方案：直线只拉到箱子沿拉出方向的尺寸，从直线末端就开始转身；转角按直线在关节空间外推 6 / 3 / 1.5 cm 构造；
  释放点筛查检查实际转身路径。
- 结果：
  - 顶层右箱：两种办法的直线外拉都能过，但转运一开始就碰东西（1.47–1.50 mm，要求 1.5 mm），碰的是已取走的中箱下面那只箱子、右侧板 part_341、观测点块，所以仍然规划不出来。
  - 顶层中箱、左箱：不变。
  - 第二层：仍是 0/2。


## 2026-12-13 一个底座位置卸完顶3、中2、下3 这 8 箱（离线）

用户 2026-12-13 要求解决"隔远了底层顶吸够不着"和"隔近了上层箱子无法脱垛"，后来补充"机械臂底座的位置只能有一个"。
- 全部离线，现场树和现场配置未改，物理验收 NOT_RUN。
- 详见 `docs/evidence/20261213_eight_carton/README.md`。

- **隔远够不着。** 第二层顶吸受臂长限制（TCP 离 J1 轴最多约 0.54 m），与大臂门无关。
  - 顶吸接近终点改为离顶面 2 cm（`contact_search.top_contact.precontact_m`）。
  - 这样底座沿 -X 移 0.13–0.15 m，两箱都有 4–6 个吸盘落在顶面上。
- **隔近脱不出。** 0.12–0.15 m 时只有顶层右箱出不来：
  - 直线外拉时 J5 到限位；
  - 缩短外拉后，转运线扫过第二层顶面；
  - 加大抬升也不行，除非翻肘。
- **解法。** 新开关 `detach_side_step.lift_m`（默认关）：右箱先竖直抬 3 cm，越过下层顶面，再向 -Y 横移 14 cm 到中箱腾出的空位，最后外拉。
  - 三段直线用圆角接起来，中途不停。
  - 抬起后，下层顶面那块邻接接触面按普通障碍物审计，间隙 1.5 mm（另一块支撑块仍按 12-07 "与支撑体碰撞只记录"放行，未改）。
- **结果。** 变体 `single_carton.field_obsR_20261213_eight_single.json`，底座 -X 0.15 m，8 箱全部规划出来：
  - 顶层正吸 3/3；
  - 第二层顶吸 2/2，6 个吸盘；
  - 底层顶吸 3/3，9 / 9 / 6 个吸盘。
- **容差。** 同一配置在 0.13 / 0.17 m 也是 8/8；0.13 m 时第二层 1 号箱只剩 4 个吸盘，保持力检查（只记录）判为不够。
- **前提。** 右箱横移要求中箱和左箱都已取走。三维查看器：`docs/evidence/20261213_eight_carton/view.sh`。

2026-12-14（用户"生成现场树，做真机测试"）：现场树 `/home/jd/eco65-field/20261214-8901493`（提交 8901493，未推送，dev21，ROS 域 42），
`start.sh` 已指向它；配置检查、界面冒烟检查通过。前提是箱堆相对整机近 0.15 m（箱堆正面到 J1 轴约 0.51 m）。离线重放没模拟近距离
下的相机视野：估算顶层左箱左边、第二层正面下部会出画，底层正面和顶面前棱都在画面下方，见
`docs/evidence/20261213_eight_carton/README.md`。真机验收仍为 NOT_RUN。

2026-12-14 晚（用户"修好左箱这个临箱识别缺口，然后再真机测一遍"）：作业 3e664f7c 第 3 轮中层左箱在原位就被右箱接缝点云挡住——
那块是右箱的贴邻块，静止重叠切块后高出左箱顶面的一段退回成 observed，12-10 的脱垛段临箱放行没认出它。修复（1487ad1）：
payload_neighbour_contact 打开时，这类从别的箱子贴邻块切出的顶面以上部分保留 adjacent_contact 与原绑定，只在脱垛段放行；
其它规则不变。离线重放那一帧：左箱直线外拉规划成功，左箱取走后右箱"抬起+横移进空位+外拉"规划成功。真机验收仍为 NOT_RUN。

2026-12-14 晚（用户"目前都在没有开真空泵的条件下来测试运动规划，所以把'三轮吸附未确认而停止'的条件去掉"）：作业 f496bca5 顶层
和第二层规划、执行都通过，第 3 轮后连续 3 轮吸附未确认（泵未开）作业结束，底层没轮到。新开关 `continuous_job.grip_failed_streak`
（不写 = 不变）：连续吸附未确认不再结束作业，每个走完流程的轮次都计入"开始作业"的箱数。变体
`single_carton.field_obsR_20261214_eight_nostop.json`。真机验收仍为 NOT_RUN。

## 2026-12-14 相机由 D435i 换成一台奥比中光 Gemini 335L

用户 2026-12-14 要求"把当前工程的相机由d435i换成奥比中光 gemini 335L"，选定一台直接替换、装在 D435i 原位置、848×480@30；
同日晚答复"相机碰撞盒照旧，标定要重新做，两台相机都没问题，改完后生成现场树，接入相机测试"。
- 分支 `feat/eco65-gemini335l-single-20261214`（合入八箱线到 491d4bb）；真机验收 NOT_RUN。
- 详见 `docs/evidence/20261214_gemini335l_single/README.md`。

- **开关。** `camera.model`：不写时是 D435i，代码路径不变；写 GEMINI_335L 时要配序列号、分辨率、帧率、对齐、去畸变和依据。
  单箱、连续作业两个入口都按配置建相机。
- **外参跟着相机走。** 标定面板把相机序列号记进外参文件；Gemini 的外参序列号不符就不让规划。"写入配置"生成的配置同时写入
  这台相机的序列号；设备文件里的空序列号不再覆盖它。存过的标定板（现场 AprilGrid）直接列在面板里。
- **标定要重新做。** D435i 的临时外参修正（15 mm、42 mm）不再使用。
- **碰撞模型（照旧）。** 相机体换成 Gemini 335L 外形盒子，并包住原相机体包络，四周加 10 mm，共 144×62×88 mm。
- **离线重放。** 最终盒子、底座 -X 0.15 m：八箱 8/8 规划成功。
- **现场树。** `/home/jd/eco65-field/20261214-a54b14b`，配置 `single_carton.field_obsR_20261214_eight_norecheck_gemini335l.json`
  （= 20261214-491d4bb 的 eight_norecheck 只换相机），`start.sh` 已指向它。标定前界面和设备照常、规划被拦住；标定通过后点
  "写入配置"再启动，`start-field.sh` 自动用那份配置。换回 D435i：`bash /home/jd/eco65-field/20261214-491d4bb/start-field.sh`。
- **没评估。** 检测、几何阈值仍按 D435i，Gemini 帧上的表现没评估。

## 2026-12-14 夜 取消箱间复核、"规划不出"后保留常驻进程池、无深度检测按工作空间外、放宽取帧停稳判据

用户 2026-12-14："一是取消箱间复核 … 三是一次正常的"规划不出"之后保留常驻进程池，四是D按你的意见改"，以及""关节在 0.55 s 内的变化不超过
0.02°"，这个阈值太严格了，要放宽"。新变体 `single_carton.field_obsR_20261214_eight_norecheck.json` = `_eight_nostop` + 四个开关：

- `continuous_job.batch.between_carton_recheck` OFF_START_FROM_LIVE_JOINTS：批内下一箱（含吸附失败后）不拍复核帧，起点按实时关节
  （0.02° 内照原计划；停稳且 0.5° 内从实时关节重规划接近段；否则这一批结束）。
- `resident_pool_after_no_plan` KEPT_FOR_THE_NEXT_TASK：没有计划（ValueError / 预算用完）的规划任务把常驻进程池还给规划器；取消、
  规划器关闭、主进程退出仍关闭。
- `geometry.no_depth_detection_policy` RING_DEPTH_OUTSIDE_WORKSPACE_IS_OUTSIDE（8 px、至少 20 点）：掩码无有效深度、外圈有效点全在
  工作空间外的检测按工作空间外忽略（帧 930c593e det 4；离线回放第四层第一箱 PLAN_READY）。
- `stationary_rule` RELAXED_POSITION_RANGE 0.1°：取帧停稳的位置范围 0.02° → 0.1°；执行起点容差 0.02°、硬上限 0.5° 不变，执行前先按
  实时关节判断起点。
- 第三层右箱规划慢（只分析，未改）：那一帧被吸顶面的包络外边界比拟合平面高 5.45 mm（下一帧 5.07 mm），吸盘刚性芯对目标箱 1.25 mm
  （要 1.5 mm），所有能封住的顶吸位置都卡在接触终态；离线推近 3 / 5 / 7 cm 仍规划不出。根因不是摆放。

证据 `docs/evidence/20261214_norecheck_pool_nodepth/README.md`。测试：新增 19 个通过；相关 14 个文件 319 通过、3 个失败同 HEAD。
物理验收 NOT_RUN。

## 2026-12-15 改绑后的被吸面：掩码边缘带和零散点不再抬高整个面的包络

用户 2026-12-15："一是"第三层右箱的箱顶后边缘有十几个点高出顶面约 4 mm，整个顶面的包络跟着抬高到平面上方 5.45 mm"，这个处理明显是因
小失大，不合理，要改"，并问"把箱子拉得再近一点能有利于顶吸，但不利于正吸？"（只分析）。

- 新开关 `grip_face_policy.rebound_face_envelope {mode: EDGE_BAND_AND_ISOLATED_SAMPLES_DO_NOT_RAISE, edge_band_px 7,
  coherent_pixels 30, basis}`（不写 = 不变）：抓取面策略改绑的那个面（正面改顶面、顶面改正面），包络外边界保持"平面 + 3 mm 噪声余量"；
  高出它的点，只有离掩码边缘超过 7 像素、并且连成至少 30 像素一团的，才把外边界抬到它们的最高点；其余只记录。7 px、30 px 是我选的值。
  箱体恢复直接绑定的面不变。
- 12-14 四帧改绑顶吸的箱子，外边界原来都在 5.07–5.45 mm（刚性芯 1.5 mm 的分界约 5.2 mm）；高出的点都在后边缘掩码最外 1–7 像素
  （相机在 0.556 m 高处斜看 0.29 m 的箱顶，边缘深度混了箱顶和后面的东西），另有顶面相对箱体坐标 0.6–0.9° 的倾斜（保留）。新规则下
  3.00 / 3.00 / 4.30 / 4.04 mm。
- 离线回放：bf8a51ea（现场预规划约 119 s 没结果的那一帧）新规则 PLAN_READY 11.9 s（旧：规划不出 71.8 s）；0476046d 计划不变；
  182f91af PLAN_READY 10.7 s。
- 拉近（只分析）：顶吸接触越近越好（推近 3–7 cm 吸盘 5–6 个 → 8–9 个），但顶吸的箱子先水平往机械臂方向拉出约 0.29 m，推近 7 cm 时
  被抓箱撞到大臂 link_2，bf8a51ea 规划不出；正吸越近越差（12-11 扫描）。第三层右箱不用调整摆放。
- 新变体 `single_carton.field_obsR_20261215_eight_topenv.json` = `_eight_norecheck` + 这个开关。没有建现场树。

证据 `docs/evidence/20261215_top_envelope/README.md`。物理验收 NOT_RUN。

## 2026-12-17 夜 顶吸按位置逐个预检、不跑配置释放点的带载检查、顶吸不做大臂门（离线）

用户 2026-12-17："顶吸做了大量用不到的计算，这个你准备怎么改"、"候选数量能否精简"、"开始改"，然后"顶吸时，关闭大臂门"。分支
`feat/eco65-top-lazy-screen-20261217`（在 6710c78 之上）；三项都是显式开关，不写 = 不变；没有原生改动（dev23）；现场树不变。

- `top_grip_screening`：顶吸候选按生成顺序预检，前 max_placements 个有通过候选的 TCP 位置一确定，其余顶吸候选不再启动、在跑的
  取消（不算失败）；正吸候选全部预检；保留的行与全部预检后相同。记录 `<箱>-top-grip-screening.json`。
- `configured_release_point_screen`：观测 / 释放分开的结构下，预检里配置释放点的带载终态检查只写记录、不否决，开关打开就不发这个
  请求（`*-not-run.json`）；每个候选的释放点照旧在区域里逐点检查。
- `top_grip_upper_arm_gate`（准则改动）：顶吸候选不做大臂门（预检接近分支和位姿目标接近都不删 / 不否决，只记录本会删掉的）；
  姿态排序、朝向门、腕部门、碰撞、关节限位和正吸的大臂门都不变。
- 新变体 `single_carton.field_obsR_20261217_top_lazy_nogate*` = `_clipped_right*` + 这三项。没有建现场树。
- 离线重放：6 个规划成功的现场任务计划逐点相同，批首规划 31.8 / 21.1 / 18.6 / 22.8 / 16.7 s → 18.2 / 15.0 / 11.4 / 17.6 /
  14.6 s，原生请求约减半；80° 门下不做门时 5 个任务（含第 5 层右箱 dbfe6e96）计划不变；420b3d54 在 60° 门下规划不出，80° 或
  不做门都能规划。

证据 `docs/evidence/20261217_top_lazy_screen/README.md`。物理验收 NOT_RUN。

## 2026-12-18 回顾遗留的第 2、3、5 条：顶面未测出箱不外推、批内预规划提前结束、释放点有序窗口（离线）

用户 2026-12-17："明天凌晨0点30分，开始改'回顾中发现、还没有任何会话做的事'，去改这里面的2、3、5这3条"。分支
`feat/eco65-top-lazy-screen-20261217`（在 ff2b4dc6 之上）；三项都是显式开关，不写 = 不变；没有原生改动（dev23）；现场树不变。
第 1 条（ccd5557e 停机"机器人数据过期"）和第 4 条（宽带重试原因没记录）没有做。

- 第 2 条 `continuous_job.target_order.unresolved_top_face`：只看到顶面（法向离竖直 ≤ 45°）的未测出箱，在"上面压着箱"判定、
  层线横向跨度和批内队列里只用这个面自己的足迹，不再沿法向的水平噪声外推 0.40 m。209 帧里 8 帧有变化，没有哪只箱"能不能抓"
  因此改变；75f00297 第 2 轮停机帧仍是 NO_ELIGIBLE_TARGET（箱 2 的包络足迹不外推也重叠 2.4 cm）。
- 第 3 条 `continuous_job.batch.preplan_early_end`：批内预规划剩余原生时间不够一次 OMPL 后备（现场 5 s）时，不再开始新目标、
  新预检、新候选规划链；已开始的照常做完，没开始的记为"后备未启动"（未搜索，不是无解）。现场 34 次成功的预规划一次也不受影响；
  ccd5557e 的 7fd5f2c3 约早 2.5 s 结束（释放位空等约 9.5 s → 约 7 s，剩下的是换顶面后的顶吸搜索本身）。
- 第 5 条 `release_region_point_dispatch IN_ORDER_WINDOW`：释放点不再按"每批 3 个、等最慢的"筛，而是客户端一空就筛下一个点、
  结果仍按顺序使用；批边界、回程线复用标志、释放侧缓存写入都按原来的批重现（缓存写入先放在每个点自己的视图里，用到才提交），
  结果、选中点、计划和失败原因与按批相同。ec31040a 第 5 层左箱：188 个点 26.7 s，其中 47 条约 1 s 的转运直线。
  前 `batches_first` 批（默认 4 批，即前 12 个点）仍一批一批筛：一开始就提前筛，2–13 个点的短筛选反而慢 0.3–0.8 s（抢 CPU、
  取消要约 0.3 s 才回复）。7 份现场记录（2–176 个点）离线重放，关 / 开的结果每次都相同；默认设置下 19–176 个点的筛选少
  0.1–0.5 s，12 个点以内不变。收益远小于预估：这些记录里按批本来就没怎么等（805b8a97 的 176 个点，转运直线都约 0.25 s），三个筛选同时跑又会互相拖慢；
  188 点那次离线复现不了（这只箱在第 2 个释放点就通过）。
- 新变体 `single_carton.field_obsR_20261218_order_preplan_window*` = `_top_lazy_nogate*` + 这三项。没有建现场树。

证据 `docs/evidence/20261218_unresolved_top_face/`、`docs/evidence/20261218_preplan_early_end/`、
`docs/evidence/20261218_region_point_window/`。物理验收 NOT_RUN。
## 2026-12-17 夜 碰撞许可对只在原生端推导一次

用户 2026-12-17 在规划耗时调查第三项（每个原生请求都带整份 `allowed_pairs`，约 0.58 MB JSON）之后问："“Python、C++ 两边各自推导、必须一致”这条有必要吗，能否只推导一次"，随后答"按此方案做"。

- 新开关 `allowed_pairs_derivation {mode: NATIVE_FROM_SPEC, basis}`（不写 = 不变，只用于 PYTHON 流程）：请求里不再带 `allowed_pairs`，改带 `allowed_pairs_source: NATIVE_FROM_SPEC`；原生工作进程（能力 `allowed_pairs_native_v1`，`install/moveit-dev24`）在入口用原来核对列表的同一段规则推导，写回请求，后面的碰撞矩阵、缓存和检查不变。带了列表的请求仍逐项比对。碰撞许可、间隙、检查都不变，去掉的只是 Python 与 C++ 的列表比对。
- 现场 8 个出计划任务，确定性模式各重放两轮（先关后开、先开后关）：计划数组逐位相同，计划 JSON、候选和失败记录相同；每箱 JSON 记录 42–279 MB → 24–61 MB；两轮平均 8 箱规划合计 168.4 s → 133.1 s，顶吸每箱省 3–9 s，正吸 0–1.7 s（同机另有会话在重放，计时只作参考）。
- 新变体 `single_carton.field_obsR_20261217_native_pairs*.json` = `_clipped_right` + 这个开关（生成脚本在证据目录）。没有建现场树。

证据 `docs/evidence/20261217_native_pairs/README.md`。物理验收 NOT_RUN。
## 2026-12-16 剪叉升降接进现场界面（操作员点击升降，规划按板子报的高度）

用户 2026-12-16："……剪叉升降的嵌入式程序已经写好，烧到了电路板中（真空控制程序也在其中），你根据我发给你的控制命令word文档，把剪叉升降
集成到现场树中"。

- 与真空共用主控板串口（`lift_control`，不写 = 没有升降）：发 0x81 目标高度、0x82 停止、0x83 查询、0x85 故障复位；皮带指令和 0x87 不发。
  连上后先收到文档格式的 0x83 应答，才允许发会动的指令（旧固件同码不同义）。
- 界面"剪叉升降…"：目标高度 30–835 mm，确认一次才动；停止按钮、Esc 都会停升降。作业不会自己升降。
- 第一次使用先标高度：量底板底到顶板上表面的整体高度，保存后重启界面。没标之前不能规划。
- 升降在动或状态不明时，观测、规划、机械臂、阀门都不启动；机械臂在动或可能持箱时不能升降。高度变了，观测和计划作废。
- 变体 `single_carton.field_obsR_20261216_eight_lift.json` / `_gemini335l.json`。离线回放：参考高度 300 mm 下轨迹与 `_eight_far` 逐点相同。
- 没做：没接真板子；没测升降实际速度；抓放过程中的自动升降不在范围内。

现场树 `/home/jd/eco65-field/20261216-ce0cc43`（start.sh 指向它；`--no-lift` 用 12-15 的配置）。
证据 `docs/evidence/20261216_lift_field/README.md`。物理验收 NOT_RUN。

## 2026-12-16 晚 第三层规划不出来：顶吸多拉出一些、坏线路先粗查、每箱分时间

用户 2026-12-16 "真机跑了一次……二是第三层没规划出来" → "先只修第三层"（作业 587bd756 第 4 轮：左箱用完 90 s，右箱没开始）。

- `contact_search.top_contact.detach.outward_clearance_m [0.12, 0.06]`：顶吸箱先多拉出 12 cm，不行再用原来的 6 cm。
- `transfer_line_coarse_check {states: 24}`：从第二个释放点起，转运线先查 24 个状态再做完整检查；判据和结论不变。
- `target_time_share`：除最后一箱外，每箱最多用"剩余时间 ÷ 剩余箱数"；用完记"没搜完"，接着算下一箱（所以可能先抓右箱）。
- 三项都是显式开关，不写就和原来一样。没改 C++、判据、间隙和速度。变体 `single_carton.field_obsR_20261216_third_layer*.json`。
- 离线重放同一画面：左箱 79.6 s → 22.8 s，右箱单独 29.4 s，都出计划；12-14 / 12-15 的第三层左箱 17.0 / 12.6 s。

证据 `docs/evidence/20261216_third_layer/README.md`。没有建现场树。物理验收 NOT_RUN。

## 2026-12-17 晚 剪叉升降合到最新现场线

用户 "当前工程有一个接入剪叉升降，放横带的分支，我准备真机实测" → "合到最新建新树"。分支 `feat/eco65-lift-latest-20261217`
= af5a089 + 剪叉升降 + 停止标志修复 + 第三层修复；配置 `single_carton.field_obsR_20261217_lift_latest*.json`；现场树
`/home/jd/eco65-field/20261217-d9ae20c`（`--no-lift` 用 layout_lip）。升降高度只在板子读数 35 mm 附近可信（固件 1.5 倍待改）。
证据 `docs/evidence/20261217_lift_latest/README.md`。没跑离线重放；物理验收 NOT_RUN。

## 2026-12-19 · 离线分层抓取与横带升降

从集成版本 `ed7b5b3c` 新增默认关闭的离线模式 `layered_pick.mode=OFFLINE_LAYERED_PICK`。现场任务管理器拒绝这一模式。原现场配置、启动方式和手动升降联锁不变。分界用换面前实测箱顶 330 mm，等号属于上层。上层只正吸放纵带，中下层先两次顶吸再一次正吸，共用三个横带点。升降准备在接近之前完成。按反馈重建带高、落点和碰撞世界，超过模拟上限仍放横带，目标间隙保持 50 mm。

四个作业的 22 个冻结目标中，集成基线通过 20 个，分层模式通过 10 个。上层 8/8，中下层 2/14。变高前有 9 个扫掠阻断。模拟板卡的标定和限位不能用于实物。没有连接设备、现场部署或物理验收，`NOT_RUN`。参阅[复现、测试与回退](evidence/20261219_layered/README.md)和[逐箱记录](evidence/20261219_layered/cartons.md)。

## 2026-12-22 顶吸备用候选、连续抓取提前规划、落点由人清空

用户 "一是顶吸可以多加一个候选……二是要解决连续抓取"、"落点由人清空，算法不用考虑"。新增选项默认关闭，合用的一组见
`docs/evidence/20261222_successor/options.json`。五次现场失败的接续按最终配置各重放两轮，全部在 20 s 内完成（8.6–18.3 s）。
开启 `landing_cleared_by_operator` 后程序不防护落点上的箱子和人手，且不再等 3 s。右箱 7746c004 仍规划不出。
现场树 `/home/jd/eco65-field/20261222-39fb1ee`，start.sh 已指向它。物理验收 NOT_RUN。

## 2026-12-22 正面与顶面不垂直的箱子

用户 "改并离线验证"。第三层左箱两面夹角偏 1.65°，被误判为混入邻箱。新增默认关闭的 `geometry.nonperpendicular_faces_policy`，
容差和 90 % 要求不变。352 帧对比见 `docs/evidence/20261222_nonperpendicular/README.md`。第三层左右箱仍规划不出。物理验收 NOT_RUN。

## 2026-12-22 第三层规划不出来的原因；失败原因进三维查看器

箱堆比当天成功时近了 33–40 mm，顶吸外拉时大臂碰吸具、肩部碰箱。离线退 35 mm 两箱都能规划，退 20 mm 只有左箱能。
查看失败原因：`bash tools/view_failures.sh`（只读）。先 Z 后 X 在第三层还没规划成功，没有放进配置。
证据 `docs/evidence/20261222_third_layer_viewer/README.md`。物理验收 NOT_RUN。

## 2026-12-22 三维查看器：同一作业的离线补测也能看

- 作业 e6d6f041 第 2 轮的两箱（箱顶约 0.24 m）没有完整计划。离线补测 10 次（每箱 5 种：原位置重算、只试正吸、箱堆退远 20 / 35 mm、先抬 25 mm 再外拉）都是 NO_PLAN，现在列在该作业的轮次后面，标明“离线补测”，机械臂没有动。
- 索引文件是补测目录里的 `attempts.json`（作业号、轮次、目录、箱号、说明）。只有作业号一致才显示；观测编号对不上就报错。默认在 `outputs/field-candidate/*/` 下找，也可用 `--attempts` 指定。
- 同时修正：被时间截断的检查不再写成“离太近”；“先抬再拉”分抬升段、外拉段；支撑体不再误写成被抓箱自己；只搜了另一吸面的记录能读出来；放箱点被否的两类原因（沿途离横带太近、没有放箱姿态）有自己的线路。
- 只改显示，规划和检查没有改。物理验收仍为 NOT_RUN。

## 2026-12-22 平放的小箱被认成大箱；失败时少做无用搜索

作业 e6d6f041 两箱（高 107–109 mm）被认成竖放的 233 mm 大箱，落点间隙算成 0，规划不出。新增默认关闭的 `carton_types.support_bound_match`：
已选箱型明显高于支撑面到箱顶的距离时重选；支撑箱可能挡在前面时不改。309 帧历史记录只有这两箱改变，离线重放都能规划（16.4 / 14.2 s）。
同时并入默认关闭的 `planning_early_stop`：够不着的终点不规划，没有逆解不做避让搜索，关节目标的搜索预算改为 1 s。
证据 `docs/evidence/20261222_carton_type_support/README.md`。物理验收 NOT_RUN。

## 2026-12-23 侧边箱误判“拉不出来”；外拉时不再限制碰邻箱

作业 cd34177f 有 5 轮先在侧边箱上白花约 25 s：程序把与邻箱之间的面设到了箱子前面。新增默认关闭的
`adjacent_contact_policy.shared_lower_side`（面设在两箱真正分开的一侧）和 `payload_neighbour_contact` 的 NO_LIMIT 模式
（外拉段被抓箱碰邻箱只记录，没有距离条件和 0.4 mm 限值）。压进下方支撑箱原来就只记录。6 轮离线重放都一次成功，10.6–12.4 s。
机械臂和吸盘的碰撞检查不变。证据 `docs/evidence/20261223_neighbour_contact/README.md`。物理验收 NOT_RUN。

## 2026-12-23 箱高多算了下层箱、顶吸恢复大臂门（离线）

作业 5d3df01b 第 4 轮两箱都没有计划。两箱正面与下层箱齐平且贴图像底边，箱高测成 205 / 230 mm（实际 168）。0 号箱因此没有匹配箱型，1 号箱的正确构型在转运段被虚高的箱体挡住，随后才搜到大臂离竖直 92° 的第二个逆解。

三处缺省关闭的改动：贴图像边的箱子也按箱型厚度切断；顶吸可恢复 80° 大臂门；箱型加 233×133×168。原位置离线两箱均规划成功，四轮 8 个目标都通过，26 个历史帧无意外变化。查看器补上层准备排除、够不着和关节限位的原因。见[证据](evidence/20261223_front_over_lower_carton/README.md)。物理验收 `NOT_RUN`。

## 2026-12-23 箱子看不全时按箱型补高度；被抓箱与剪叉、横带的重叠豁免（离线）

作业 aa31c423 第四层三箱（210×138×113 mm）没有搜索就被排除。正面被图像底边截断，只看到 35 / 67 / 95 mm，两箱误认成 233×168×133，放箱高度也按看到的高度算；另有两箱的包络与 CAD 横带重叠 12–18 mm。

两处缺省关闭的改动：顶面两条边对上箱型且高度唯一时，箱高取箱型高度；抓取前静止检查和脱垛段里，被抓箱与剪叉、横带的重叠只记录。机械臂和吸具的检查不变，需要原生 dev30。原位置离线三箱均规划成功，第三层两箱仍可规划。见[证据](evidence/20261223_partly_seen_carton/README.md)。物理验收 `NOT_RUN`。

## 2026-12-23 合并轮廓按顶面高度拆开；空手返回绕行；查看器写明为何没连续抓取（离线）

作业 9a2843e6、9e6135f5、cb22a3de 停在同一种画面：四层右箱和旁边低 12 cm 的五层箱被认成一个轮廓。另有一次提前规划因空手返回离侧板 1.497 mm（要求 1.5 mm）被拒，重复试外拉方式用完 20 s。

两处缺省关闭的改动：`stacked_mask_split.top_steps` 按顶面高度拆轮廓；`layered_pick.empty_return_via` 在返回直线被拒时经一个中间点返回，间隙要求不变，同一放箱姿态不重复检查。离线重放三处停机帧和那次提前规划都成功（10.1–15.2 s）。查看器的箱子列表新增“没接上”，说明两轮之间为何没有连续抓取。见[证据](evidence/20261223_merged_mask_and_empty_return/README.md)。物理验收 `NOT_RUN`。

## 2026-12-23 第四层左箱：箱底外扩长到下层箱；下一箱规划稍晚时等待（离线）

作业 8cca53b0 停在第四层左箱。箱体包络沿齐平的正面长到了下层箱上，箱底比实测低 61 mm，没有搜索就被拒绝。

两处缺省关闭的改动：两条边都对上箱型时，外扩不能越过箱型边界；放箱后下一箱还在规划时，在放箱位最多等到那次规划的 20 s 时限。离线重放本次停机的箱子和 4d0a8b0f 第 8 轮的箱子都成功。启动脚本还要限制 OpenBLAS 线程数。证据 `docs/evidence/20261223_surface_growth_and_late_plan/README.md`。物理验收 NOT_RUN。
