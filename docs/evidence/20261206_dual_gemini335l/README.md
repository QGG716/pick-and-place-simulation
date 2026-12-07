# 2026-12-06 双 Gemini 335L 替换 D435i — 第一步（采集、标定、记录）

分支 `feat/eco65-dual-gemini335l`（自 `91f8d24`）。真机测试通过前不合并入主干
`feat/v0.6-eco65-ubuntu-real-integration`。物理验收 **NOT_RUN**。

## 用户决定（2026-12-06）

- "将本工程的相机由一个d435i改为两个奥比中光gemini 335L，改完先作为feat，真机测试没问题再合并入主分支"
- 安装：两台都装在 link_1 桅杆上，"两台合看箱堆，一上一下"
- 数据："箱子单相机测，只在两个相机视场重叠处做融合（目标和障碍都要融合）"
- 采集："848×480@30"（检测模型输入随之变为 848×480，用户自己的决定）
- 节奏："分两步上真机"：第一步采集、标定、界面、记录、碰撞模型，感知暂用主相机；第二步重叠区融合

## 第一步已实现

| 部分 | 内容 |
|---|---|
| 适配器 `workbench/orbbec.py` | `Gemini335LObserver`，与 `D435iObserver` 同接口、同 `RGBDFrame`。按名称识别 Gemini 335L（不匹配 335Le/335Lg）；两台同型号必须给序列号；只接受同尺寸彩色/Y16 配对，不回退分辨率；彩色优先 RGB→BGR→YUYV→MJPG；主机端 `AlignFilter` 对齐到彩色（`align: HARDWARE` 可选相机内 D2C）；`FULL_FRAME_REQUIRE` + 帧同步；帧号与设备时钟在对齐前读取；深度单位 = SDK 值 × 刻度(mm)/1000；畸变按名称换成 OpenCV 顺序 (k1,k2,p1,p2,k3[,k4..k6])；缓冲长度不符直接报错（不用 `np.resize`）；采集失败 `GEMINI335L_CAPTURE_FAILED` 并断开。不写任何发射器、曝光、预设、同步参数（与 D435i 相同，用 SDK 默认）。 |
| 去畸变 `undistort` | 必填，`PINHOLE_REMAP` 时彩色（双线性）与对齐深度（最近邻，不混深度值）用同一张表映射到同一内参的无畸变图像，帧报告 `model: none`，SDK 原值存为 `source_model/source_coeffs`。原因：批量重投影、标定残差、共面接缝等处按针孔计算，D435i 彩色流报零畸变所以精确，Gemini 不一定。`NONE` 保留 SDK 畸变。 |
| 配置 `single_carton/cameras.py` | 新增可选 `cameras`（缺省 = 原单 D435i 路径，逐字节不变）：`mode DUAL_GEMINI_335L`、`basis`、`perception PRIMARY_ONLY`（第一步只允许此值）、`primary`、两台 `devices`（id、model、UPPER/LOWER、serial、848/480/30、align、undistort）。主相机外参仍是顶层 `camera_extrinsics`（含字段修正），副相机写自己的 `camera_extrinsics`；加载时由主相机派生旧的 `camera` 项；设备文件可用 `camera_serials: {id: serial}` 覆盖。校验：序列号必填且不同、一上一下、主相机不得重复配外参、副相机外参必须存在。**每台相机的外参文件必须记录 `camera_serial` 且与该相机一致**——旧 D435i 外参不能拿给 Gemini 用。 |
| 后端 | 主相机仍是 worker `camera` / `backend.frame`；其余相机为 `camera:<id>` / `backend.frames[id]`。任一相机的连接变化都作废观测会话（与"相机故障停止当前循环"一致）。`device_state('camera')` 在双相机时只有两台都"数据有效"才有效（连续作业、界面都按此）；`worker_state()` 给单台状态。各相机按自己的配置自动启动，不回退。 |
| 冻结帧 `FreezeGate` | 双相机时，主相机帧通过后，副相机最新帧须用同样的判据通过（本会话、LIVE、彩色/深度配对可追溯、帧龄 ≤100 ms、与同一停稳窗口关节配对 ≤30 ms），否则继续等待（诊断"等待下相机本会话新 RGB-D"）。副相机没有外参时拒绝取帧（`FIELD_LINK1_CAMERA_CALIBRATION_REQUIRED:<id>`）。`Observation.secondary` 带副相机帧、q_capture、`T_world_camera`。 |
| 记录 | `observation.camera-<id>.json/.npz`、`pre_execute_observation.camera-<id>.*` 与主记录同目录；主 `observation.json` 只在双相机时多一个 `secondary_cameras` 列表（单相机记录键不变）。常驻观测诊断记录同样写。 |
| 界面 | 设备面板标题按型号（"Gemini 335L 相机"）；顶部状态与设备详情分"上相机/下相机"；新增"双相机"页签，上下两行各显示彩色与对齐深度（仅在页签可见时刷新，只显示）。 |
| 标定面板 | 双相机时可选"标定哪台相机"；会话绑定所选相机；每张照片的证据记录 `camera_serial`；求解结果写 `camera_serial`，混入两台相机的照片直接拒绝；"生成使用新外参的现场配置"按相机写顶层或该副相机的 `camera_extrinsics`。 |
| 入口 | 单箱与连续作业入口都按配置建相机组（`cameras.backend_cameras`）。 |

## 现场变体模板

[single_carton.field_dual_gemini335l_20261206.json](single_carton.field_dual_gemini335l_20261206.json)：由
`single_carton.field_obsR_software_gap_20261206.json`（91f8d24）只改 `cameras`、`camera`、`camera_extrinsics`。
序列号与两份外参留空，`--check-config` 列出这 4 项待填。**D435i 的标定和 2026-12-01 的临时外参修正（水平 10 mm、竖直 42 mm）没有带过来**，等用户决定。

## 验证

- 新增 `tests/test_dual_gemini335l_20261206.py` 18 项（假 pyorbbecsdk：选机/变体型号、配对、格式转换、深度单位与时钟、畸变顺序、去畸变不混深度、截断缓冲、失败断开；配置校验与外参序列号绑定；合成标定会话写序列号、混机拒绝；后端双相机监视与状态聚合；冻结等待副相机并写记录；单相机路径不变）。
- 受影响的已有测试：live、observation、capture_feedback、standing_observation、observation_start、tcp_camera_calibration、continuous_job、workbench_readonly 共 168 项通过；界面文件各自单独进程（single_carton_ui、ui_review、ui_field_20261126、controlled_read_ui、workbench_installation）41 项通过；配置/生命周期一批 152 项中 150 通过，`test_review_lifecycle.py` 两项截止时间测试在机器高负载（另一会话在跑重放计时）时失败、单独重跑 19/19 通过。
- 离线 `--check-config`（模板：仅 4 项待填；测试副本：无问题）与 `--ui-smoke` 通过；离线构建界面、注入合成帧，"双相机"页签与上下相机状态显示正常。

## SDK 安装（用户同意 "装吧"，2026-12-06）

- `.venv-workbench`（现场启动脚本用的环境）装了 `pyorbbecsdk2==2.1.3`（PyPI 2026-10-30 上传，cp310 manylinux 轮子，sha256 固定，`--no-deps --require-hashes`，见 `requirements/eco65-orbbec.txt`）。没有装它声明的 av、open3d、pygame、pynput，也没有降 numpy；`pip check` 因此会列出这几项和 numpy<2 的不符，属预期。
- 对照真实模块（SDK 内核 2.10.6）核对了适配器用到的全部类、方法和枚举，全部存在；numpy 2.2.6 下 pybind 数组返回正常（`OBExtrinsic.rot` 为 float32 3×3 ndarray）。
- 发现：SDK 创建上下文时会在当前工作目录建 `Log/`。适配器在创建上下文前调用 `Context.set_logger_to_file(WARNING, <record_root>/orbbec_sdk_log)`，工作树里不再出现日志目录（真实模块验证）。
- 本机未接奥比中光设备：真实模块枚举 0 台，适配器报 "未找到 Gemini 335L" 并保持未连接。`.venv` 与 `.venv-workbench-cuda` 未安装。

## 两台相机首次接入（2026-12-07，桌面，未上桅杆）

用户已按 SDK 自带规则装好 udev（`/etc/udev/rules.d/99-obsensor-libusb.rules`，与包内文件逐字节一致，0804 权限 0666）。两台都接在本机 USB 总线 004（5 Gbps）。用适配器本身（`Gemini335LObserver`，848×480@30，SOFTWARE 对齐，PINHOLE_REMAP）两台**同时**取流各 90 帧：

| 序列号 | USB 口 | 固件 | 连接 | 格式 | 帧间隔（设备钟） | 帧号缺口 | 彩色/深度配对 | 深度刻度 | 彩色畸变（SDK，Brown） | 去畸变最大位移 |
|---|---|---|---|---|---|---|---|---|---|---|
| CP2AA63000NG | 4-1 | 1.8.10 | USB3.2 | RGB + Y16 | 33.37 ms | 0 | ≤0.019 ms | 1 mm/单位 | k1 −0.0325, k2 0.0352, p1 −0.00053, p2 0.00024, k3 −0.0121 | 5.9 px（角点） |
| CP2AA630010R | 4-3 | 1.8.10 | USB3.2 | RGB + Y16 | 33.37 ms | 0 | ≤0.018 ms | 1 mm/单位 | k1 −0.0333, k2 0.0363, p1 −0.00025, p2 0.00003, k3 −0.0125 | 5.2 px（角点） |

- 848×480@30 两台都有（彩色 RGB、深度 Y16 同尺寸配对）；两台同总线同时取流无丢帧。
- **Gemini 335L 彩色流报非零畸变**（与 D435i 不同），角点约 5–6 px：`undistort: PINHOLE_REMAP` 有必要。
- 两台此时放在桌面上，图像里看不出哪台将装在上面；`cameras.devices[].serial` 的上/下分配等用户装上桅杆后确认，模板未填。
- `/dev/Gemini_335L` 是规则里的单一符号链接，两台时只指向其中一台；SDK 按 libusb 枚举，不用它。

## 未做 / 未验证

- **相机尚未装上桅杆**：真实取帧、对齐、畸变、设备时钟已在两台真机上验证（上节）；上/下序列号分配、外参标定、冻结帧与记录未在真机上跑。
- **碰撞模型未改**：快照里桅杆顶仍是 XD500 CAD 相机体，两台 Gemini 和支架未建模。**在建模之前，这套相机配置不得用于运动。** 需要用户提供安装位置（或支架图纸/STEP）。
- 感知阈值仍是 D435i 标定值（3 mm 深度噪声、立体阴影在图像左侧、6/14 px 膨胀带、0.1–3 m 量程、像素带按 640×480 标定），Gemini 335L（95 mm 基线、848×480）需要现场特征化；按规则不擅自改阈值。
- 第二步（重叠区融合）未开始。原生代码未改，未跑 `m710_clearance_test` 与原生组件检查；因另一会话在跑计时测量，未跑完整定向 pytest 集。
