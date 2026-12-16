# ECO65 相机外参标定（独立工具）

这是工作台"坐标、TCP 与场景"标签页里的"相机外参重新标定（基于 TCP）"面板，单独提取出来的版本。
它求的是相机相对 link_1 的位姿 `T_link1_camera_optical`。整个目录可以单独复制到别的机器上用，不依赖主工程的 `unloading_sim`。
Linux 和 Windows 10/11（x64）用的是同一份代码。

**只读**：程序只读相机图像（D435i，或者可选的奥比中光 Gemini 335L），以及机械臂的关节角。
RealMan SDK 只开放建立连接、读当前状态、断开这三个调用。程序不会让机械臂运动，也不会写阀门，机械臂用示教器点动。

## 运行（Linux）

```bash
./run.sh
```

也可以用 `./start-calibration.sh`：先检查机械臂网络（网线信号、网络配置、端口）并说明结果，再打开同一个工具；`--check` 只检查不打开。

- 解释器：默认用主工程的 `../../.venv-workbench/bin/python`。复制到别处后，可以用 `PY=/path/to/python ./run.sh` 指定，
  也可以 `pip install -e .[devices]` 安装依赖：numpy、scipy、opencv-python（需要 ≥4.8，带 aruco/AprilTag）、pillow、
  pyrealsense2、pyorbbecsdk2、Robotic_Arm 1.1.7。
- 窗口打开后，先在"相机"里选 D435i 或 Gemini 335L，点"打开相机"，再点"连接（只读关节）"。
  如果配置里写了 `"auto_connect": true`，打开窗口时会自动连接这两个设备。
- **工作台界面开着时，不要运行本工具**：相机同一时间只能被一个程序占用，工作台也占着机械臂的连接。
- 本工具不会去恢复 NetworkManager 的网口配置。工作台平时会自动拉起 `ECO65-robot-eno1`；单独运行本工具时，如果连不上
  192.168.1.19，先执行 `nmcli connection up ECO65-robot-eno1`。
- `./run.sh --ui-smoke`：不连设备，打开窗口 1 秒后自动关掉，用来检查能否正常启动。
- 重新求解一个已保存的会话，不需要连设备：

```bash
../../.venv-workbench/bin/python -m eco65_calib.solve <会话目录> --reference config/reference_extrinsics.json
```

## 运行（Windows 10/11 x64）

1. 安装 Python 3.10 x64（python.org 的安装包，勾选 tcl/tk 和 py launcher）。现场 PC 用的也是 3.10。
2. 双击 `windows\install.bat`：创建 `.venv`，按 `requirements-windows.txt` 安装依赖（要联网），然后跑一遍测试。
3. 双击 `run.bat` 启动。其余操作和 Linux 一样。
4. 需要拷到没有 Python 的电脑上时，运行 `windows\build_exe.bat`（PyInstaller，生成一个文件夹）。
   把整个 `dist\ECO65Calibration\` 文件夹拷过去，运行里面的 `ECO65Calibration.exe`；配置在同一文件夹的 `config\` 下，会话保存在 `outputs\` 下。

Windows 上要注意：

- 驱动：D435i 用 Windows 自带的 UVC 驱动即可。Gemini 335L 如果打不开或者没有深度流，按奥比中光 SDK 的说明运行一次
  `obsensor_metadata_win10.ps1`（以管理员身份运行，用来注册设备的元数据）。
- 网络：本机网卡的 IP 要和机械臂（192.168.1.19）在同一网段，并且网线接在这块网卡上。程序不会改网络设置。
- 依赖版本和现场 PC 一致。只有 pyorbbecsdk2 例外：它在 Windows 上最新只有 2.0.18（Linux 用的是 2.1.3）。
  本工具用到的接口在 2.0.18 里都有（已核对过 Windows 包里的接口名），但这个版本没有真机测过。
- 带中文的路径可以正常使用（图像读写已改成按字节读写，JSON 统一按 UTF-8 读写）。

## 相机

| 型号 | 默认流 | 说明 |
|---|---|---|
| D435i | 640×480@30 | 和工作台一样：BGR8 + Z16，深度对齐到彩色 |
| Gemini 335L | 848×480@30 | 和主工程 Gemini 分支（`feat/eco65-gemini335l-single-20261214` 的 `workbench/orbbec.py`）一样：同尺寸的彩色 + Y16 流，深度在主机上对齐到彩色（`align: HARDWARE` 时改在相机里对齐）；默认把彩色图和对齐后的深度按 SDK 给的畸变去畸变到同一个内参矩阵（`undistort: PINHOLE_REMAP`），这样标定用的针孔模型和 D435i 一样精确 |

- 每张照片都记下相机序列号。一个会话里混入不同相机拍的照片时，求解直接拒绝（`CALIBRATION_SESSION_MIXES_CAMERAS`）。
  结果文件里会写上 `camera_serial` 和 `camera_model`。
- 如果配置了 `field_config`，并且它是 Gemini 335L 的现场配置（`camera.model` 为 `GEMINI_335L`），生成的配置副本会填入这次标定所用相机的序列号；
  如果原配置里已经写了别的序列号，就拒绝生成。这和主工程的规则一样。
- `config/reference_extrinsics.json` 是 D435i 的外参。换成 Gemini 335L 后，"与当前外参相比"这一项只能作参考。
- Gemini SDK 的日志写在 `<record_root>/orbbec_sdk_log/`，不会在当前目录下生成 `Log/`。

## 操作步骤

和工作台里的面板完全一样，窗口右侧的文本框里会显示步骤（推荐用 TIP_TOUCH：尖端触碰角点，再转 J1 拍照）。
采集之前要先点"新建会话"。每次采集时，程序都会检查采集前后的关节角，变化不超过 0.02° 才保存。
会话保存在 `outputs/calibration/<会话 id>/` 下：`session.json`、`samples/`、`extrinsics.json` 或 `extrinsics.rejected.json`、`report.json`、`overlays/`。

## 配置 `config/calibration.json`

相对路径都以配置文件所在目录为基准。

| 键 | 含义 |
|---|---|
| `robot.host/port` | 控制器地址，现场是 192.168.1.19:8080 |
| `camera.model` | 窗口打开时默认选中的相机：`D435I` 或 `GEMINI_335L`（窗口里可以随时切换） |
| `camera.serial` | 相机序列号；空 = 只连了一台该型号的相机时自动选 |
| `camera.profiles` | 每种型号的分辨率和帧率 `[宽, 高, fps]`；旧配置里的 `camera.width/height/fps` 仍然有效，作用于 D435i |
| `camera.gemini.align` / `undistort` | `SOFTWARE`（默认）或 `HARDWARE`；`PINHOLE_REMAP`（默认）或 `NONE` |
| `joint_mapping` | 控制器关节角（度）到 URDF joint_1..6 的映射（从主工程 `configs/workbench/joint_mapping.json` 复制） |
| `installation` | 相机装在 link_1 上，以及吸具 TCP（从主工程 `outputs/workbench/installation.local.json` 复制） |
| `camera_extrinsics` | 当前现场用的 D435i 外参（复制自现场树 20261214-8901493 的 `extrinsics.user_accepted_20261130.json`），**只用来对比**新结果 |
| `board_files` | 额外的标定板 JSON；现在放了现场用过的 AprilGrid 5×5 · 80 mm · 间隙 24 mm |
| `record_root` | 会话保存的位置 |
| `field_config` | 可选，填工作台的现场配置路径。填了以后，"生成使用新外参的现场配置"会在这个配置旁边生成一份只改了外参的副本；不填就只给出外参文件的路径 |

## 和工作台里那个面板的区别

- 标定算法 `tcp_calibration.py` 是从工作台复制的，阈值、检查项和求解结果都没改。改动只有三处：
  - 图像读写改成按字节读写，这样在 Windows 上带中文的路径也能用，写出的 PNG 字节不变；
  - JSON 统一按 UTF-8 读写；
  - 加入主工程 Gemini 分支的相机序列号绑定（一个会话不混用相机，结果里写序列号）。
- 界面 `calibration_panel.py` 改了这几处：
  - `URDF_SHA` 改从本包读取；
  - 可以从 `board_files` 加载标定板；
  - 没有配 `field_config` 时，不生成配置副本；
  - 照片证据里记相机序列号和型号；
  - 等宽字体在 Windows 上改用 Consolas。
- 正运动学 `kinematics.py` 直接从同一份 URDF 计算（SHA-256 `08b33a05…` 会校验）。公式和工作台的 `CoordinateModel` 一致，
  在 200 个随机关节角下结果逐位相同（`tests/test_standalone_kinematics.py`）。
- 设备层 `devices.py` 和 `orbbec.py` 是精简版，后台不断刷新最新一帧和最新关节角。关闭相机、断开机械臂或关窗口时，会先等后台线程结束再退出；
  否则 SDK 的线程还在运行时退出，进程会崩溃（2026-12-15 修复）。
- 和"当前外参"对比时，用的是外参**文件本身**的矩阵。工作台在对比前会先叠加现场临时修正
  （`camera_extrinsics_field_correction`，沿相机水平朝向 15 mm、竖直 42 mm），所以两边显示的"与当前外参相比"会差这部分修正。

## 验证（2026-12-15）

- `tests/`：24 项全部通过（Linux，Python 3.10）。其中：
  - 从主工程搬过来的两组标定测试，以及正运动学逐位相同的测试；
  - 用假的 Orbbec SDK 测 Gemini 335L：去畸变、对齐方式、BGR 输入、多台或型号不符时的报错、没有所需分辨率时的报错；
  - 带中文路径的图像读写、一个会话混用两台相机时拒绝求解、配置解析。
- 现场会话 `20261130-141615-ab3b62` 分别用本工具和主工程代码重新求解：外参矩阵逐位相同，检查项完全相同，叠加图的 PNG 字节也相同。
  这个会话本身就没有通过检查，和当时现场的结论一样。
- 接上真实 D435i：能打开、能出帧；关闭和退出都正常（修复前退出时会 `terminate called without an active exception`）。
- 窗口启动检查（`--ui-smoke`）通过，切换相机型号后按钮上的分辨率跟着变。
- **没有测过的**：
  - Gemini 335L 真机（当时没接）；
  - Windows 实机：已确认所有依赖都有 Windows x64、Python 3.10 的安装包，但 bat 脚本和 exe 打包没有在 Windows 上跑过；
  - 真机采集（physical NOT_RUN）。
