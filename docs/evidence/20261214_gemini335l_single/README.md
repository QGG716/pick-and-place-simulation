# 2026-12-14 相机由 D435i 换成一台奥比中光 Gemini 335L

用户 2026-12-14："把当前工程的相机由d435i换成奥比中光 gemini 335L"。问答中选定：
- "一台，直接替换"；
- "D435i 原位置"（link_1 立杆上的同一个俯仰座）；
- "848×480@30"。

同日晚，用户对上一轮的待定项答复："相机碰撞盒照旧，标定要重新做，两台相机都没问题，改完后生成现场树，接入相机测试"。

分支 `feat/eco65-gemini335l-single-20261214`，从八箱现场线 `feat/eco65-eight-carton-20261213`（da9532a）拉出，后来合入了
八箱线到 491d4bb 为止的提交；工作树 `outputs/gemini-single-20261214`。双相机分支 `feat/eco65-dual-gemini335l` 仍未合并，
这里只拿了它的单相机适配器。没有改原生代码。真机验收 NOT_RUN。

## 结论

- **软件已能用一台 Gemini 335L 跑单箱、连续作业两个入口。** 新开关 `camera.model`，不写就是原来的 D435i，代码路径不变。
- **外参按相机序列号绑定。** 标定面板把相机序列号写进外参文件。配置里的外参文件不是这台 Gemini 标的，启动前检查就拒绝。
  所以 D435i 的外参不能拿来给 Gemini 用，换上后必须用标定面板重新标定（用户"标定要重新做"）。
- **碰撞模型的相机体已换，按用户"照旧"保留：** 原来的 XD500 相机 CAD（19 个零件）换成一个 144×62×88 mm 的盒子
  （Gemini 外形 124×29×27 mm + 原相机体包络 83×42×68 mm，四周各加 10 mm）。
- **最终盒子下八箱离线重放全部规划成功**（底座 -X 0.15 m）：顶层 3/3、第二层 2/2、底层 3/3；合入 491d4bb 后用现场树同一份代码和配置（eight_norecheck）再跑一遍，仍是 8/8。
- **现场树 `/home/jd/eco65-field/20261214-a54b14b`，`start.sh` 已指向它。** 配置 =
  现场树 20261214-491d4bb 的 `_eight_norecheck` 只换相机。序列号和外参留空，由现场标定一次填上：
  - 标定前：界面、相机、机械臂、真空照常连接，检测分割照常显示，规划被拦住（"缺少现场参数"）；
  - 标定通过后点"写入配置"，生成的配置同时写入外参和这台相机的序列号；重新启动时 `start-field.sh` 自动改用它。
- **还没做：** Gemini 没接上，相机实测没做；检测和几何恢复在 Gemini 帧上的表现没评估；真机验收 NOT_RUN。

## 一、软件改动

| 位置 | 改动 |
|---|---|
| `workbench/orbbec.py` | 双相机分支的 `Gemini335LObserver`，原样搬来。2026-12-07 在两台真机上验证过：软件对齐（SOFTWARE），彩色双线性、深度最近邻去畸变（PINHOLE_REMAP），抓帧失败即断开（`GEMINI335L_CAPTURE_FAILED`）。 |
| `requirements/eco65-orbbec.txt` | `pyorbbecsdk2==2.1.3`，带哈希，用 `--no-deps --require-hashes` 安装。现场用的 `.venv-workbench` 里已经装好。 |
| `single_carton/camera_model.py` | 新开关 `camera {model, serial, width, height, fps, align, undistort, basis}`。`model` 取 D435I（不写时的默认值）或 GEMINI_335L。Gemini 的检查：要有 basis、序列号非空、分辨率和帧率是整数、对齐和去畸变取值合法、外参文件里记的 `camera_serial` 等于配置的序列号。 |
| `single_carton/config.py` | 启动前的配置检查调用上面的检查。 |
| `single_carton/ui.py`、`continuous/ui.py` | 两个入口都按配置建相机（`camera_model.make_observer`）。 |
| `single_carton/live.py`、`workbench/ui.py` | 相机面板标题、设备地址、错误说明按实际相机显示（"Gemini 335L 相机"）。 |
| `single_carton/calibration_panel.py`、`tcp_calibration.py` | 标定照片记下相机序列号。一次标定混用两台相机时拒绝（`CALIBRATION_SESSION_MIXES_CAMERAS`），解出的外参写入 `camera_serial`。"写入配置"生成的配置同时写入这台 Gemini 的序列号（配置里已有别的序列号时拒绝，`CALIBRATION_CAMERA_SERIAL_DIFFERS_FROM_CONFIG`）。`<record_root>/calibration/boards/` 下存过的标定板直接列在面板里（现场 AprilGrid 5×5 80 mm 不用再从文件对话框载入）。 |
| `single_carton/config.py` 加载 | 设备文件 `stage1.local.json` 里的 `camera_serial`（现场是空串）原来会在加载时覆盖配置的序列号，标定后的配置仍会报"缺序列号"。现在对 Gemini 只在配置为空时用设备文件补，不覆盖；D435i 不变。 |

阈值没有改：检测阈值、几何恢复的各项阈值，以及立体阴影、RGB 颜色边界、平面残差等，都还是按 D435i 定的。
- 双相机分支 12-07 的实测里，Gemini 的无回波带同样在图像左侧，几何规则可以照用。
- 但 Gemini 下的漏检率、尺寸误差没有在现场帧上评估过。

## 二、碰撞模型的相机体

- 快照：`outputs/eco65_native/gemini335l_body_20261214`（outputs 不入库，用 `build_snapshot.sh` 重建）。
  - 来源是现场快照 `mast_pole_at_bar_end_20261125`。
  - 叠加的配置是 `configs/workcells/eco65_camera_body_gemini335l_v1.yaml`，新步骤 `eco65_camera_body_replace_v1`（`layout_installation.apply_camera_body_replace`，接入 `tools/remount_eco65_field_mast.py`）。
- 执行配置：`configs/workbench/controlled.gemini335l_body_20261214.json`，只把快照换成上面这个。
- 放置规则（实施者的做法，待用户确认），在模型的光学坐标系里：
  - Gemini 外形盒子放在原相机体的横向中心，底面贴原相机体底面，前面对齐原相机体前面；
  - 再取这个盒子和原相机体包络的并集；
  - 四周各加 `margin_m` 10 mm；
  - 这样做的原因：新相机在俯仰座上具体装在哪里没有实测，所以原相机体占过的地方都留着。
- 尺寸（光学坐标系，mm）：

  | | x（横向） | y（向下） | z（光轴） | 尺寸 |
  |---|---|---|---|---|
  | 原相机体（XD500，19 件） | -69.5 .. 13.5 | -19 .. 23 | -67.6 .. 0 | 83 × 42 × 68 |
  | 新盒子 | -100 .. 44 | -29 .. 33 | -77.6 .. 10 | 144 × 62 × 88 |

- 不变的部分：
  - 俯仰座、立杆、模型光学坐标系、现场外参都不变；
  - 机械臂本体与立杆组件之间的豁免不变（10-20 规定的那组）；
  - 吸具、吸盘、所搬箱子与相机之间的检查照旧。
- 附件数 341 → 323（19 个相机零件换成 1 个盒子）。其余附件 id 不变，由工具末尾的检查保证。

## 三、现场变体与现场树

`make_variants.py SOURCE OUT` 按源配置名生成两个变体（`<源>_gemini335l.json`、`<源>_gemini_body_analysis.json`）：

- 现场用 `<源>_gemini335l.json`：
  - `camera`：GEMINI_335L、848×480@30、SOFTWARE、PINHOLE_REMAP，序列号留空；
  - `camera_extrinsics` 留空；
  - 执行配置换成上面的新相机体；
  - D435i 的临时外参修正（沿相机朝向 15 mm、向上 42 mm，12-01 至 12-09 定的）不带过来：用户"标定要重新做"；
  - 其余全部不变。
  - `--check-config` 只剩两条：外参路径、序列号。界面照常打开（检查不阻止启动），规划被拦住。
- 离线用 `<源>_gemini_body_analysis.json`：源配置只换碰撞快照，相机仍是 D435i，用来重放已录的八箱帧。

现场树 `/home/jd/eco65-field/20261214-a54b14b`（`make_field_tree.sh a54b14b`，参考树默认 20261214-491d4bb）：

- 代码 = 提交 a54b14b；原生规划进程 `install/moveit-dev21`、ROS 域 42 不变；
- 软链接、`outputs/workbench` 的实文件（GPU 连接文件等）、标定目录照参考树拷贝，路径改写后核对过；
- 相机体快照从工作树拷入，逐文件哈希一致；
- 变体 `single_carton.field_obsR_20261214_eight_norecheck_gemini335l.json` 在树里由同一脚本重新生成，和工作树里的那份核对一致；
  和 `_eight_norecheck` 相比只改了 camera、外参、外参修正、执行配置和说明；
- `start-field.sh`：若有标定面板写出的 `<变体>.calib-<会话>.json`，用最新的那份并显示文件名，否则提示"还没有这台 Gemini 的标定配置"；
- `/home/jd/eco65-field/start.sh` 已指向这棵树；换回 D435i 用 `bash /home/jd/eco65-field/20261214-491d4bb/start-field.sh`。

树里做过的检查（都不连设备）：
- 配置检查：标定前只有外参、序列号两条；
- 用 D435i 外参文件加上序列号模拟一次"写入配置"：生成的配置检查为零条；
- 界面冒烟测试（`--ui-smoke`，xvfb）通过。

现场流程：
1. 换上 Gemini，只接一台（接两台会提示"多台 Gemini 335L，必须配置序列号"）。
2. 运行 `bash /home/jd/eco65-field/start.sh`，到"坐标与标定"页，标定板选"现场 AprilGrid 5×5 · 36h11 · 80 mm · 间隙 24 mm"，按面板步骤标定。
3. 标定通过后点"写入配置"，关掉界面，重新运行 `start.sh`，开头应显示"使用标定后生成的配置"。

## 四、离线重放

`run.sh NAME VARIANT LAYER D`。八箱的三组帧，底座 -X 0.15 m，nice 19，ROS 域 47，dev21。结果目录
`outputs/gemini-single-20261214/<NAME>/`（不入库）。

| 盒子 / 代码 | 顶层 | 第二层 | 底层 |
|---|---|---|---|
| 中间版本 144×49×88 mm，eight_single | 3/3（规划 3.9 / 6.0 / 6.0 s） | 2/2（11.3 / 13.7 s） | 未完成（现场界面启动，停掉） |
| 最终版本 144×62×88 mm，eight_nostop（合入 d4eb5bc） | 3/3（5.4 / 9.0 / 8.5 s） | 2/2（15.3 / 11.2 s） | 3/3（14.3 / 14.9 / 14.0 s） |
| 最终版本，eight_norecheck（合入 491d4bb） | 3/3（4.5 / 9.9 / 8.5 s） | 2/2（10.0 / 10.3 s） | 3/3（12.7 / 12.7 / 12.0 s） |

- 最终版本第一次跑顶层时 3 箱全是 `INPUT_CHANGED_REBUILD_PLAN`：回放期间我改了 `single_carton/*.py`，规划按设计拒绝。
  改完后重跑顶层，3/3。
- 12-13 八箱的原结果是顶层 3.8 / 5.9 / 5.7 s、第二层 14.5 / 14.3 s，同一个量级。

## 五、测试

- `tests/test_gemini335l_single_20261214.py` 21 项通过：
  - 假 SDK 下的适配器；
  - 不写 `camera.model` 时仍是 D435i；
  - Gemini 配置的每个非法取值；
  - 外参必须是这台 Gemini 标的；
  - 现场配置检查包含相机型号；
  - 两个入口建出配置的相机；
  - 面板名跟随设备；
  - 标定混用相机被拒；
  - 相机体替换的放置规则和附件替换；
  - "写入配置"带上序列号（不同序列号拒绝，D435i 不变）；
  - 设备文件不覆盖 Gemini 序列号；
  - 存过的标定板自动列出。
- 受影响的现有测试（连续作业、连续界面状态、抓帧反馈、live、观测、观测起点、常驻观测、单箱界面三组、TCP 标定、八箱线的
  两组新测试）连同上面共 144 项通过（xvfb）。
- `tests/test_eco65_layout_installation.py` 与 `test_single_carton_cup_body_passive.py` 共 20 项通过（要 `PYTHONPATH=tools`，原来就如此）。

## 六、相机实测

`camera_check.py CONFIG OUT [FRAMES]`：按现场配置打开相机（和界面同一个建相机函数），读 90 帧，记下序列号、固件、USB 链路、
内参、深度有效比例和各三分之一画面的中位深度、帧间隔，存 RGB 和深度图。不碰机械臂和阀门，不写相机设置；只能在没有工作台
窗口占着相机时运行。

2026-12-14 21:00 前没做：USB 上只有 D435i（8086:0b3a），Gemini 还没接上。换上后运行（现场界面关着时）：

```bash
cd /home/jd/eco65-field/20261214-a54b14b && PYTHONPATH=src .venv-workbench/bin/python docs/evidence/20261214_gemini335l_single/camera_check.py outputs/workbench/single_carton.field_obsR_20261214_eight_norecheck_gemini335l.json /home/jd/eco65-field/logs/gemini-check-$(date +%Y%m%d-%H%M%S)
```

## 七、没做的

- 检测和几何恢复在 Gemini 帧上的表现没评估（阈值仍是 D435i 的）。
- 用 Gemini 标定外参（要在现场用标定面板做）。
- 真机验收 NOT_RUN。
