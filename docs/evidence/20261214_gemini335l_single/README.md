# 2026-12-14 相机由 D435i 换成一台奥比中光 Gemini 335L

用户 2026-12-14："把当前工程的相机由d435i换成奥比中光 gemini 335L"。问答中选定：
- "一台，直接替换"；
- "D435i 原位置"（link_1 立杆上的同一个俯仰座）；
- "848×480@30"。

分支 `feat/eco65-gemini335l-single-20261214`，从八箱现场线 `feat/eco65-eight-carton-20261213`（da9532a）拉出，工作树
`outputs/gemini-single-20261214`。双相机分支 `feat/eco65-dual-gemini335l` 仍未合并，这里只拿了它的单相机适配器。
没有改原生代码，现场树和现场配置都没动。真机验收 NOT_RUN。

## 结论

- **软件已能用一台 Gemini 335L 跑单箱、连续作业两个入口。** 新开关 `camera.model`，不写就是原来的 D435i，代码路径不变。
- **外参按相机序列号绑定。** 标定面板把相机序列号写进外参文件。配置里的外参文件不是这台 Gemini 标的，启动前检查就拒绝。
  所以 D435i 的外参不能拿来给 Gemini 用，换上后必须用标定面板重新标定。
- **碰撞模型的相机体已换。** 原来的 XD500 相机 CAD（19 个零件）换成一个盒子：
  - 盒子按 Gemini 335L 外形 124×29×27 mm，同时包住原相机体的包络；
  - 四周再各加 10 mm；
  - 实际是 144×62×88 mm，原相机体包络是 83×42×68 mm。
- **新现场变体** `single_carton.field_obsR_20261214_eight_single_gemini335l.json`（由八箱现场变体生成）离线配置检查只剩两项，
  都要到现场才能填：
  - 相机序列号；
  - 这台相机自己的外参。
- **八箱离线重放（底座 -X 0.15 m）只做了一部分。** 用的是中间版本的盒子 144×49×88 mm（上下还没包住原相机体）：
  - 顶层 3/3 规划成功；
  - 第二层 2/2 规划成功；
  - 底层没跑完：现场界面启动后我把重放停了。
  - 最终盒子（144×62×88 mm）的重放还没跑，要等现场界面关掉。

## 一、软件改动

| 位置 | 改动 |
|---|---|
| `workbench/orbbec.py` | 双相机分支的 `Gemini335LObserver`，原样搬来。2026-12-07 在两台真机上验证过：软件对齐（SOFTWARE），彩色双线性、深度最近邻去畸变（PINHOLE_REMAP），抓帧失败即断开（`GEMINI335L_CAPTURE_FAILED`）。 |
| `requirements/eco65-orbbec.txt` | `pyorbbecsdk2==2.1.3`，带哈希，用 `--no-deps --require-hashes` 安装。现场用的 `.venv-workbench` 里已经装好。 |
| `single_carton/camera_model.py` | 新开关 `camera {model, serial, width, height, fps, align, undistort, basis}`。`model` 取 D435I（不写时的默认值）或 GEMINI_335L。Gemini 的检查：要有 basis、序列号非空、分辨率和帧率是整数、对齐和去畸变取值合法、外参文件里记的 `camera_serial` 等于配置的序列号。 |
| `single_carton/config.py` | 启动前的配置检查调用上面的检查。 |
| `single_carton/ui.py`、`continuous/ui.py` | 两个入口都按配置建相机（`camera_model.make_observer`）。 |
| `single_carton/live.py`、`workbench/ui.py` | 相机面板标题、设备地址、错误说明按实际相机显示（"Gemini 335L 相机"）。 |
| `single_carton/calibration_panel.py`、`tcp_calibration.py` | 标定照片记下相机序列号。一次标定混用两台相机时拒绝（`CALIBRATION_SESSION_MIXES_CAMERAS`），解出的外参写入 `camera_serial`。 |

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

## 三、现场变体

`make_variants.py` 由现场树 20261214-8901493 的 `single_carton.field_obsR_20261213_eight_single.json` 生成两个变体：

- `single_carton.field_obsR_20261214_eight_single_gemini335l.json`（现场用）：
  - `camera`：GEMINI_335L、848×480@30、SOFTWARE、PINHOLE_REMAP，序列号留空；
  - `camera_extrinsics` 留空；
  - 执行配置换成上面的新相机体；
  - D435i 的临时外参修正（12-09"沿水平朝向往远处移 15 mm"）不带过来，待用户决定；
  - 其余全部不变。
  - `--check-config` 的结果只剩两条：外参路径、序列号。
- `single_carton.field_obsR_20261214_eight_single_gemini_body_analysis.json`（只给离线用）：八箱现场变体只换碰撞快照，相机仍是 D435i，
  用来重放已录的八箱帧。

## 四、离线重放

`run.sh NAME VARIANT LAYER D`。八箱的三组帧，底座 -X 0.15 m，nice 19，ROS 域 47，dev21。

| 盒子 | 顶层 | 第二层 | 底层 |
|---|---|---|---|
| 中间版本 144×49×88 mm（y 只覆盖 Gemini 高度） | 3/3 PLAN_READY（规划 3.9 / 6.0 / 6.0 s） | 2/2 PLAN_READY（11.3 / 13.7 s） | 现场界面启动，停掉，未完成 |
| 最终版本 144×62×88 mm | 未跑 | 未跑 | 未跑 |

- 中间版本的结果目录在改盒子时删了，数字来自当时的日志。
- 12-13 八箱的原结果是顶层 3.8 / 5.9 / 5.7 s、第二层 14.5 / 14.3 s，同一个量级。
- 最终版本的重放要等现场界面关掉再跑（现场界面开着时不跑重放），命令：

```bash
for L in top l2 bottom; do docs/evidence/20261214_gemini335l_single/run.sh body 20261214_eight_single_gemini_body_analysis $L 0.15; done
```

## 五、测试

- `tests/test_gemini335l_single_20261214.py` 18 项通过：
  - 假 SDK 下的适配器；
  - 不写 `camera.model` 时仍是 D435i；
  - Gemini 配置的每个非法取值；
  - 外参必须是这台 Gemini 标的；
  - 现场配置检查包含相机型号；
  - 两个入口建出配置的相机；
  - 面板名跟随设备；
  - 标定混用相机被拒；
  - 相机体替换的放置规则和附件替换。
- 受影响的现有测试 115 项通过（xvfb）：连续作业、连续界面状态、抓帧反馈、live、观测、观测起点、常驻观测、单箱界面三组、TCP 标定。
- `tests/test_eco65_layout_installation.py` 与 `test_single_carton_cup_body_passive.py` 共 20 项通过（要 `PYTHONPATH=tools`，原来就如此）。

## 六、待用户决定 / 没做的

- 装哪一台。12-07 双相机测试时：
  - CP2AA63000NG 稳定；
  - CP2AA630010R 在 USB 口 4-1 / 4-3 上不跑程序也每 1–8 s 掉线一次，关掉 USB 自动挂起也没用，判断是硬件、线或供电问题；
  - 4-1 口本身也坏（罗技接收器在那里也掉线）。
- D435i 的 15 mm 外参修正是否带到 Gemini。这项修正是针对 D435i 外参的，Gemini 重新标定后一般不需要。
- 相机体余量 10 mm，以及"包住原相机体"的放置规则。
- 现场树没建（用户没要求）。建树时要在树里运行 `build_snapshot.sh`，或把快照目录拷进去。
- 检测和几何恢复在 Gemini 帧上的表现没评估；用 Gemini 标定外参没做；真机验收 NOT_RUN。
