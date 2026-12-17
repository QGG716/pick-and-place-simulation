# 2026-12-17 大臂门 80° 离线变体与现场目标核对

现场作业 `89134528`（树 `20261217-3dd040c`）前两轮完成运动流程，第三轮检测 0 的两个进入接近段筛选的顶吸候选，大臂偏离竖直分别为 77.0861076°、77.0862859°，均被当前 60° 的 `UPPER_ARM_GATE` 拒绝。作业 `completed=0`、`flow_completed=2`、`physical_result=NOT_RUN`；本轮没有运动。用户后续明确“右箱”是该帧画面最右侧的**黄框 2**；检测 0 是画面左下方的红框，排序记录为 LEFT。黄框 2 当时因 `HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD` 未形成箱体包络，根本没有进入大臂门。此前将检测 0 当作右箱是实施者的误判。

用户要求适当放开大臂门，改完再跑真机。仅把 `posture_preference.upper_arm_max_from_vertical_deg` 从 60° 改为 80°，保留软姿态偏好、其它接近筛选、关节限值、碰撞规则、发送轨迹审计与执行守卫。改动为独立配置变体 `single_carton.field_obsR_20261217_gate80_right*.json`，由 `make_variant.py` 从 `j1_first` 生成。D435i 与 Gemini 335L 两份配置均有变体。变体名称沿用最初的错误箱位描述；80° 只解决红框 0 的大臂门，不解决黄框 2 的观测问题。

在原任务 `420b3d547d0a4e0b8dc4a96bd71eae8c` 的冻结场景上，使用原配置仅换 80° 门限，独立 ROS 域 43，离线重放第 0 号目标：`/tmp/eco65-gate80-replay-20261217-c/replay-report.json`。31.21 s 得到 `COMPLETE_START_RELEASE_CYCLE_NATIVE_PLAN_OFFLINE_NOT_EXECUTABLE`；接近经只转 J1 的圆角过渡点，脱垛转运和回程的发送轨迹审计通过；搜索候选 1/2 后成功，失败列表空，原记录哈希未变。这个结果不能替代新观测和真机测试。

独立现场树 `/home/jd/eco65-field/20261217-3dd040c-gate80` 用代码 `3dd040c0`、原生 `install/moveit-dev23`、ROS 域 42。Gemini 已标定配置和 D435i 配置的 `--check-config` 均无问题。

现场于 16:20 启动新树，Gemini 标定配置选中正确。作业 `75f00297` 的第一轮对第 6 层左箱规划并提交运动，运动流程完成，但压力仅约 -1.5 至 -1.7 kPa，`holding=false`、`completed=0`、`flow_completed=1`。第二次观测可测箱 2、3 都被上方未能界定隐藏尺寸的箱 0、1 判为 `CARTON_RESTING_ON_TOP`，结束 `NO_ELIGIBLE_TARGET`。第 5 层右箱仍未进入门限筛选或运动，物理验收仍为 NOT_RUN。

用户指出第 5 层右箱上方实际没有箱子。复核停机帧 `02644182` 的 RGB：有人正在箱堆上方拿着箱子，检测 1 正是这只手持箱；其三维投影与下方箱 3 重叠，触发了“压在上面”的保守排序。检测 0 与箱 2 的投影也有 24 mm 侧向重叠，但画面显示它们并排。不用这一帧证明上方有箱，也不根据这帧放宽支撑排序。

16:28 人员离开后的新观察 `dbfe6e96` 只有两只箱，画面最右侧的检测 1 对应原黄框 2。其掩码覆盖顶面与正面，但第二平面虽有 3264 个像素、RMS 0.86 mm，仍因公共棱证据不连续（`NO_SUPPORTED_COMMON_EDGE`）未接纳；图像下缘截断正面的底边。该帧没有测得完整包络，`size_policy=MEASURED_PER_INSTANCE` 不使用已配置箱型作为尺寸先验。将公共棱带从 8 mm 调到配置上限 10 mm 的只读离线重放仍未恢复两只箱，见 `/tmp/eco65-right-edge10-replay/replay-report.json`。没有根据这帧放宽未知尺寸规则。

16:36 的新连续作业 `ccd5557e` 前 4 轮完成运动流程，第 5 轮已规划但执行前机器人数据过期，结束 `DEVICE_DATA_INVALID`。它仍在上层箱流程，尚未测到原黄框 2。
