# 2026-12-17 第 5 层右箱：大臂门 80°

现场作业 `89134528`（树 `20261217-3dd040c`）前两轮完成运动流程，第三轮第 5 层右箱未规划：两个进入接近段筛选的顶吸候选，大臂偏离竖直分别为 77.0861076°、77.0862859°，均被当前 60° 的 `UPPER_ARM_GATE` 拒绝。作业 `completed=0`、`flow_completed=2`、`physical_result=NOT_RUN`；本轮没有运动。

用户要求适当放开大臂门，改完再跑真机。仅把 `posture_preference.upper_arm_max_from_vertical_deg` 从 60° 改为 80°，保留软姿态偏好、其它接近筛选、关节限值、碰撞规则、发送轨迹审计与执行守卫。改动为独立配置变体 `single_carton.field_obsR_20261217_gate80_right*.json`，由 `make_variant.py` 从 `j1_first` 生成。D435i 与 Gemini 335L 两份配置均有变体。

在原任务 `420b3d547d0a4e0b8dc4a96bd71eae8c` 的冻结场景上，使用原配置仅换 80° 门限，独立 ROS 域 43，离线重放第 0 号目标：`/tmp/eco65-gate80-replay-20261217-c/replay-report.json`。31.21 s 得到 `COMPLETE_START_RELEASE_CYCLE_NATIVE_PLAN_OFFLINE_NOT_EXECUTABLE`；接近经只转 J1 的圆角过渡点，脱垛转运和回程的发送轨迹审计通过；搜索候选 1/2 后成功，失败列表空，原记录哈希未变。这个结果不能替代新观测和真机测试。

独立现场树 `/home/jd/eco65-field/20261217-3dd040c-gate80` 用代码 `3dd040c0`、原生 `install/moveit-dev23`、ROS 域 42。Gemini 已标定配置和 D435i 配置的 `--check-config` 均无问题。新树尚未执行真机。原树的工作台窗口在建树时仍运行；先在机械臂静止后关闭旧窗口，再启动新树。现场按新观测、单箱规划与现场执行流程测试，记录实际作业编号与结果。
