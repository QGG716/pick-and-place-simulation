# 2026-12-24：作业 0354be46 / b1745f8f 的停机修正（默认全部关闭）

基线是现场版本 `c58fcce`，五项都缺省关闭：不写进配置，行为不变。离线规划重放见文末；真机验收 NOT_RUN。

| 选项 | 作用 |
|---|---|
| `geometry.far_edge_length_policy` `{mode: FAR_EDGE_FROM_THE_MASK_OUTLINE, basis}` | 顶面远端棱边按轮廓取，最多加长 10 mm |
| `geometry.type_height_from_seam_policy` `{mode: FRONT_SEAM_PICKS_THE_TYPE_HEIGHT, basis}` | 用正面接缝选箱高，并切掉接缝以下的下层箱 |
| `geometry.lone_top_type_height_policy` `{mode: WHOLE_TOP_FACE_GIVES_THE_TYPE_HEIGHT_WITHOUT_A_SIDE, basis}` | 只看到完整顶面时按箱型给箱底；必须同时开第一项 |
| `continuous_job.unmeasurable_frame_retry` `{mode: WAIT_AND_CAPTURE_AGAIN, attempts, wait_s, basis}` | 一个箱子都量不出时等待后重拍。**不识别人**：人离开画面后作业会自动继续 |
| `continuous_job.target_order.unresolved_outside_channel` `{mode: WHOLLY_OUTSIDE_THE_CHANNEL_IS_NOT_OF_THE_LAYER, basis}` | 整个在侧板外的检测不截短批次；仍是障碍物 |

右上箱卷尺实测 233×133×162 mm（用户 2026-12-23），即 `LARGE_233`。接缝读数 156–157 mm，偏小约 5 mm，只有这一个箱子的样本。

重放：`PYTHONPATH=src python tools/replay_recovery_on_frames.py <帧目录>...`（帧里有现场照片，不放进仓库）。

## 三帧重放（2026-12-24，云主机，只跑识别）

关闭时，三帧的检测取舍、测得的面、厚度、一致性、包络和位姿都与现场当时的记录一致（工具打印 `SAME`）。打开三个 geometry 选项后：

| 帧 | 右上箱，关 | 右上箱，开 | 其余变化 |
|---|---|---|---|
| `b2ebcb28` | 拒绝，一致性 0.864 | 227×131 mm，0.998，箱底 −42 mm | 左上箱长 226→233 mm，包络不变 |
| `a9301409` | 拒绝，0.865 | 227×131 mm，0.999，箱底 −41 mm | 左下箱箱底 无→−157 mm，长 207→210 mm |
| `c0ca0c6f` | 拒绝，0.775 | 227×131 mm，0.996，箱底 −40 mm | 左下箱长 206→210 mm |

右上箱的包络仍按较高的 `LARGE_233_168` 取（偏保守）。`a9301409`、`c0ca0c6f` 里侧板外的桌角仍被拒绝，由 `unresolved_outside_channel` 处理；
该项和重拍只用模拟数据测过。

## 离线规划重放（2026-12-24，现场机，现场作业当时的配置）

| 帧 | 目标 | 打开三个 geometry 选项 |
|---|---|---|
| `b2ebcb28` | 左上箱 | PLAN_READY 11.9 s（关闭时 26.1 s，各一次，不能当作提速） |
| `b2ebcb28` | 右上箱（预测左上箱已取走） | PLAN_READY 38.7 s（三路同跑） |
| `c0ca0c6f` / `a9301409` | 右上箱 | PLAN_READY 8.4 s / 12.2 s |
| `c0ca0c6f` | 左下箱（预测右上箱已取走） | PLAN_READY 14.1 s |
| `a9301409` | 右下箱（预测右上箱已取走） | PLAN_READY 13.4 s |
| `a9301409` | 左下箱，只看到顶面 | NO_PLAN：带载过横带时间隙低于 1.5 mm；右下箱也取走后仍不行 |

`layered_job.release_margin` 对只看到顶面的箱子也用箱型高度；原来用 1 mm 占位厚度，误报放箱间隙被占完。

## 启动

`bash <现场树>/start-field.sh --field-stops` 打开四项（`tools/field_stops_config.py` 另写一份配置）；`--field-stops-retry` 再加自动重拍；
不写参数与 `c58fcce` 行为相同。
