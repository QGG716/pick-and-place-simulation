# 2026-12-18 真机作业记录

今天两棵现场树上的 8 次连续作业：20261218-5c8b63bd-all 上 2 次，20261218-f09c4b1 上 6 次。每次作业保存了 `job.json` 和 `events.jsonl`，从各树的 `outputs/single_carton/jobs/<作业>/` 原样复制。

没有带上各轮任务记录目录。这些目录里有 RGB-D 帧，今天合计约 1.6 GB，仍留在现场 PC 的树内。树 20261218-ed7b5b3 和 20261218-ed7b5b3-slow 截至复制时还没有作业。

下表由 `python3 index.py` 生成，开始时间为本机时区。

| start | tree | job | completed | rounds | span s | end | detail |
|---|---|---|---|---|---|---|---|
| 15:41:16 | 20261218-5c8b63bd-all | 2e231a91 | 0 | 1 | 32 | CYCLE_NOT_COMPLETE | 本轮循环未完成：FAILED ROBOT_FAILED:SEND_DEADLINE_MISSED |
| 15:49:18 | 20261218-5c8b63bd-all | 1aa48a90 | 0 | 1 | 44 | CYCLE_NOT_COMPLETE | 本轮循环未完成：FAILED ROBOT_FAILED:SEND_DEADLINE_MISSED |
| 16:19:33 | 20261218-f09c4b1 | d92a6300 | 0 | 1 | 29 | CYCLE_NOT_COMPLETE | 本轮循环未完成：FAILED VACUUM_CONNECTION_LOST:device reports readiness to read but returned no dat |
| 16:26:45 | 20261218-f09c4b1 | 046cb4f0 | 0 | 1 | 12 | LAYER_STOPPED_AT_UNMEASURED_CARTON | 本层按顺序排第一的箱子测不出，不能跳过它先抓后面的箱子：{"detection_index": 0, "reason": "HIDDEN_EXTENT_NOT_BOUNDED_BY |
| 16:27:21 | 20261218-f09c4b1 | 46af0493 | 0 | 1 | 7 | LAYER_STOPPED_AT_UNMEASURED_CARTON | 本层按顺序排第一的箱子测不出，不能跳过它先抓后面的箱子：{"detection_index": 0, "reason": "HIDDEN_EXTENT_NOT_BOUNDED_BY |
| 16:27:57 | 20261218-f09c4b1 | 5e570db4 | 0 | 1 | 8 | LAYER_STOPPED_AT_UNMEASURED_CARTON | 本层按顺序排第一的箱子测不出，不能跳过它先抓后面的箱子：{"detection_index": 0, "reason": "HIDDEN_EXTENT_NOT_BOUNDED_BY |
| 16:29:19 | 20261218-f09c4b1 | d2897573 | 8 | 9 | 221 | LAYER_STOPPED_AT_UNMEASURED_CARTON | 本层按顺序排第一的箱子测不出，不能跳过它先抓后面的箱子：{"detection_index": 1, "reason": "RESTING_UNDER_RESOLVED_UPPER |
| 16:42:18 | 20261218-f09c4b1 | 3c7b9b70 | 1 | 2 | 65 | CYCLE_NOT_COMPLETE | 本轮循环未完成：STOP_UNCONFIRMED LIVE_ROBOT_STALE_DISCONNECTED_OR_FAULT |

## 各次作业的结果

- **2e231a91、1aa48a90：** 空载返回段的第一个发送点超时，结果为 SEND_DEADLINE_MISSED。f09c4b12 修复了这个问题，换树后没有再出现。
- **d92a6300：** 真空串口没有返回数据，结果为 VACUUM_CONNECTION_LOST。
- **046cb4f0、46af0493、5e570db4：** 本层排第一的箱子测不出，原因是 HIDDEN_EXTENT。作业按规则停止，不跳过它去抓后面的箱子。
- **d2897573：** 连续取 8 箱，全部完成，平均每箱 27 秒。之后底排各箱只看到顶面，被串成“上箱压着下箱”，作业停止。ed7b5b3c 修复了这个问题。
  - 8 箱都是顶吸，都在首个保留的吸附位置上用前拉成功。
  - 批首规划依次为 13.0、42.2、12.4、15.2、9.2 秒；批内预规划为 14.2、8.4、17.0 秒。
  - 详细分析见 `../20261218_planning_recovery/README.md`。
- **3c7b9b70：** 第 2 轮带箱转运时，控制器报错 4109，J5/J6 电流饱和，状态为 STOP_UNCONFIRMED。之后速度降为原来的 50%，对应树 20261218-ed7b5b3-slow。
- 整个下午夹具气压通道读数都是 −1000 kPa，判断为传感器故障。

物理验收：NOT_RUN。
