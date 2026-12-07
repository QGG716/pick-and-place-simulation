# 2026-12-07 进现场：支撑体碰撞只记录、先右后左、吸附失败跳过、观测起点放宽

## 用户决定（2026-12-07 15:2x，看完当天两次真机作业的核对之后）

"一是支撑体碰撞只记录、已取箱不再做复核、先右后左、吸附失败跳过都进现场，二是观测起点不要做那么严格的要求，也没必要做那么严格的要求，
重点不是回到观测点，重点是尽快开展下一轮观测和规划。"

## 改了什么（分支 `feat/eco65-field-20261207b`，基于 df5478b）

| 项 | 做法 | 来源 |
|---|---|---|
| 支撑体碰撞只记录 | 原生规划进程加能力 `payload_support_record_only_v1`：带载阶段按 `single_carton_contact.payload_support_record_only.object_ids` 在支撑体之后追加"被抓箱子—支撑体"允许对；对象只能是叠箱支撑、实测支撑或未解析体积的支撑片，不能是目标本身、不能重复，不带载阶段带这个键直接拒绝。编进 `install/moveit-dev20`。Python 侧（9a7d815/8b6b948）不变 | 本次 |
| 只记录的复查按两部分查 | 脱垛+转运合成一段后，审计通过时会丢掉两部分各自的规则上下文，事后复查只能用转运规则查整段，把脱垛开头本来允许贴着的邻箱接触面也记成接触。现在留住两部分上下文（`record_audit_parts`，只给这项复查用，建计划前删掉，不进计划包）。只影响记录内容，不影响任何判定 | 本次 |
| 先右后左、吸附失败跳过 | 合入 84af7a3（连续作业 3）：`continuous_job.target_order.middle_tie` RIGHT 0.02 m、`continuous_job.grip_failed_target` SKIP_REST_OF_JOB 0.05 m | 84af7a3 |
| 已取箱不再做复核 | 主目录里另一会话未提交的 taken_gone（箱间复核第 7 项，缺省 REQUIRE_GONE）**不合入**；箱间复核保持原来 6 项 | 用户决定 |
| 观测起点放宽 | `standing_observation.start_rebind {mode: LIVE_JOINTS_AT_BIND, max_drift_deg, basis}`：机械臂离常驻观测帧的 q_start 不超过 max_drift_deg（现场 0.5°）时帧不作废；开始规划时偏离超过 0.02° 就把这次任务的起点换成当时的实测关节，帧、拍摄关节 q_capture、相机位姿都不变（相机在 link_1 上，感知用的是 q_capture）。执行前起点核对（0.02°、硬上限 0.5°）不变，对照的是换过的起点。缺省不开 | 本次 |

0.5° 取的是已有的起点硬上限和到位容差，是实现方的取值，待用户确认。

## 为什么观测起点会出错（今天的记录）

作业 b1646022、634ed48a 都在第 3 轮以 `STANDING_OBSERVATION_ROBOT_MOVED`（0.071°、0.079°）结束。空载回到观测起点时，J2/J4 还差约 0.08°（`q_returned` 与目标之差），
"放料确认后立即取帧"在这时就拍了帧并记下关节；随后机械臂慢慢走到位，规划绑定帧时一核对就超过 0.02°。观测在回位后 ≥5.2 s 才到的 4 次都过了，3.2 s、4.2 s 到的 2 次都失败。

## 新现场变体

`single_carton.field_obsR_20261207_support_skip_rebind.json`（本目录有副本，`make_variant.py` 生成）=
现场在用的 `_default_size`（= `_ui_sweep` + 缺边按默认尺寸 175×133×113）+ `payload_support_contact` RECORD_ONLY + `grip_failed_target` + `middle_tie` + `start_rebind` 0.5°。
需要 `M710_MOVEIT_INSTALL_PREFIX=<repo>/install/moveit-dev20`（没有这个能力时规划器在启动时就拒绝）。

## 现场树

`/home/jd/eco65-field/20261207-b3567f4`（提交 b3567f4，`make_field_tree.sh` 照 20261207-a96a611 的结构建；配置是树里的真文件，相机外参指向树内标定），启动：`bash /home/jd/eco65-field/20261207-b3567f4/start-field.sh`。
只读配置检查（`--check-config`，dev20）通过；作业设置读出 grip_failed_target SKIP_REST_OF_JOB、middle_tie RIGHT、start_rebind 0.5°、payload_support_contact RECORD_ONLY、缺边默认尺寸 175×133×113。没有启动界面、没有连设备。

## 检查

- dev20 原生检查（`native-checks-dev20/`）：`m710_clearance_test` optimized、reference，`check_eco65_single_carton_native.py` 三项退出码 0。
- 新测试 `tests/test_field_support_standing_20261207.py` 6 个通过（开关校验；0.08° 偏离时按实测关节绑定、帧和 q_capture 不变、事件里有记录；0.01° 不换；0.6° 仍拒绝；观测线程 0.08° 不作废、0.6° 作废）。
- 定向回归（本分支，三次运行）：
  - 本文件 + standing_observation + default_size_support_record + grip_failed_skip_right_tie：52 通过；
  - default_size_support_record + 本文件 + single_carton_planner、candidate_strategy、start_release_cycle、round3_small、adaptive、deadline（复查改动之后）：162 通过；
  - detach_transfer_one_segment、observation_release_separate：37 通过，2 跳过；
  - continuous_job、continuous_ui_status、software_gap 三轮、grip_failure_record、ui_process_work_round3、single_carton_live：189 通过，3 失败（复查改动前后各跑一次，结果相同）——都是改动前就有的：
  `test_software_gap_round2_20261205.py` 里两个测试桩缺 `sweep` 参数（主目录未提交的 taken_gone 改动里顺带修了），一个缺 `options` 参数（977909b 起就失败）。

## 离线回放（dev20，现场界面已关，`replay-summary.json`）

| 回放 | 帧 | 配置 | 结果 |
|---|---|---|---|
| A-old | 6071ad08（作业 11d94875 第 3 轮，现场无计划） | 现场在用的 `_default_size` | **无计划**，两箱都是脱垛起点 `SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION`（复现现场） |
| A-new | 同上 | 新变体 | **PLAN_READY 18.8 s**，释放点 (−0.10, −0.30) |
| B-new | be8ad081（作业 d1845009） | 新变体 | **PLAN_READY 21.3 s**（12-07 上午两开关都开时原生进程拒绝 `EXTRA_COLLISION_PERMISSION`） |
| A-rec2 | 6071ad08 | 新变体，只记录复查改在本进程跑（回放工具没有独立规划进程） | PLAN_READY 20.6 s；复查记录：脱垛段 0–13918 状态记到压进未解析体积支撑片 `…adj1_rest_…carton-1_1`，转运段全部通过 |

## 没做 / 没验证

- 真机没跑，物理验收 NOT_RUN。观测起点放宽只用假设备测过；起点换成实测关节后，若机械臂在规划期间继续蠕动超过 0.02°，执行前核对仍会拒绝（作业会重新观测）。
- 先右后左、吸附失败跳过的现场行为以 84af7a3 的假 IO 作业为准，本分支没有再跑。
- 同帧两箱批量（第二箱在预测场景上）没有用新变体回放。
- 旗杆接触的只记录复查（`mast_record`）同样只用转运规则查整段脱垛+转运，这次没改。
