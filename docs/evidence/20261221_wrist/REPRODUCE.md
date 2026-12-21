# 复现和只读查看

本机开发树已备好 Python、moveit-dev24、STEP 资产和离线配置。入口可以从任意目录运行，首次切换到另一升降高度需等待模型重新加载。没有打开控制工作台的步骤。

```bash
ROOT="/home/jd/下载/code/eco65 pick and place/outputs/wrist-third-20261221"
VIEW="$ROOT/docs/evidence/20261221_wrist/view.sh"
"$VIEW" --check
"$VIEW"
```

顶部下拉框选样本。失败分支按抓姿、带号与命中物区分，可拖动时间轴至失败姿态。IK 无终点时只能显示已有的起点。空返起点视图使用原生请求中的落稳箱体。接续视图静态展示接近阶段的上一落箱，转运阶段的清空前提见 pairs.json。无执行权限，所有新计划均为离线结果。

本次已从 /tmp 运行检查及 Xvfb 图形截图。18 个场景均完成渲染，逐条检查成功计划的 101 个时刻、吸放顺序、时长、失败路径最后关节状态及非空画面。未做真人点选测试。截图在本机开发树的 outputs/wrist/rendered 下。依赖实拍数据和本地输出，未将图像、点云、控制许可或运行时工程链接放入 Git。

```bash
mkdir -p "$ROOT/outputs/wrist/rendered"
xvfb-run -a -s "-screen 0 1700x1080x24" "$VIEW" \
  --screenshot "$ROOT/outputs/wrist/rendered/review" --at-release
```

## 配置与回放

以下从上述 ROOT 开始。在使用前确认 ROS 域空闲。示例 191 在本次使用时空闲，若已被其他会话占用请换域。一次只运行一组接续，不与其他重放共享进程。不要在重放进行时改动规划代码。

```bash
set -euo pipefail
cd "$ROOT"
export PYTHONPATH="$PWD/src:$PWD/tools" PYTHONDONTWRITEBYTECODE=1
export M710_MOVEIT_INSTALL_PREFIX="$(realpath install/moveit-dev24)"
export ROS_DOMAIN_ID=191 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
E="$ROOT/docs/evidence/20261221_wrist"
D="$ROOT/../field-priority-20261221"
R="$ROOT/../eco65-d9b3a5c3-review"
A=/home/jd/eco65-field/20261221-6ef8dfe/outputs/single_carton
CFG="$PWD/outputs/workbench/single_carton.field_obsR_20261221_layered_lift_gemini335l.calib-20261216-144109-5bf5f7.json"
W="$ROOT/outputs/wrist"
OUT=$(mktemp -d "$ROOT/outputs/recheck-wrist-XXXXXXXX")
export ROS_LOG_DIR="$OUT/roslogs"
mkdir -p "$ROS_LOG_DIR"
for stage in p0 generic p1 p2 straight final parallel; do
  .venv/bin/python "$E/make_variant.py" "$CFG" "$R" "$OUT/$stage.json" "$stage"
done
cmp "$OUT/final.json" "$W/final.json"
```

配置生成器只读原始配置。新文件以独占方式创建。仅添加 layered_pick 的选项，含已有三条下层经验和两条有符号上层经验。缺失开关时不启用。generic 保留下层经验及通用跨抓姿排序，去掉上层经验。straight 保留 P2 选姿，关闭提前转腕。final 为主方案。parallel 只多开接续中间点的分块检查。各项目使用绝对输出路径，运行失败后查看独立日志和报告。

```bash
# 仅当旧优先级工作树仍是指定版本时，在该树只读加载基线代码。
test "$(git -C "$D" rev-parse HEAD)" = f980184fa74548d2fa8abcb893444220ccd924c1
REPLAY_ROOT="$D" "$E/replay.sh" "$OUT/base" "$D/outputs/workbench/$(basename "$CFG")" \
  evening1 evening0 afternoon1 afternoon0
REPLAY_ROOT="$D" "$E/replay.sh" "$OUT/clean" "$D/outputs/workbench/$(basename "$CFG")" \
  upper third third0 third1
"$E/replay.sh" "$OUT/p0" "$OUT/p0.json" evening1 evening0 afternoon1 afternoon0 upper
"$E/replay.sh" "$OUT/generic" "$OUT/generic.json" evening0 evening1
"$E/replay.sh" "$OUT/p1" "$OUT/p1.json" third0 third1
"$E/replay.sh" "$OUT/p2" "$OUT/p2.json" third0 third1 third predicted fourth fifth
"$E/replay.sh" "$OUT/straight" "$OUT/straight.json" third1 predicted
"$E/replay.sh" "$OUT/final" "$OUT/final.json" all predicted fourth fifth
```

replay.sh 使用冻结场景、预热、plan_cycle_entry 和 90 秒统一上限。每个输出目录只用一次。逐份检查 plan_cycle_entry.outcome、permits_invalidated_before_return、source_record_unchanged 和每段 sent_path_collision。预测选项 --predict-taken 0 使用既有批内场景逻辑，保留观测位起点。真实接续另走 check_pair.py。初次基线的顶层运行遇到 INPUT_CHANGED_REBUILD_PLAN，队列也出现过 TARGET_TIME_SHARE，均保留在本机 outputs/wrist/base。统计采用不再改动的基线树重新生成的 clean/upper 和 clean/third*，不拿失败的运行替代完整审计。

## 接续

check_pair.py 重新建立规划进程、模拟状态和许可，核对批首完整计划、上一落点、批内移除、直退终点、交接和释放，最后作废许可。不要传入诊断预算。planning 事件的 duration_s 是进程内预规划耗时。checked.json 的 elapsed_s 另含交接、核验和离线计划写盘。

```bash
PAIR="$E/../20261221_layered_field/check_pair.py"
for run in pair1 pair2 pair3 parallel1 parallel2 parallel3; do
  cfg=final
  case "$run" in parallel*) cfg=parallel ;; esac
  .venv/bin/python -u "$PAIR" "$OUT/$cfg.json" "$OUT/final/third0" 1 "$OUT/$run" \
    > "$OUT/$run.log" 2>&1 || tail -c 500 "$OUT/$run.log"
done
.venv/bin/python -u "$PAIR" "$OUT/final.json" "$OUT/final/fifth" 2,3 "$OUT/next5"
.venv/bin/python -u "$E/../20261221_priority/check_second_capture.py" "$OUT/final.json" \
  "$A/jobs/7eb37f43dfc244b992b6fa4619ebe463" "$OUT/alt4"
```

本次 pair1、pair2 和 next5 使用分阶段 P2 批首，pair3 和并行组使用合并版批首，两组批首发送采样已核对一致。原排序 next、35% 的 escape 和 72% 的 escape72 是开发过程的独立对照。前三者没有完整计划。统计保留这些超时。复现者的第几次能按时完成随系统负载变化，脚本不自动重试到成功。

## 测试与本机证据复核

```bash
.venv/bin/python -m pytest -q \
  tests/test_detach_priority_20261221.py tests/test_field_layered_20261221.py \
  tests/test_low_carton_detach_20261221.py tests/test_layered*py \
  tests/test_wrist_priority_20261221.py tests/test_landed_transfer_20261221.py \
  tests/test_detach_transfer_one_segment_20261202.py tests/test_approach_j1_first_20261217.py \
  tests/test_pull_short_early_turn_20261213.py tests/test_via_attitude_20261201.py \
  tests/test_single_carton_blocker_viewer.py tests/test_viewer_failure_paths_20261210.py

.venv/bin/python "$E/check_wrist.py" "$W" "$R"
.venv/bin/python "$E/../20261221_priority/check_results.py" "$D/outputs/priority" \
  "$ROOT/../field-zx-20261221/outputs/zx" > "$OUT/prior.json"
.venv/bin/python "$E/results.py" "$W" "$D/outputs/priority" > "$OUT/results.json"
.venv/bin/python "$E/trace_third.py" "$A/d585e1f609e541ac967203203388e04a" "$W" > "$OUT/third.json"
.venv/bin/python "$E/pairs.py" "$W" > "$OUT/pairs.json"
.venv/bin/python "$E/metrics.py" "$OUT/results.json" > "$OUT/metrics.md"
for f in results.json pairs.json third.json metrics.md; do cmp "$OUT/$f" "$E/$f"; done
```

本次 316 项测试通过。上面核验的是留存运行 W，避免把重复运行中新产生的墙钟、超时或任务 ID 当作完全相同的结果。原始 −Z 对照从先前诊断目录的 isolate/holdC 保存在 W/minusZ，X6/Y4 从 isolate/more0 保存在 W/controls/more0，其他补测在 W/controls 下。它们只供核对和显示，每次诊断单独计数，使用 4 个检查进程，其中 2 个审计进程。前期材料和本次重放不跨任务继承任何路径或许可。
