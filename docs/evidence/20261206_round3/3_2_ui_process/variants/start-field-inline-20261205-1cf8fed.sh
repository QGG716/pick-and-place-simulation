#!/bin/bash
# 2026-12-06 临时变体（第三轮 3.2 第 6 步）：与 start-field.sh 相同，只是配置换成 ..._inline_20261206.json（只记录审计改回 INLINE：批首约慢 2 s，机械臂运动时界面进程里不再有审计）。
# 2026-12-05 晚 现场窗口：代码 = 提交 1cf8fed（分支 feat/eco65-plan-process-20261205，基于 a9ebc21，未推送）。
# 配置 single_carton.field_obsR_batch_plan_process_inline_20261206.json = 另一会话的 round 2 现场变体 20261206（D1-D7）
#   + batch_preplan_process SEPARATE_PROCESS（用户"改成独立进程规划"）：下一箱的预先规划在一个常驻的独立规划进程里做，
#     界面进程只等结果，执行中的周期检查不再被规划卡住（17:24 那次中途停车的原因）。nice 5 是实施者取值。
#   与上次（20261205-78ac99f）相比还有：快速档关、批内预规划截止 = 计划有效期、外拉脱垛补抬沿近竖直边、
#     只记录审计放到独立 nice+10 进程、5c 关、作业缓存去掉、面朝 -X（左 = base -Y）按 D3。
# 启动后规划进程要先建模型和工作进程（约 20-30 s），日志里会出现它的进程号；之前点"开始作业"也可以，第二箱才用到它。
# 现场要看：执行中是否还会出现"机械臂实时状态过期"的中途停车；两箱之间的停顿；第二箱是否沿用同一帧。
# 界面运行时不要改动本目录任何文件（计划会失效）。日志写到 /home/jd/eco65-field/logs/。
set -u
T=/home/jd/eco65-field/20261205-1cf8fed
cd "$T"

# 同一时间只能有一个工作台窗口持有相机、机械臂和真空设备。
if pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; then
  echo "已有工作台窗口在运行（会占用设备），请先关闭它再启动："
  pgrep -af "python (-u )?-m unloading_sim.workbench" | cut -c1-200
  exit 1
fi

# 启动前检查（只读）：远程连接文件、本地语音模型、录音/放音设备。缺了只影响助手，不阻止工作台启动。
for f in outputs/workbench/remote_detector.local.json outputs/workbench/remote_vlm.local.json; do
  [ -f "$f" ] || echo "缺少 $f"
done
# GPU 服务器只读检查（10 s 超时；只登录查看目录，不启动任何服务）。
if [ -f outputs/workbench/remote_vlm.local.json ]; then
  read -r GH GP GI < <(python3 -c 'import json,os;d=json.load(open("outputs/workbench/remote_vlm.local.json"));print(d["host"],d["port"],os.path.expanduser(d["identity_file"]))')
  if R=$(timeout 15 ssh -i "$GI" -o BatchMode=yes -o ConnectTimeout=10 -p "$GP" "root@$GH" \
      'n=$(ls /root/autodl-tmp/eco65-vlm/models/Qwen3.5-9B/*.safetensors 2>/dev/null | wc -l); d=$(ls /root/autodl-tmp/eco65-gpu-inference/models 2>/dev/null | wc -l); echo "$d $n"' 2>/dev/null); then
    read -r DN QN <<< "$R"
    echo "GPU 服务器可以连接（检测模型目录 $DN 项，Qwen3.5-9B 权重文件 $QN 个）"
    [ "$DN" -gt 0 ] || echo "  服务器上没有检测模型：检测会失败"
    [ "$QN" -gt 0 ] || echo "  服务器上还没有 Qwen3.5-9B：XD-Bot 助手暂时不可用（不影响抓放）"
  else
    echo "GPU 服务器连不上（密钥登录失败或超时）：检测和 XD-Bot 助手都会失败"
  fi
fi
[ -f outputs/brain/models/vits-melo-tts-zh_en/model.onnx ] || echo "缺少本地语音模型：bash tools/brain/fetch_voice_models.sh"
arecord -l 2>/dev/null | grep -q "^card" || echo "没有找到录音设备（语音对话不可用，键入提问仍可用）"
aplay -l 2>/dev/null | grep -q "^card" || echo "没有找到放音设备（助手不能朗读）"

export PYTHONPATH="$T/src"
export M710_MOVEIT_INSTALL_PREFIX="/home/jd/下载/code/eco65 pick and place/install/moveit-dev14"
CFG="$T/outputs/workbench/single_carton.field_obsR_batch_plan_process_inline_20261206.json"
PY="$T/.venv-workbench/bin/python"

echo "实时优先级上限 ulimit -r = $(ulimit -r)（5 ms 发送需要 > 0）"

# 只读配置检查（不连设备、不动机械臂、不写阀门）。
if ! "$PY" -m unloading_sim.workbench.continuous.ui --config "$CFG" --check-config >/dev/null 2>&1; then
  echo "配置检查失败，未启动界面。详细信息："
  "$PY" -m unloading_sim.workbench.continuous.ui --config "$CFG" --check-config 2>&1 | tail -30
  exit 1
fi
echo "配置检查通过"

LOGDIR=/home/jd/eco65-field/logs
mkdir -p "$LOGDIR"
LOG="$LOGDIR/ui-$(date +%Y%m%d-%H%M%S).log"
echo "界面日志：$LOG"
"$PY" -u -m unloading_sim.workbench.continuous.ui --config "$CFG" "$@" 2>&1 | tee "$LOG"
rc=${PIPESTATUS[0]}
echo "界面已退出，退出码 $rc（日志 $LOG）" | tee -a "$LOG"
exit $rc
