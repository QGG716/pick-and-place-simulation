#!/bin/bash
# 2026-12-07 现场窗口（用户决定"换 _ui_sweep"）：代码 = 提交 c3051ff（分支 feat/v0.6-eco65-ubuntu-real-integration，本机提交，未推送；
#   含第 3 轮全部结果和第 4 轮到 c3051ff 的代码，第 4 轮的新开关在这份配置里都没打开）。
# 配置 single_carton.field_obsR_software_gap_20261207_ui_sweep.json = 第 3 轮合并变体 + 3.2 的三项 + 箱间扫掠：
#   - 下一箱的预先规划在常驻的独立规划进程里做（nice 5，用户决定 D10），界面进程只等结果；
#   - 只记录审计也在规划进程里跑，拒收接触证据由子进程写，周期开始前做一次完整垃圾回收并冻结（运动中界面进程不再被回收卡住）；
#   - 批内两箱之间的本地深度复核扫掠由规划进程算好（假 IO 实测批内箱间 2.98 → 0.65 s）。
#   - 其余与上次（20261205-1cf8fed）相同：单视角批量、中左右、面朝 -X、清空等待在下一轮转运段前、常驻观测、计划有效 120 s。
# 第 4 轮队列 F 在同一份源代码（75261db）、同一前缀 moveit-dev19 上用真规划器 + 假设备跑过这份配置：6 箱 3 批全完成，
#   实时状态过期 0 次，周期检查最大间隔 26.9 ms，> 20 ms 的回收 0 次。
# 本树没有"已取箱仍在"复核（taken_gone，另一份任务书，未提交）：第 1 箱若没被真正取走，第 2 箱仍会照常执行，请现场盯住。
# 启动后规划进程要先建模型和工作进程（约 20-30 s），日志里会出现它的进程号。
# 现场要看：执行中是否出现"机械臂实时状态过期"的中途停车；两箱之间的停顿（应比上次短）；第二箱是否沿用同一帧。
# 界面运行时不要改动本目录任何文件（计划会失效）。日志写到 /home/jd/eco65-field/logs/。
# 界面一启动，后台的离线测量队列会自动暂停，正在跑的那条重放会被中止、之后重跑（不影响界面）。
set -u
T=/home/jd/eco65-field/20261207-c3051ff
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
export M710_MOVEIT_INSTALL_PREFIX="/home/jd/下载/code/eco65 pick and place/install/moveit-dev19"
CFG="$T/outputs/workbench/single_carton.field_obsR_software_gap_20261207_ui_sweep.json"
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
