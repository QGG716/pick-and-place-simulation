#!/bin/bash
# 标定工具启动文件（Linux，可双击桌面图标）：先检查机械臂网络并说明结果，再打开 run.sh。
# 只检查网络、不发任何机械臂指令；机械臂连不上也照样打开（相机可以先用）。
# --check：只检查，不打开工具。其余参数原样传给 run.sh。
cd "$(dirname "$(readlink -f "$0")")" || exit 1
NET="${ECO65_NET_PROFILE:-ECO65-robot-eno1}"
CHECK=0; if [ "${1:-}" = "--check" ]; then CHECK=1; shift; fi
CFG=config/calibration.json; prev=
for a in "$@"; do
  [ "$prev" = "--config" ] && CFG="$a"
  case "$a" in --config=*) CFG="${a#--config=}";; esac
  prev="$a"
done
read -r HOST PORT < <(python3 -c 'import json,sys; r=json.load(open(sys.argv[1],encoding="utf-8-sig"))["robot"]; print(r["host"],r["port"])' "$CFG")
if [ -z "$HOST" ]; then echo "读不到配置里的机械臂地址：$CFG"; exit 1; fi

reachable() { timeout 2 bash -c "</dev/tcp/$HOST/$PORT" 2>/dev/null; }

check_robot() {
  echo "检查机械臂 $HOST:$PORT …"
  if reachable; then echo "  机械臂网络正常。"; return 0; fi
  local dev; dev="$(nmcli -g connection.interface-name connection show "$NET" 2>/dev/null)"
  if [ -z "$dev" ]; then echo "  连不上，也没有找到网络配置 $NET。"; return 1; fi
  if [ "$(cat "/sys/class/net/$dev/carrier" 2>/dev/null)" != "1" ]; then
    echo "  网口 $dev 没有网线信号：请检查控制器是否通电、网线两头是否插紧。"; return 1
  fi
  if ! nmcli -g NAME connection show --active | grep -qxF "$NET"; then
    echo "  网线已接上，正在启用网络配置 $NET …"
    nmcli -w 10 connection up "$NET" >/dev/null || { echo "  启用失败。"; return 1; }
  fi
  for _ in 1 2 3 4 5; do
    if reachable; then echo "  机械臂网络正常。"; return 0; fi
    sleep 1
  done
  echo "  网口正常，但机械臂没有应答：控制器可能还在启动，稍等再点“连接机器人”。"; return 1
}

check_robot; ok=$?
[ "$CHECK" = 1 ] && exit "$ok"
[ "$ok" = 0 ] || echo "  先打开标定工具，相机可以先用；网络恢复后再点“连接机器人”。"
echo "正在打开标定工具 …"
./run.sh "$@"; code=$?
if [ "$code" != 0 ]; then
  echo "标定工具异常退出（退出码 $code），请把上面的内容发给我。"
  [ -t 0 ] && read -r -p "按回车关闭窗口 "
fi
exit "$code"
