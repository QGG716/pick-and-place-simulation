#!/usr/bin/env bash
# 三维查看器：2026-12-13 "缩短外拉、提前转身"离线结果。只显示，不改场景、不动机器人。
# 用法：docs/evidence/20261213_pull_short_early_turn/view.sh [top|l2] [查看器的其他参数]
#   top（默认）：顶层三箱，底座沿 -X 0.15 m：原规则（6 cm）对照、缩短外拉、提前转身
#   l2：第二层两箱，同上
cd "$(dirname "$0")/../../.."
group=${1:-top}; [ $# -gt 0 ] && shift
W=outputs/workbench; O=outputs/pull-short-early-turn-20261213
case $group in
  top) f=dcbb19bc; name=顶层;;
  l2) f=e0db8266; name=第二层;;
  *) echo "用法：$0 [top|l2]"; exit 2;;
esac
args=(--replay "outputs/stack-closer-20261211/d015/$f=${name}正吸·底座-X0.15m·原规则（外拉+6cm）"
      --replay "$O/short/$f=${name}正吸·底座-X0.15m·缩短外拉（6cm不行再2cm、0.5cm）"
      --replay "$O/early/$f=${name}正吸·底座-X0.15m·提前转身（拉到箱子尺寸就转）")
export M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-46}
exec nice -n 10 .venv/bin/python tools/view_field_failures_in_sim.py "${args[@]}" \
  --config $W/single_carton.field_obsR_20261213_box233_early_turn_analysis.json --size 1800x1050 "$@"
