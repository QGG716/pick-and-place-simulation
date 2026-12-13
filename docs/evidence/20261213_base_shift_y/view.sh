#!/usr/bin/env bash
# 三维查看器：2026-12-13 离线结果。只显示，不改场景、不动机器人。
# 用法：docs/evidence/20261213_base_shift_y/view.sh [y05|y10|y15|yz] [查看器的其他参数]
#   y05 / y10 / y15：顶层正吸，底座沿 -X 0.15 m、再沿 -Y 0.05 / 0.10 / 0.15 m（机器人单独移；STEP 布局按该档平移，所以每档用自己的变体）
#   yz（默认）：第二层正吸，底座沿 -X 0.15 m；原规则（吸具朝下）对照、吸具平行 YZ 放横带（原高度 / 箱底 -0.12 m）
cd "$(dirname "$0")/../../.."
group=${1:-yz}; [ $# -gt 0 ] && shift
W=outputs/workbench; args=()
case $group in
  y05|y10|y15)
    cfg=$W/single_carton.field_obsR_20261211_box233_ybase${group:1}_analysis_20261213.json
    args+=(--replay "outputs/base-shift-y-20261213/x015-$group/dcbb19bc=顶层正吸·底座-X0.15m -Y0.${group:1}m");;
  yz)
    cfg=$W/single_carton.field_obsR_20261213_box233_belt_tool_yz.json
    args+=(--replay "outputs/stack-closer-20261211/d015/e0db8266=第二层正吸·底座-X0.15m·吸具朝下（原规则）"
           --replay "outputs/belt-tool-yz-20261213/d015/e0db8266=第二层正吸·底座-X0.15m·吸具平行YZ放横带（原高度）"
           --replay "outputs/belt-tool-yz-20261213/d015-low/e0db8266=第二层正吸·底座-X0.15m·吸具平行YZ放横带（箱底-0.12m）");;
  *) echo "用法：$0 [y05|y10|y15|yz]"; exit 2;;
esac
export M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-46}
exec nice -n 10 .venv/bin/python tools/view_field_failures_in_sim.py "${args[@]}" --config "$cfg" --size 1800x1050 "$@"
