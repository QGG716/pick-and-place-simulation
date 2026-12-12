#!/usr/bin/env bash
# 三维查看器：底座沿 -X 移动后第二层 0、1 号箱的顶吸碰触，和不拉近时正吸失败的原因（2026-12-12）。只显示，不改场景、不动机器人。
# 底座沿 -X 移 D 在查看器里画成箱堆沿 +X 移 D（两者相对位置相同；皮带、侧板、顶盖跟着机器人）。
# 下拉框里每一项 = 一组（吸法 · 移动量 / 门）里批内第 k 箱；"只看失败" 只留有失败箱的项。
# 用法：docs/evidence/20261212_base_shift_top_touch/view.sh [查看器的其他参数，例如 --size 1900x1050]
cd "$(dirname "$0")/../../.."
args=()
for o in outputs/base-shift-top-touch-20261212/d*/e0db8266; do
  [ -d "$o/batch" ] || continue
  d=$(basename "$(dirname "$o")"); d=${d#d}
  args+=(--replay "$o=第二层顶吸碰触·底座-X $((10#$d/100)).$(printf '%02d' $((10#$d%100)))m")
done
F=outputs/front-gate-20261212
args+=(--replay "$F/speed_half/e0db8266=第二层正吸·不拉近·现场变体·大臂门45°")
args+=(--replay "$F/speed_half_gate65_analysis_20261212/e0db8266=第二层正吸·不拉近·现场变体·大臂门65°")
args+=(--replay "$F/speed_half_gate90_analysis_20261212/e0db8266=第二层正吸·不拉近·现场变体·大臂门90°")
args+=(--replay "$F/speed_half_gate180_analysis_20261212/e0db8266=第二层正吸·不拉近·现场变体·无大臂门")
args+=(--replay "outputs/stack-closer-20261211/d000/e0db8266=第二层正吸·不拉近·233箱型·大臂门45°")
args+=(--replay "$F/box233_gate180_analysis_20261212/e0db8266=第二层正吸·不拉近·233箱型·无大臂门")
export M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-47}
exec nice -n 10 .venv/bin/python tools/view_field_failures_in_sim.py "${args[@]}" \
  --config outputs/workbench/single_carton.field_obsR_20261212_box233_top_touch.json --size 1800x1050 "$@"
