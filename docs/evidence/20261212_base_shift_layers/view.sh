#!/usr/bin/env bash
# 三维查看器：底座沿 -X 移 0.15 m 时，顶层 3 箱、第二层 2 箱的正吸，最底层 3 箱的顶吸和正吸（2026-12-12）。只显示，不改场景、不动机器人。
# 底座沿 -X 移在查看器里画成箱堆沿 +X 移 0.15 m（两者相对位置相同；皮带、侧板、顶盖跟着机器人）。
# 最底层用的是离线合成帧（make_bottom_frame.py：去掉第二层，按用户给的尺寸画出底层的顶面），不是现场帧。
# 下拉框里每一项 = 一组里批内第 k 箱；"只看失败" 只留有失败箱的项。
# 用法：docs/evidence/20261212_base_shift_layers/view.sh [查看器的其他参数，例如 --size 1900x1050]
cd "$(dirname "$0")/../../.."
S=outputs/stack-closer-20261211/d015; O=outputs/base-shift-layers-20261212
args=(--replay "$S/dcbb19bc=顶层正吸·底座-X 0.15m"
      --replay "$S/e0db8266=第二层正吸·底座-X 0.15m"
      --replay "$O/bottom-top/d015=最底层顶吸·底座-X 0.15m（合成帧）"
      --replay "$O/bottom-front/d015=最底层正吸·底座-X 0.15m（合成帧，改绑正面）"
      --replay "$O/bottom-front_gate180/d015=最底层正吸·底座-X 0.15m·无大臂门（合成帧）")
export M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-47}
exec nice -n 10 .venv/bin/python tools/view_field_failures_in_sim.py "${args[@]}" \
  --config outputs/workbench/single_carton.field_obsR_20261212_box233_top_touch.json --size 1800x1050 "$@"
