#!/usr/bin/env bash
# 三维查看器：233 箱型 + 箱堆拉近的离线结果（2026-12-11）。只显示，不改场景、不动机器人。
# 下拉框里每一项 = 一组（层 · 吸法 · 拉近距离）里批内第 k 箱；"只看失败" 只留有失败箱的项。
# 用法：docs/evidence/20261211_stack_closer/view.sh [查看器的其他参数，例如 --size 1900x1050]
cd "$(dirname "$0")/../../.."
O=outputs/stack-closer-20261211
args=()
for d in 000 005 010 015 020 025 030; do args+=(--replay "$O/d$d/dcbb19bc=顶层正吸·拉近0.${d:1}m"); done
for d in 000 005 010 015 020 025 030; do args+=(--replay "$O/d$d/e0db8266=第二层正吸·拉近0.${d:1}m"); done
for d in 015 020 025 030 035; do args+=(--replay "$O-top/d$d/e0db8266=第二层顶吸只上提·拉近0.${d:1}m"); done
for d in 025 030 035; do args+=(--replay "$O-topfront/d$d/e0db8266=第二层顶吸先前拉·拉近0.${d:1}m"); done
export M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-46}
exec nice -n 10 .venv/bin/python tools/view_field_failures_in_sim.py "${args[@]}" \
  --config outputs/workbench/single_carton.field_obsR_20261211_box233_top_front.json --size 1800x1050 "$@"
