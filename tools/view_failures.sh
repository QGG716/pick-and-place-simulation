#!/bin/bash
# 三维查看器：最近一次现场作业为什么没规划出来（只读记录，不连设备、不动机械臂、不写阀门）。
# 用法：bash tools/view_failures.sh [--job 作业编号前几位] [--tree 现场树目录]
W="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$W" || exit 1
export M710_MOVEIT_INSTALL_PREFIX="${M710_MOVEIT_INSTALL_PREFIX:-/home/jd/下载/code/eco65 pick and place/install/moveit-dev24}"
export ROS_DOMAIN_ID=44 PYTHONPATH="$W/src:$W/tools" DISPLAY="${DISPLAY:-:0}"
exec "$W/.venv-workbench/bin/python" tools/view_field_failures_in_sim.py "$@"
