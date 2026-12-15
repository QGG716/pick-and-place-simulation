#!/bin/bash
# 启动独立标定工具。默认用 config/calibration.json；其余参数原样传入（如 --config 其它.json）。
# PY 未指定时：本目录的 .venv，再逐级向上找主工程的 .venv-workbench（已装好 numpy/scipy/opencv/
# pillow/pyrealsense2/Robotic_Arm；在 git 工作树里它在更上层），最后才用系统 python3。
cd "$(dirname "$0")"
PY="${PY:-}"
if [ -z "$PY" ] && [ -x ".venv/bin/python" ]; then PY=".venv/bin/python"; fi
if [ -z "$PY" ]; then
  d="$(pwd)"
  while [ "$d" != "/" ]; do
    if [ -x "$d/.venv-workbench/bin/python" ]; then PY="$d/.venv-workbench/bin/python"; break; fi
    d="$(dirname "$d")"
  done
fi
PY="${PY:-python3}"
exec "$PY" -m eco65_calib "$@"
