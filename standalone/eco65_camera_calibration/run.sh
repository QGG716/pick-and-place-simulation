#!/bin/bash
# 启动独立标定工具。默认用 config/calibration.json；其余参数原样传入（如 --config 其它.json）。
# PY 未指定时优先用主工程的 .venv-workbench（已装好 numpy/scipy/opencv/pillow/pyrealsense2/Robotic_Arm）。
cd "$(dirname "$0")"
PY="${PY:-}"
if [ -z "$PY" ]; then
  for c in "../../.venv-workbench/bin/python" ".venv/bin/python" "python3"; do
    if command -v "$c" >/dev/null 2>&1 || [ -x "$c" ]; then PY="$c"; break; fi
  done
fi
exec "$PY" -m eco65_calib "$@"
