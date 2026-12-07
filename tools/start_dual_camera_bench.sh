#!/usr/bin/env bash
# 双 Gemini 335L 视觉试验台（临时架子，不接机械臂、不发任何运动或阀门指令）。
#   ① 标定板正面朝上平放在两台相机都能完整看到的地方 → 点"标定"
#   ② 拿走标定板（相机和架子不再动），摆纸箱 → 点"运行双相机视觉"
# 记录在 outputs/dual_camera_bench/<时间>/。
# 用法：tools/start_dual_camera_bench.sh [--board field|a3|a4] [--serials 序列号1 序列号2] [--config 配置]
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# The Python environment lives in the main checkout (this may be a git worktree of it).
MAIN="$(dirname "$(git -C "$HERE" rev-parse --path-format=absolute --git-common-dir)")"
PY="${ECO65_PYTHON:-$MAIN/.venv-workbench/bin/python}"
if [ ! -x "$PY" ]; then
  echo "找不到 Python 环境：$PY（可用 ECO65_PYTHON 指定）" >&2; exit 1
fi
if ! "$PY" -c "import pyorbbecsdk" 2>/dev/null; then
  echo "当前环境没有 pyorbbecsdk2（requirements/eco65-orbbec.txt，用 --no-deps --require-hashes 安装）" >&2; exit 1
fi
if ! ls /etc/udev/rules.d/*obsensor* >/dev/null 2>&1; then
  echo "提示：没找到奥比中光 udev 规则，普通用户可能打不开相机" >&2
fi
cd "$HERE"
export PYTHONPATH="$HERE/src${PYTHONPATH:+:$PYTHONPATH}"
exec "$PY" tools/dual_camera_vision_bench.py "$@"
