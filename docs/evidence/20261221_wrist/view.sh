#!/bin/bash
set -euo pipefail
here=$(dirname "$(realpath "$0")")
cd "$here/../../.."
export PYTHONPATH="$PWD/src:$PWD/tools" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export M710_MOVEIT_INSTALL_PREFIX="$(realpath install/moveit-dev24)"
exec .venv-workbench/bin/python -u "$here/view.py" "$@"
