#!/usr/bin/env bash
# Usage: bash docs/evidence/20261220_layered_r5/view.sh outputs/<run> [viewer options]
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
root=${1:?offline replay root required}
shift
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev24"
exec .venv-workbench/bin/python tools/view_layered_review.py --root "$root" "$@"
