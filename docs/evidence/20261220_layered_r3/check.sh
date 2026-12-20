#!/bin/bash
set -eo pipefail
cd "$(git rev-parse --show-toplevel)"
export PYTHONPATH="$PWD/src" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv-workbench/bin/python -m pytest -q tests/test_layered_third_round_20261220.py tests/test_viewer_failure_paths_20261210.py
bash docs/evidence/20261220_layered/check.sh
