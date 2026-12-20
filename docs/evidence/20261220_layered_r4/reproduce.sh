#!/usr/bin/env bash
# Prepared offline tree with historical jobs, R2 config, assets, dev24 and venv.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
export PYTHONPATH="$PWD/src" ROS_DOMAIN_ID=119 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev24"
py=.venv-workbench/bin/python
r3=docs/evidence/20261220_layered_r3
r4=docs/evidence/20261220_layered_r4
"$py" -m pytest -q tests/test_layered_followup_20261220.py \
    tests/test_detach_transfer_one_segment_20261202.py tests/test_via_blend_20261201.py
bash "$r3/check.sh"
"$py" "$r3/make_variant.py"
"$py" "$r4/make_variant.py"
# Keep original evidence intact and reject reuse of an old run directory.
root=$(mktemp -d outputs/r4-recheck-XXXXXXXX)
"$py" "$r3/replay.py" layered "$root/baseline" --variant layered-r3.json
"$py" "$r3/replay.py" layered "$root/paired" --variant layered-r4.json
"$py" "$r3/chain.py" "$root/chain" --variant layered-r4.json
"$py" "$r4/audit.py" --baseline "$PWD/$root/baseline" --main "$PWD/$root/paired" \
    --chain "$PWD/$root/chain" --output "$root/results.json"
echo "$root/results.json"
