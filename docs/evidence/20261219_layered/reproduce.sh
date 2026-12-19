#!/usr/bin/env bash
# Run only from a fresh, dedicated checkout of this change. Never use an operator/field tree.
set -euo pipefail
dev="$(git rev-parse --show-toplevel)"
cd "$dev"
base=ed7b5b3c703c86c2e3ecf126c47cbf8e6b9d1d01
evidence="$dev/docs/evidence/20261219_layered"
field=/home/jd/eco65-field/20261218-ed7b5b3-slow
resources="${ECO65_RESOURCES:-/home/jd/下载/code/eco65 pick and place}"
[[ "$dev" != /home/jd/eco65-field/* && "$dev" != "$resources" ]]
git merge-base --is-ancestor "$base" HEAD
for name in ref base layered preset cap_demo workbench eco65_native; do
    if [[ -e "outputs/$name" ]]; then echo "Use a fresh checkout. Found outputs/$name" >&2; exit 2; fi
done
git worktree add --detach outputs/ref "$base"
for root in "$dev" "$dev/outputs/ref"; do
    (
        cd "$root"
        mkdir -p assets/layout outputs/workbench
        for name in .venv-workbench install build assets/layout/raw assets/layout/derived; do
            test -d "$resources/$name"
            ln -sT "$resources/$name" "$name"
        done
        for name in stage1.local.json installation.local.json remote_detector.local.json lift_calibration.local.json real_site.field_layout_floor_20261217.json scene_snapshot.json; do
            cp --reflink=auto "$field/outputs/workbench/$name" outputs/workbench/
        done
        cp -a --reflink=auto "$field/outputs/eco65_native" outputs/
    )
done
# Fixtures for the regression set only. These do not participate in the paired replay.
cp "$resources"/outputs/workbench/single_carton.field_obsR_20261211_box233{,_ybase10_analysis_20261213}.json outputs/workbench/
cp "$resources"/outputs/lift-field-20261216/outputs/workbench/single_carton.field_obsR_20261215_eight_far.json outputs/workbench/
export ROS_DOMAIN_ID="${ECO65_OFFLINE_DOMAIN:-109}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export M710_MOVEIT_INSTALL_PREFIX="$(readlink -f install/moveit-dev24)"
export PYTHONPATH="$dev/src"
py=.venv-workbench/bin/python
"$py" "$evidence/make_variant.py"
(
    cd outputs/ref
    export PYTHONPATH="$PWD/src"
    "$py" "$evidence/replay.py" base ../base
)
"$py" "$evidence/replay.py" layered outputs/layered
"$py" "$evidence/replay.py" preset outputs/preset --only e324c69d-0 17d0fe97-3 17d0fe97-1
"$py" "$evidence/replay.py" cap_demo outputs/cap_demo --only 53f19ce0-2
"$py" "$evidence/geometry_report.py"
"$py" "$evidence/summarize.py"
"$py" "$evidence/table.py"
