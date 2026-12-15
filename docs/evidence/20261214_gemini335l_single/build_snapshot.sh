#!/bin/bash
# Collision snapshot with the Gemini 335L camera body (2026-12-14): the field snapshot
# mast_pole_at_bar_end_20261125 + configs/workcells/eco65_camera_body_gemini335l_v1.yaml.
# Run from a tree whose outputs/eco65_native holds the source snapshot (a field tree or a worktree
# with those directories hard-linked in; resolve_asset refuses symlinks leaving the tree).
# outputs/ is not in git: a field tree needs this run (or a copy of the output directory).
WT="${1:-$(cd "$(dirname "$0")/../../.." && pwd)}"; cd "$WT"
PY="${PY:-$WT/.venv-workbench/bin/python}"; [ -x "$PY" ] || PY="/home/jd/下载/code/eco65 pick and place/.venv-workbench/bin/python"
out=outputs/eco65_native/gemini335l_body_20261214
[ -e $out/snapshot.json ] && { echo "exists $out"; exit 0; }
PYTHONPATH="$WT/src" "$PY" tools/remount_eco65_field_mast.py \
  --source outputs/eco65_native/mast_pole_at_bar_end_20261125/snapshot.json \
  --config configs/workcells/eco65_camera_body_gemini335l_v1.yaml --output $out > $out.log 2>&1 || { tail -5 $out.log; exit 1; }
python3 -c "import json; r=json.load(open('$out/remount_report.json')); b=r['camera_body_replace']; print(r['status'], 'old', b['old_body_optical_bounds_m'], 'new', b['new_body_optical_bounds_m'])"
