#!/bin/bash
# Offline replays 2026-12-02 evening: detach + transfer as one segment (merged) vs separate
# segments, same code (no device, nothing executable). Usage: run.sh <record prefix>...
cd "/home/jd/下载/code/eco65 pick and place"
export M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev14" PYTHONPATH=src
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton      # 12-01 records: start = record J1 + observation arm
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton           # 12-02 records: their own start (observation arm)
O=outputs/single_carton_development/merge-20261202
for t in "$@"; do
  for v in ${VARIANTS:-merged separate}; do
    cfg=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
    [ $v = separate ] && cfg=$O/config-separate.json
    out=$O/$v/$t; [ -f $out/replay-report.json ] && continue
    rm -rf $out; mkdir -p $O/$v
    rec=$(ls -d $NEW/${t}*/ 2>/dev/null | head -1); start=()
    [ -z "$rec" ] && { rec=$(ls -d $OLD/${t}*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
    timeout 900 .venv-workbench/bin/python tools/replay_single_carton_record.py $rec --config $cfg --frozen-scene --plan-cycle-entry --prewarm-workers "${start[@]}" --output $out > $O/$v/$t.log 2>&1
    echo "$v $t exit $?"
  done
done
echo ALL_DONE
