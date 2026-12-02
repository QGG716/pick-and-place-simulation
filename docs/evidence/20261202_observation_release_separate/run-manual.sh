#!/bin/bash
# Offline replays 2026-12-02: the operator's own manual q_start of each record (no --start-arm-deg), return_to observation arm.
cd "/home/jd/下载/code/eco65 pick and place"
export M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev14" PYTHONPATH=src
R=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
O=outputs/single_carton_development/obsR-20261202
cfg=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
for t in "$@"; do
  out=$O/manual/$t; [ -f $out/replay-report.json ] && continue
  rm -rf $out; mkdir -p $O/manual
  rec=$(ls -d $R/${t}*/ | head -1)
  nice -n 19 timeout 900 .venv-workbench/bin/python tools/replay_single_carton_record.py $rec --config $cfg --frozen-scene --plan-cycle-entry --prewarm-workers --output $out > $O/manual/$t.log 2>&1
  echo "manual $t exit $?"
done
echo ALL_DONE
