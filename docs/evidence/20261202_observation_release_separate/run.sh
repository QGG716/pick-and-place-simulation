#!/bin/bash
# Offline replays 2026-12-02: OBSERVATION_RELEASE_SEPARATE, region vs fixed release point (no device, nothing executable).
cd "/home/jd/下载/code/eco65 pick and place"
export M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev14" PYTHONPATH=src
R=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
O=outputs/single_carton_development/obsR-20261202
for t in "$@"; do
  for v in ${VARIANTS:-region fixed}; do
    cfg=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
    [ $v = fixed ] && cfg=$O/config-fixed-point.json
    [ $v = pull6first ] && cfg=$O/config-pull6first.json
    out=$O/$v/$t; [ -f $out/replay-report.json ] && continue
    rm -rf $out; mkdir -p $O/$v
    rec=$(ls -d $R/${t}*/ | head -1)
    timeout 900 .venv-workbench/bin/python tools/replay_single_carton_record.py $rec --config $cfg --frozen-scene --plan-cycle-entry --prewarm-workers --start-arm-deg 60 -110 30 90 -87.3 --output $out > $O/$v/$t.log 2>&1
    echo "$v $t exit $?"
  done
done
echo ALL_DONE
