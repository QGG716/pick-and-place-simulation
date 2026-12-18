#!/bin/bash
# Offline A/B replays: allowed_pairs_derivation off / on, same code (feat/eco65-native-pairs-20261217), native dev24.
# usage: run.sh KIND TASK... ; KIND = det (deterministic, for plan comparison) or field (field config, timing)
# A pass number (PASS env, default 1) separates repeated timing runs.
W="/home/jd/下载/code/eco65 pick and place/outputs/native-pairs-20261217"
S=/tmp/claude-1000/s/157402799061/scratchpad/pairs
export M710_MOVEIT_INSTALL_PREFIX="/home/jd/下载/code/eco65 pick and place/install/moveit-dev24"
export ROS_DOMAIN_ID=53 PYTHONPATH="$W/src" ECO65_TIMING=1
cd "$W"
KIND=$1; shift; PASS=${PASS:-1}
declare -A TREE=([d480b523]=20261217-3dd040c [a3d790dc]=20261217-3dd040c)
declare -A DET=([b94860c7]=0 [470c5790]=1 [cf821db5]=1 [6264ddda]=0 [aa9afe8c]=0 [1d1bddc7]=0 [d480b523]=1 [a3d790dc]=0)
for t in "$@"; do
  tree=${TREE[$t]:-20261217-3dd040c-gate80}; base=gate80; [ "$tree" = 20261217-3dd040c ] && base=j1
  order="off on"; [ $((PASS % 2)) -eq 0 ] && order="on off"
  for mode in $order; do
    if pgrep -f "unloading_sim.workbench.continuous.ui" >/dev/null || pgrep -f "single_carton.ui" >/dev/null; then
      echo "FIELD UI RUNNING - STOP"; exit 3; fi
    cfg=$S/cfg/${base}_${mode}.json; [ "$KIND" = det ] && cfg=$S/cfg/${base}_det_${mode}.json
    dir=$S/out/$KIND-p$PASS/$t-$mode; out=$dir/plan
    [ -d "$out" ] && { echo "skip $out"; continue; }
    mkdir -p "$dir"
    echo "=== $KIND p$PASS $t $mode $(date +%T)"
    nice -n 5 timeout 1800 .venv-workbench/bin/python -B tools/replay_single_carton_record.py \
      "$(ls -d /home/jd/eco65-field/$tree/outputs/single_carton/$t*)" --config "$cfg" \
      --frozen-scene --targets ${DET[$t]} --plan-cycle-entry --prewarm-workers --output "$out" > "$dir/replay.log" 2>&1
    echo "exit $? $(date +%T)"; grep -E "^plan_cycle_entry|plan_cycle_entry_error" "$dir/replay.log" | cut -c1-300
  done
done
