#!/bin/bash
# Offline replays of the third-layer fix (no device, nothing executable). Refuses to run while the field UI is open: a replay
# takes most of the CPU and broke two real cycles on 2026-12-01. Usage: run_replays.sh OUTPUT_DIR VARIANT_DIR [NAME ...]
# VARIANT_DIR holds make_variant.py's files. Names: old4 new4 new4full new4-90 share20 right4 left-1214 left-1215 round1 round2 round3 (default: all).
set -u
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton\.plan_process" | grep -q .; }
if ui; then echo "现场界面还开着，不重放。"; exit 3; fi
HERE=$(cd "$(dirname "$0")/../../.." && pwd); OUT=$1; V=$2; shift 2
F=/home/jd/eco65-field; R=$F/20261216-f03c7c1/outputs; LIFT=$R/workbench/single_carton.field_obsR_20261216_eight_lift_gemini335l.calib-20261216-144109-5bf5f7.json
NEW=$V/single_carton.field_obsR_20261216_third_layer_gemini335l.calib-20261216-144109-5bf5f7.json; D435=$V/single_carton.field_obsR_20261216_third_layer.json
export M710_MOVEIT_INSTALL_PREFIX="/home/jd/下载/code/eco65 pick and place/install/moveit-dev21" ROS_DOMAIN_ID=77 PYTHONPATH="$HERE/src" PYTHONDONTWRITEBYTECODE=1
cd "$HERE"; mkdir -p "$OUT"
[ -e outputs/workbench/lift_calibration.local.json ] || cp -p "$R/workbench/lift_calibration.local.json" outputs/workbench/
run() { name=$1; record=$2; config=$3; shift 3
  [ -e "$OUT/$name" ] && { echo "exists: $OUT/$name"; return; }
  echo "== $name $(date +%T)"
  setsid .venv-workbench/bin/python tools/replay_single_carton_record.py "$record" --config "$config" --output "$OUT/$name" --plan-cycle-entry --prewarm-workers "$@" > "$OUT/$name.log" 2>&1 &
  local p=$!
  # Stop at once (only this replay's own process group) when somebody opens the field UI meanwhile.
  while kill -0 $p 2>/dev/null; do if ui; then kill -TERM -- -$p; sleep 1; kill -KILL -- -$p 2>/dev/null; echo "现场界面打开了，重放已中止。"; exit 3; fi; sleep .2; done
  wait $p; echo "   exit $? $(date +%T)"; tail -2 "$OUT/$name.log" | cut -c1-400; }
J=$R/single_carton; NOCOARSE=$OUT/no-coarse.json
python3 - "$NEW" "$NOCOARSE" <<'PY'
import json, sys
c = json.load(open(sys.argv[1])); c.pop('transfer_line_coarse_check'); json.dump(c, open(sys.argv[2], 'w'), ensure_ascii=False)
PY
for n in ${@:-old4 new4 new4full new4-90 share20 right4 left-1214 left-1215 round1 round2 round3}; do case $n in
  old4) run old4 $J/06e49d08a2124e97bf8372b80229e344 "$LIFT" --targets 0,1 ;;
  new4) run new4 $J/06e49d08a2124e97bf8372b80229e344 "$NEW" --targets 0,1 ;;
  new4full) run new4full $J/06e49d08a2124e97bf8372b80229e344 "$NOCOARSE" --targets 0,1 ;;   # same verdicts as new4?
  new4-90) run new4-90 $J/06e49d08a2124e97bf8372b80229e344 "$NEW" --targets 0,1 --planning-deadline-s 90 ;;   # the field's deadline and time share
  share20) run share20 $J/06e49d08a2124e97bf8372b80229e344 "$NEW" --targets 0,1 --planning-deadline-s 40 ;;   # left carton cut at its 20 s share, right one follows?
  right4) run right4 $J/06e49d08a2124e97bf8372b80229e344 "$NEW" --targets 1 ;;
  left-1214) run left-1214 $F/20261214-fbe072a/outputs/single_carton/c6da7e59553e4aa8abe76fbcf883db53 "$D435" ;;
  left-1215) run left-1215 $F/20261215-90b7300/outputs/single_carton/9d762683816e42f1b76de9a9d1d997b8 "$D435" ;;
  round1) run round1 $J/79ad42bb279a4fabab23003648f017e7 "$NEW" --targets 0 ;;
  round2) run round2 $J/e742db60418f4480a83beaaebb8ccaed "$NEW" --targets 1,0 ;;
  round3) run round3 $J/a5e384e8ec684980b7fdf3ef4a74195b "$NEW" --targets 0,3 ;;
  *) echo "unknown: $n"; exit 2 ;; esac; done
