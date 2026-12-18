#!/bin/bash
# Step 0 baseline: deterministic pass (plan comparison reference) then two normal timing passes in opposite order.
D="$(cd "$(dirname "$0")" && pwd)"
F="06e49d08 02644182 a3d790dc b94860c7 470c5790 d480b523 cf821db5 6264ddda 1d1bddc7 aa9afe8c 5f4f17a7 7b4c0b09 420b3d54"
BASE=single_carton.field_obsR_20261218_merged_gemini335l.calib-20261216-144109-5bf5f7.json
DET=single_carton.field_obsR_20261218_merged_gemini335l_det.calib-20261216-144109-5bf5f7.json
"$D/run_replays.sh" base-det "$DET" moveit-dev25 $F
"$D/run_replays.sh" base-n1 "$BASE" moveit-dev25 $F
"$D/run_replays.sh" base-n2 "$BASE" moveit-dev25 --reverse $F
