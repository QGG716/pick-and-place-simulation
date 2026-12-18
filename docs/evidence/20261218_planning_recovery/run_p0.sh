#!/bin/bash
# P0 offline control (task 3.2 / 5.2): frame 06e49d08 from the first carton, two cartons in one batch.
#   full search:  base (cap 1) / cap2 (fixed cap 2, offline copy) / recover (top_placement_recovery)
#   20 s budget:  the second carton planned as an in-batch preplan with the continuous job's absolute deadline
#                 (continuous_job.batch.preplan_budget max_s 20, tools/batch_feasibility.py --preplan-deadline-s 20)
# Serial; takes the shared timing lock (/home/jd/eco65-measure/timing.lock) so that no other session's timing overlaps.
# usage: [FULL_MODES="base cap2 recover"] [BUDGET_MODES="base cap2 recover"] run_p0.sh OUTPUT_DIR [ROUNDS]  (empty = skip)
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
CODE=$(cd "$HERE/../../.." && pwd)
OUT=$1; ROUNDS=${2:-1}
TIMING_LOCK=/home/jd/eco65-measure/timing.lock; NAME=codex-planning-20261218
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -v -- "--ui-smoke" | grep -q .; }
while ui; do sleep 30; done      # never while the field UI runs
while [ -f "$TIMING_LOCK" ]; do
  read -r name other _ < "$TIMING_LOCK"
  [ "$name" = "$NAME" ] && break
  kill -0 "$other" 2>/dev/null || break
  sleep 20
done
echo "$NAME $$ $(date '+%F %T')" > "$TIMING_LOCK"
trap '[ -f "$TIMING_LOCK" ] && read -r n _ < "$TIMING_LOCK" && [ "$n" = "$NAME" ] && rm -f -- "$TIMING_LOCK"' EXIT
uptime
cd "$CODE"
FULL_MODES=${FULL_MODES-base cap2 recover}; BUDGET_MODES=${BUDGET_MODES-base cap2 recover}
[ -n "$FULL_MODES" ] && python3 "$HERE/replay.py" --code "$CODE" --baseline "$CODE/outputs/compare/base" --output "$OUT/full" \
  --rounds "$ROUNDS" --tasks 06e49d08 --modes $FULL_MODES
[ -n "$BUDGET_MODES" ] && python3 "$HERE/replay.py" --code "$CODE" --baseline "$CODE/outputs/compare/base" --output "$OUT/budget20" \
  --rounds "$ROUNDS" --tasks budget --modes $BUDGET_MODES
uptime
