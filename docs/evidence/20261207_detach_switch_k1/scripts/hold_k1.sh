#!/bin/bash
# 2026-12-07: keep the k1 0a runner stopped (SIGSTOP while it sits in its field-UI wait loop, no replay running) until
# the field UI is closed AND no other offline measurement / pytest has run for QUIET s (连续作业 3 announced pytest and
# 1-3 batch_feasibility replays of be8ad081 right after the user closes the field UI; 12:12 another session's
# face-unloading simulation groups), or until resume.flag exists.
# Usage: hold_k1.sh RUNNER_PID [QUIET_S=180]
Q="/home/jd/下载/code/eco65 pick and place/outputs/software-gap-20261203/q20261207k1-ee0889a"
RUN=$1; QUIET=${2:-180}; FLAG="$Q/resume.flag"; LOG="$Q/hold.log"
busy() { pgrep -af "python (-u )?-m unloading_sim.workbench|replay_single_carton_record|batch_feasibility|perception_path_bench|e2e_fake_io_job|machine_equivalence|pytest|colcon|m710_clearance_test|check_eco65_single_carton_native|simulate_eco65_face_unloading" \
         | grep -v q20261207k1 | grep -v pgrep | grep -q .; }
kids() { pgrep -P "$RUN" -l | grep -v sleep | grep -q .; }
if [ "$(ps -o stat= -p "$RUN" | cut -c1)" != T ]; then
  if kids; then echo "$(date +%T) runner $RUN has a non-sleep child - not stopping" >> "$LOG"; exit 1; fi
  kill -STOP "$RUN"
fi
echo "$(date +%T) runner $RUN held (resume after $QUIET s quiet or resume.flag)" >> "$LOG"
quiet=0
while [ ! -e "$FLAG" ] && [ $quiet -lt "$QUIET" ]; do
  if busy; then quiet=0; else quiet=$((quiet+10)); fi
  sleep 10
done
kill -CONT "$RUN" && echo "$(date +%T) runner $RUN resumed ($( [ -e "$FLAG" ] && echo flag || echo "$QUIET s quiet"))" >> "$LOG"
