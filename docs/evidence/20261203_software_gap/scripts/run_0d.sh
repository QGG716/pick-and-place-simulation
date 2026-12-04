#!/bin/bash
# 0d (2026-12-03): fake-IO continuous job on the real TaskManager/ContinuousJob/Cycle/standing thread.
# Motion: instant (scale 0) or target (whole cycle ~3.5 s: 3.5 / 66.1 s of field plan 98dc1d9d).
# Software work: none (scheduling only) or field-like sleeps (detect 2.8 s, scene 0.7 s, plan 8.5 s).
cd "/home/jd/下载/code/eco65 pick and place"
O=${O:-outputs/software-gap-20261203/0d}
PY=.venv-workbench/bin/python
NEW="--wait-position BEFORE_TRANSFER --after-cycle RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE"
FIELD="--detect-s 2.8 --scene-s 0.7 --plan-s 8.5"
run() { name=$1; shift; [ -f $O/$name/fake-job-result.json ] && return; rm -rf $O/$name; timeout 900 $PY tools/software_gap_fake_job.py --output $O/$name --boxes 5 "$@" > $O/$name.log 2>&1; echo "$name exit $?"; }
mkdir -p $O
run base-instant
run new-instant $NEW
run base-target --motion-scale 0.053
run new-target --motion-scale 0.053 $NEW
run base-instant-field $FIELD
run new-instant-field $NEW $FIELD
run base-target-field --motion-scale 0.053 $FIELD
run new-target-field --motion-scale 0.053 $NEW $FIELD
echo ALL_DONE_SINGLE
# batch mode (6c-6e), 2026-12-03 afternoon
BATCH="$NEW --batch"
run batch-target-field --motion-scale 0.053 $BATCH $FIELD --preplan-s 8.5
run batch-target-goal --motion-scale 0.053 $BATCH --detect-s 0.5 --scene-s 0.5 --plan-s 2.4 --preplan-s 2.4
run batch-current-field --motion-scale 1.0 $BATCH $FIELD --preplan-s 8.5
echo ALL_DONE_BATCH
# 2026-12-04: batches of 2 per frame (field 0f) for G_batch, and the current motion over the 300 s frame limit
run batch2-target-goal --motion-scale 0.053 $BATCH --per-frame 2 --boxes 6 --detect-s 0.5 --scene-s 0.5 --plan-s 2.4 --preplan-s 2.4
run batch2-target-field --motion-scale 0.053 $BATCH --per-frame 2 --boxes 6 $FIELD --preplan-s 8.5
run batch2-current-field --motion-scale 1.0 $BATCH --per-frame 2 --boxes 4 $FIELD --preplan-s 8.5 --timeout-s 900
run batch6-current-field --motion-scale 1.0 $BATCH --boxes 6 $FIELD --preplan-s 8.5 --timeout-s 900
echo ALL_DONE_BATCH2
