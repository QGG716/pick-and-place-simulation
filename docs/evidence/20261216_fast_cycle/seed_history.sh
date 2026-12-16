#!/bin/bash
# Fill a new field tree's history stores (cross-cycle-inheritance.json, release-side-cache.json) from the five recorded
# looks of field job 252594fe, replayed offline with the tree's own code and D435i variant, so that the first field job
# already starts from earlier plans. Seeds, order and release-side solutions only: every check runs on the live task.
# Run before the tree is used the first time. Usage: seed_history.sh TREE WORK_DIR [RECORDS_DIR]
set -eu
TREE=$1; WORK=$2; REC=${3:-/home/jd/eco65-field/20261215-90b7300/outputs/single_carton}
C="$TREE/outputs/workbench/single_carton.field_obsR_20261216_fast_cycle.json"; DST="$TREE/outputs/single_carton"
pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null && { echo "a workbench window is open"; exit 1; }
[ -e "$WORK" ] && { echo "exists: $WORK"; exit 1; }
mkdir -p "$WORK"; cd "$TREE"
export M710_MOVEIT_INSTALL_PREFIX="/home/jd/下载/code/eco65 pick and place/install/moveit-dev21" ROS_DOMAIN_ID=57 PYTHONPATH="$TREE/src" PYTHONDONTWRITEBYTECODE=1
PY="$TREE/.venv-workbench/bin/python"; FRAMES="c0d5b8a2 bc1cdff8 73e65f22 9d762683 805b8a97"
for f in $FRAMES; do
  "$PY" tools/replay_single_carton_record.py "$(ls -d "$REC/$f"*)" --config "$C" --output "$WORK/scene-$f" --scene-only > "$WORK/scene-$f.log" 2>&1
done
for pass in 1 2; do for f in $FRAMES; do
  "$PY" tools/batch_feasibility.py "$WORK/scene-$f" --config "$C" --output "$WORK/pass$pass-$f" --stores "$WORK/stores" > "$WORK/pass$pass-$f.log" 2>&1
  echo "pass $pass $f load $(cut -d' ' -f1 /proc/loadavg): $(grep -o '"outcome": "[A-Z_]*", "planning_s": [0-9.]\{4\}' "$WORK/pass$pass-$f.log" | tr '\n' ' ')"
done; [ $pass = 1 ] && cp -r "$WORK/stores" "$WORK/stores-pass1"; done
"$PY" - "$WORK/stores-pass1" "$DST" <<'PY'
import json, shutil, sys
from pathlib import Path
src, dst = map(Path, sys.argv[1:])
d = json.loads((src / 'cross-cycle-inheritance.json').read_text())
for k, e in enumerate(d['entries']):
    e['task_id'] = f'offline-seed-252594fe-{k + 1}-{e["task_id"]}'
for name in ('cross-cycle-inheritance.json', 'release-side-cache.json'):
    assert not (dst / name).exists(), f'{dst / name} exists'
(dst / 'cross-cycle-inheritance.json').write_text(json.dumps(d))
shutil.copy2(src / 'release-side-cache.json', dst / 'release-side-cache.json')
print('seeded', len(d['entries']), 'earlier plans and', len(json.loads((dst / 'release-side-cache.json').read_text())['ik']), 'release points into', dst)
PY
