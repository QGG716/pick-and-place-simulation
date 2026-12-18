#!/bin/bash
set -eu
D=$(cd "$(dirname "$0")" && pwd)
cd /home/jd/eco65-measure/20261218-eec482e
git diff --quiet eec482ed -- src ros2 tools/batch_feasibility.py
python3 - "$D" <<'PY'
import json,sys
from pathlib import Path as P
cfg=next(P('outputs/workbench').glob('single_carton.field_obsR_20261218_merged_gemini335l.calib-*.json'))
j=json.loads(cfg.read_text())
pl=j['contact_search']['top_contact']['placement']
assert pl['max_placements']==1
pl['max_placements']=2
pl['max_placements_basis']='Offline sensitivity test on frame 06e49d08 only, no execution'
(P(sys.argv[1])/'offline_cap2.json').write_text(json.dumps(j,ensure_ascii=False,indent=1))
PY
if pgrep -af '^\S*python[0-9.]* (-u )?-m unloading_sim.workbench.*ui ' >/dev/null; then echo 'Field UI active'; exit 2; fi
export ROS_DOMAIN_ID=83 ECO65_TIMING=1 M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev24" PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src"
nice -n 10 timeout 540 .venv-workbench/bin/python -B tools/batch_feasibility.py replay-20261218/scene-after/06e49d08 --config "$D/offline_cap2.json" --output "$D/frame06_cap2" --max-cartons 2 
