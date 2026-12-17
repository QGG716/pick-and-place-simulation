#!/bin/bash
# Prepare an isolated tree. Never stop or modify a running field UI.
set -euo pipefail
SOURCE='/home/jd/eco65-field/20261217-3dd040c-gate80'
ROOT='/home/jd/下载/code/eco65 pick and place/outputs/fast-cycle-20261216'
TREE='/home/jd/eco65-field/20261217-clipped-right'
test ! -e "$TREE"
GIT_LFS_SKIP_SMUDGE=1 git -C "$ROOT" worktree add --detach "$TREE" HEAD
(cd "$TREE" && git lfs checkout >/dev/null)
python3 - "$SOURCE" "$TREE" <<'PY'
import json
import os
import shutil
import sys
from pathlib import Path

source, tree = map(Path, sys.argv[1:])
for link in source.rglob('*'):
    if not link.is_symlink():
        continue
    relative = link.relative_to(source)
    if '.git' in relative.parts or 'single_carton' in relative.parts:
        continue
    target = tree / relative
    if not target.exists() and not target.is_symlink():
        target.parent.mkdir(parents=True, exist_ok=True)
        target.symlink_to(os.readlink(link))
for relative in ('outputs/workbench', 'outputs/eco65_native', 'outputs/single_carton/calibration'):
    target = tree / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(source / relative, target, dirs_exist_ok=True, symlinks=True)
for name in ('cross-cycle-inheritance.json', 'release-side-cache.json'):
    path = source / 'outputs/single_carton' / name
    if path.is_file():
        shutil.copy2(path, tree / 'outputs/single_carton' / name)
for path in (tree / 'outputs/workbench').glob('*.json'):
    original = path.read_text(encoding='utf-8')
    if str(source) in original:
        changed = original.replace(str(source), str(tree))
        json.loads(changed)
        path.write_text(changed, encoding='utf-8')
PY
python3 "$ROOT/docs/evidence/20261217_clipped_right/make_variant.py" "$TREE/outputs/workbench"
python3 - "$SOURCE" "$TREE" <<'PY'
import sys
from pathlib import Path
source, tree = map(Path, sys.argv[1:])
old = (source / 'start-field.sh').read_text(encoding='utf-8')
new = old.replace(str(source), str(tree)).replace(
    'single_carton.field_obsR_20261217_gate80_right',
    'single_carton.field_obsR_20261217_clipped_right')
assert new != old and str(source) + '/' not in new
target = tree / 'start-field.sh'
target.write_text(new, encoding='utf-8')
target.chmod(0o755)
PY
echo "$TREE"
