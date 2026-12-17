#!/bin/bash
# Copy the latest code into an isolated field tree; leave a running tree untouched.
# Usage: bash make_field_tree.sh
set -euo pipefail
MAIN='/home/jd/下载/code/eco65 pick and place'
REF='/home/jd/eco65-field/20261217-3dd040c'
TREE='/home/jd/eco65-field/20261217-3dd040c-gate80'
WT="$MAIN/outputs/fast-cycle-20261216"
test ! -e "$TREE"
GIT_LFS_SKIP_SMUDGE=1 git -C "$MAIN" worktree add --detach "$TREE" 3dd040c0
(cd "$TREE" && git lfs checkout >/dev/null)
python3 - "$REF" "$TREE" <<'PY'
import json
import os
import shutil
import sys
from pathlib import Path

ref, tree = map(Path, sys.argv[1:])
for link in ref.rglob('*'):
    if not link.is_symlink():
        continue
    relative = link.relative_to(ref)
    if '.git' in relative.parts or 'single_carton' in relative.parts:
        continue
    target = tree / relative
    if not target.exists() and not target.is_symlink():
        target.parent.mkdir(parents=True, exist_ok=True)
        target.symlink_to(os.readlink(link))
for relative in ('outputs/workbench', 'outputs/eco65_native', 'outputs/single_carton/calibration'):
    source, target = ref / relative, tree / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(source, target, dirs_exist_ok=True, symlinks=True)
for name in ('cross-cycle-inheritance.json', 'release-side-cache.json'):
    source = ref / 'outputs/single_carton' / name
    if source.is_file():
        shutil.copy2(source, tree / 'outputs/single_carton' / name)
for path in (tree / 'outputs/workbench').glob('*.json'):
    original = path.read_text(encoding='utf-8')
    if str(ref) in original:
        changed = original.replace(str(ref), str(tree))
        json.loads(changed)
        path.write_text(changed, encoding='utf-8')
PY
python3 "$WT/docs/evidence/20261217_gate80_right/make_variant.py" "$TREE/outputs/workbench"
python3 - "$REF" "$TREE" <<'PY'
import sys
from pathlib import Path
ref, tree = map(Path, sys.argv[1:])
old = (ref / 'start-field.sh').read_text(encoding='utf-8')
header, body = old.split('set -u', 1)
body = ('set -u' + body).replace(str(ref), str(tree)).replace(
    'single_carton.field_obsR_20261217_j1_first',
    'single_carton.field_obsR_20261217_gate80_right')
new = ('#!/bin/bash\n# 2026-12-17: fifth-layer right carton upper-arm gate 60 -> 80 degrees '
       '(job 89134528); code 3dd040c, native dev23; other checks unchanged.\n'
       + header.removeprefix('#!/bin/bash\n') + body)
target = tree / 'start-field.sh'
target.write_text(new, encoding='utf-8')
target.chmod(0o755)
assert str(ref) + '/' not in body
PY
echo "$TREE"
