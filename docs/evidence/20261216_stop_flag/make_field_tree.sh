#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261216-<COMMIT> (user 2026-12-16 "修复并建新树") from the scissor-lift tree
# 20261216-ce0cc43 (read only there, its UI may be running): code = COMMIT, everything else the same - symlinks, the files
# of outputs/workbench (the lift height calibration and the Gemini calibration written there included, times kept), the
# calibration folder, outputs/eco65_native - with the tree path rewritten (checked). Records are not copied. start-field.sh
# is ce0cc43's with this tree's path and a new header. start.sh is not touched. Usage: make_field_tree.sh COMMIT
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
REF=/home/jd/eco65-field/20261216-ce0cc43
TREE=/home/jd/eco65-field/20261216-$COMMIT
[ -e "$TREE" ] && { echo "exists: $TREE"; exit 1; }
[ -d "$MAIN/install/moveit-dev21" ] || { echo "missing install/moveit-dev21"; exit 1; }
cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" >/dev/null && (cd "$TREE" && git lfs checkout >/dev/null)
(cd "$REF" && find . -maxdepth 4 -type l -not -path './.git/*' -not -path './outputs/single_carton/*' -printf '%P\t%l\n') |
while IFS=$'\t' read -r rel target; do
  [ -e "$TREE/$rel" ] || [ -L "$TREE/$rel" ] && continue
  mkdir -p "$(dirname "$TREE/$rel")"; ln -s "$target" "$TREE/$rel"
done
mkdir -p "$TREE/outputs/workbench" "$TREE/outputs/single_carton" "$TREE/outputs/eco65_native"
for f in "$REF"/outputs/workbench/*; do
  b=$(basename "$f"); [ -f "$f" ] && [ ! -L "$f" ] || continue
  cp -a "$f" "$TREE/outputs/workbench/$b"
done
cp -a "$REF/outputs/single_carton/calibration" "$TREE/outputs/single_carton/"
cp -an "$REF/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
python3 - "$REF" "$TREE" "$COMMIT" <<'PY'
import json, os, sys
from pathlib import Path
ref, tree, commit = sys.argv[1:]
for f in sorted(Path(tree, 'outputs/workbench').glob('*.json')):
    text = f.read_text(encoding='utf-8')
    if ref in text:
        new = text.replace(ref, tree); st = f.stat()
        assert json.loads(new.replace(tree, ref)) == json.loads(text), f
        f.write_text(new, encoding='utf-8'); os.utime(f, (st.st_atime, st.st_mtime))   # the calibration is chosen by its time
name = ref.rsplit('/', 1)[-1]
lines = Path(ref, 'start-field.sh').read_text(encoding='utf-8').split('\n')
start = lines.index('set -u')
old = [l for l in lines[1:start] if '启动：' not in l and '界面运行时' not in l]
header = ['#!/bin/bash',
    f'# 2026-12-16 晚 现场树：代码 = 提交 {commit}（分支 feat/eco65-lift-field-20261216，未推送）；install/moveit-dev21、ROS 域 42 未变。用户 "修复并建新树"。',
    f'# = {name}（带剪叉升降）只加一处修复：按过"停止"之后，再点"开始作业"或"规划"不再被上一次停止取消',
    '#   （以前每个作业都在规划开始前以"所有候选箱都没有完整计划：CANCELLED"结束，只能重启界面；作业 14347a97、162ea07a）。',
    '#   点了之后再按的停止照样有效；任务进行中、可能持箱、停止未确认时不清除。配置和标定（升降高度、Gemini 外参）与那棵树相同。',
    '# 注意：升降高度标定是 1:1 的一点标定（板子 35 mm = 整体 423 mm），板子的毫米数实际是真实高度的 1.5 倍（固件待改），',
    '#   所以只在板子读数 35 mm 附近作业；固件改好后重新标定一次。',
    f'# 以下为上一棵树 {name} 的说明（仍然有效）：'] + old + [
    f'# 启动：bash {tree}/start-field.sh （先做只读检查，通过后才打开界面；加 --check-only 只检查）。',
    '# 界面运行时不要改动本目录任何文件（计划会失效；标定面板写出的新配置文件、升降高度标定除外）。日志写到 /home/jd/eco65-field/logs/。']
body = '\n'.join(('T=' + tree) if l.startswith('T=') else l for l in lines[start:])
assert ref not in body and body.count('\nT=' + tree + '\n') == 1 and 'moveit-dev21' in body and 'ROS_DOMAIN_ID=42' in body
out = Path(tree, 'start-field.sh'); out.write_text('\n'.join(header) + '\n' + body, encoding='utf-8'); out.chmod(0o755)
PY
bash -n "$TREE/start-field.sh"
echo "$TREE"
