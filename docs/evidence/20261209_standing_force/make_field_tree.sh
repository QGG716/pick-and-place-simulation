#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261209-<COMMIT> from the running field tree 20261208-bf91403 (read only
# there): same symlinks (.venv*, build, install, assets/layout, outputs/* -> main tree), the same real outputs/workbench
# files (remote_detector / remote_vlm local.json of the current GPU server, the multi_type variant) and calibration.
# The variant is copied with only the tree path changed (checked: identical to the reference otherwise); start-field.sh
# is the reference script with this tree and a new header. Never touches a running field tree. Usage: make_field_tree.sh COMMIT
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
REF=/home/jd/eco65-field/20261208-bf91403
TREE=/home/jd/eco65-field/20261209-$COMMIT
V=single_carton.field_obsR_20261208_multi_type.json
[ -e "$TREE" ] && { echo "exists: $TREE"; exit 1; }
cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" >/dev/null && (cd "$TREE" && git lfs checkout >/dev/null)
# symlinks of the reference tree (outside .git and the task records)
(cd "$REF" && find . -maxdepth 4 -type l -not -path './.git/*' -not -path './outputs/single_carton/*' -printf '%P\t%l\n') |
while IFS=$'\t' read -r rel target; do
  [ -e "$TREE/$rel" ] || [ -L "$TREE/$rel" ] && continue
  mkdir -p "$(dirname "$TREE/$rel")"; ln -s "$target" "$TREE/$rel"
done
# real (untracked, ignored) files of the reference tree's outputs/workbench, and the calibration
mkdir -p "$TREE/outputs/workbench" "$TREE/outputs/single_carton"
for f in "$REF"/outputs/workbench/*; do b=$(basename "$f"); [ -L "$f" ] && continue; [ -e "$TREE/outputs/workbench/$b" ] || cp -a "$f" "$TREE/outputs/workbench/$b"; done
cp -a "$REF/outputs/single_carton/calibration" "$TREE/outputs/single_carton/"
cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
# the field variant: the reference tree's file with its own tree path replaced by this tree (extrinsics inside this tree)
python3 - "$REF/outputs/workbench/$V" "$TREE/outputs/workbench/$V" "$REF" "$TREE" <<'EOF'
import json, sys
src, dst, ref, tree = sys.argv[1:]
text = open(src, encoding='utf-8').read()
assert ref in text, 'reference tree path not in the variant'
new = text.replace(ref, tree)
assert json.loads(new.replace(tree, ref)) == json.loads(text)          # nothing but the path changed
open(dst, 'w', encoding='utf-8').write(new)
print('variant: %d occurrence(s) of the tree path replaced' % text.count(ref))
EOF
grep -q "$TREE/outputs/single_carton/calibration" "$TREE/outputs/workbench/$V"
# start-field.sh: the reference tree's script with this tree and a new header (variant and dev20 unchanged)
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$V" <<'EOF'
import sys
src, dst, tree, commit, variant = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
start = lines.index('set -u')
old_header = lines[1:start]
header = ['#!/bin/bash',
          f'# 2026-12-09 现场树：代码 = 提交 {commit}（分支 fix/eco65-standing-force-after-stop-20261209 = 20261208-bf91403 的 80cbcbf',
          '# + 停止后"立即重新观测"不再被作废的修复；未合并、未推送）。配置、原生规划进程 install/moveit-dev20 与 20261208-bf91403 相同。',
          '# 修复：一轮停在失败/已停止状态后，点"立即重新观测"或开新作业，常驻观测会真正重新取景并就绪（以前每次构建都被作废，',
          '# 只能重启界面；现场 2026-12-09 14:24 任务 b767173e）。运动中、可能持箱、停止未确认时仍不观测。',
          '# 开机前请关掉不用的程序（Edge、飞书、ChatGPT、Grok、Firefox 等）：14:24 的 SDK_SEND_OVERRUN 停机时电脑内存已耗尽（OOM）。',
          '# 以下为上一棵树 20261208-bf91403 的说明（多箱型等，仍然有效）：'] + \
         ['# ' + l[2:] if l.startswith('# ') else l for l in old_header
          if '启动：' not in l and '界面运行时' not in l] + \
         [f'# 启动：bash /home/jd/eco65-field/start.sh （或 bash {tree}/start-field.sh；先做只读检查，通过后才打开界面）。',
          '# 界面运行时不要改动本目录任何文件（计划会失效）。日志写到 /home/jd/eco65-field/logs/。']
body = lines[start:]
old_t = [l for l in body if l.startswith('T=')][0]
body = [('T=' + tree) if l == old_t else l for l in body]
text = '\n'.join(header + body)
assert 'moveit-dev20' in text and variant in text and 'T=' + tree in text and '20261208-bf91403/' not in '\n'.join(body)
open(dst, 'w', encoding='utf-8').write(text)
EOF
chmod +x "$TREE/start-field.sh"
echo "$TREE"
