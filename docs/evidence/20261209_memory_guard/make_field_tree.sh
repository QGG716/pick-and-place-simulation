#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261209-<COMMIT> from the field tree 20261209-5f64ab1 (read only there):
# same symlinks, the same real outputs/workbench files and calibration; its multi_type variant copied with only the
# tree path changed (checked), then the new variant single_carton.field_obsR_20261209_memory_press15.json generated
# from it (make_variant.py: memory_guard + approach 15 mm); start-field.sh is the reference script with this tree,
# the new variant and a new header (dev20 unchanged). Never touches a running field tree. Usage: make_field_tree.sh COMMIT
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
REF=/home/jd/eco65-field/20261209-5f64ab1
TREE=/home/jd/eco65-field/20261209-$COMMIT
OLD=single_carton.field_obsR_20261208_multi_type.json
V=single_carton.field_obsR_20261209_memory_press15.json
[ -e "$TREE" ] && { echo "exists: $TREE"; exit 1; }
cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" >/dev/null && (cd "$TREE" && git lfs checkout >/dev/null)
(cd "$REF" && find . -maxdepth 4 -type l -not -path './.git/*' -not -path './outputs/single_carton/*' -printf '%P\t%l\n') |
while IFS=$'\t' read -r rel target; do
  [ -e "$TREE/$rel" ] || [ -L "$TREE/$rel" ] && continue
  mkdir -p "$(dirname "$TREE/$rel")"; ln -s "$target" "$TREE/$rel"
done
mkdir -p "$TREE/outputs/workbench" "$TREE/outputs/single_carton"
for f in "$REF"/outputs/workbench/*; do b=$(basename "$f"); [ -L "$f" ] && continue; [ -e "$TREE/outputs/workbench/$b" ] || cp -a "$f" "$TREE/outputs/workbench/$b"; done
cp -a "$REF/outputs/single_carton/calibration" "$TREE/outputs/single_carton/"
cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
python3 - "$REF/outputs/workbench/$OLD" "$TREE/outputs/workbench/$OLD" "$REF" "$TREE" <<'EOF'
import json, sys
src, dst, ref, tree = sys.argv[1:]
text = open(src, encoding='utf-8').read()
assert ref in text, 'reference tree path not in the variant'
new = text.replace(ref, tree)
assert json.loads(new.replace(tree, ref)) == json.loads(text)
open(dst, 'w', encoding='utf-8').write(new)
EOF
grep -q "$TREE/outputs/single_carton/calibration" "$TREE/outputs/workbench/$OLD"
python3 "$TREE/docs/evidence/20261209_memory_guard/make_variant.py" "$TREE/outputs/workbench/$OLD" "$TREE/outputs/workbench/$V"
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$OLD" "$V" <<'EOF'
import sys
src, dst, tree, commit, old, variant = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
start = lines.index('set -u')
old_header = lines[1:start]
header = ['#!/bin/bash',
          f'# 2026-12-09 晚 现场树：代码 = 提交 {commit}（分支 fix/eco65-standing-force-after-stop-20261209；未合并、未推送）；原生 dev20 未变。',
          f'# 配置 {variant} = 上一棵树的 {old} 再加（用户决定 2026-12-09）：',
          '#   - 内存防护（"内存耗尽导致停机这一点，要从软件上加防护"）：执行进程锁内存（锁不住不发运动）；可用内存 < 4 GiB 不启动循环',
          '#     （计划仍有效，关掉别的程序后再点执行）；运动中可用内存 < 2 GiB 取消下一箱预规划（留到下一次观测）；规划进程和规划 worker',
          '#     的 OOM 优先级调高（万一内存耗尽先杀规划，不杀界面和执行进程）。4 / 2 GiB 和 500 是实施者取值，待用户确认。',
          '#   - 接近段吸盘再多压 5 mm（"接近段需要吸盘再多压向箱体5mm，你改一下标定文件"）：外参现场修正 distance_m 0.010 -> 0.015 m',
          '#     （外参文件本身不变；所有测得的点沿相机朝向远 15 mm，包括邻箱和下层箱）。',
          '# 以下为上一棵树的说明（仍然有效）：'] + \
         [l for l in old_header if '启动：' not in l and '界面运行时' not in l and not l.startswith('#!/')] + \
         [f'# 启动：bash /home/jd/eco65-field/start.sh （或 bash {tree}/start-field.sh；先做只读检查，通过后才打开界面）。',
          '# 界面运行时不要改动本目录任何文件（计划会失效）。日志写到 /home/jd/eco65-field/logs/。']
body = lines[start:]
body = [('T=' + tree) if l.startswith('T=') else l for l in body]
cfg = [l for l in body if l.startswith('CFG=')]
assert len(cfg) == 1 and old in cfg[0]
body = [l.replace(old, variant) if l.startswith('CFG=') else l for l in body]
text = '\n'.join(header + body)
assert 'moveit-dev20' in text and 'T=' + tree in text and variant in text and '20261209-5f64ab1/' not in '\n'.join(body)
open(dst, 'w', encoding='utf-8').write(text)
EOF
chmod +x "$TREE/start-field.sh"
echo "$TREE"
