#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261209-<COMMIT> from the field tree 20261209-ecfa1c1 (read only there):
# same symlinks, the same real outputs/workbench files and calibration; its memory_press15 variant copied with only the
# tree path changed (checked), then the new variant single_carton.field_obsR_20261209_direct_edge_press15.json generated
# from it (make_variant.py: batch.next_carton_start RELEASE_POSE_DIRECT + release_pose.edge_alignment); start-field.sh is
# the reference script with this tree, the new variant and a new header (dev20 unchanged). Never touches a running field
# tree. Usage: make_field_tree.sh COMMIT
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
REF=/home/jd/eco65-field/20261209-ecfa1c1
TREE=/home/jd/eco65-field/20261209-$COMMIT
OLD=single_carton.field_obsR_20261209_memory_press15.json
V=single_carton.field_obsR_20261209_direct_edge_press15.json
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
# Every variant copied from the reference names the reference's calibration: rewrite the tree path (checked).
for f in "$TREE"/outputs/workbench/*.json; do
python3 - "$f" "$REF" "$TREE" <<'PY'
import json, sys
path, ref, tree = sys.argv[1:]
text = open(path, encoding='utf-8').read()
if ref in text:
    new = text.replace(ref, tree)
    assert json.loads(new.replace(tree, ref)) == json.loads(text)
    open(path, 'w', encoding='utf-8').write(new)
PY
done
grep -q "$TREE/outputs/single_carton/calibration" "$TREE/outputs/workbench/$OLD"
python3 "$TREE/docs/evidence/20261209_direct_next/make_variant.py" "$TREE/outputs/workbench/$OLD" "$TREE/outputs/workbench/$V"
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$OLD" "$V" "$REF" <<'PY'
import sys
src, dst, tree, commit, old, variant, ref = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
start = lines.index('set -u')
old_header = lines[1:start]
header = ['#!/bin/bash',
          f'# 2026-12-09 现场树：代码 = 提交 {commit}（分支 feat/eco65-direct-next-20261209，已合入 fix/eco65-standing-force-after-stop-20261209；'
          '未推送）；原生 dev20 未变。',
          f'# 配置 {variant} = 上一棵树的 {old} 再加（用户决定 2026-12-09）：',
          '#   - "前箱释放完，直接去下一箱"：批内下一箱从本箱释放位开始规划；释放确认后空载停在释放位等计划，就绪即直接接近下一箱，',
          '#     不回观测位、不做箱间复核；吸附失败 / 没计划 / 过期 / 起点偏差大时照原计划回观测位；本批最后一箱照常回观测位。',
          '#     本轮已在释放位结束而下一箱没能开始时，作业以 ARM_AT_RELEASE_POSE 结束：请用"移到观测起点"。',
          '#   - "释放时要求箱子的边要平行于x轴或y轴"：释放姿态绕竖直轴补转（<=45°，不行再 ±90°/180°），箱边与基座 x/y 平行（FK 核 0.5°）。',
          '# 以下为上一棵树的说明（仍然有效）：'] + \
         [l for l in old_header if '启动：' not in l and '界面运行时' not in l and not l.startswith('#!/')] + \
         [f'# 启动：bash /home/jd/eco65-field/start.sh （或 bash {tree}/start-field.sh；先做只读检查，通过后才打开界面）。',
          '# 界面运行时不要改动本目录任何文件（计划会失效）。日志写到 /home/jd/eco65-field/logs/。']
body = lines[start:]
body = [('T=' + tree) if l.startswith('T=') else l for l in body]
cfg = [l for l in body if l.startswith('CFG=')]
assert len(cfg) == 1 and old in cfg[0], cfg
body = [l.replace(old, variant) if l.startswith('CFG=') else l for l in body]
text = '\n'.join(header + body)
assert 'moveit-dev20' in text and 'T=' + tree in text and variant in text and ref + '/' not in '\n'.join(body)
open(dst, 'w', encoding='utf-8').write(text)
PY
chmod +x "$TREE/start-field.sh"
echo "$TREE"
