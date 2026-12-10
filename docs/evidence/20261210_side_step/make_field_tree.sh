#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261210-<COMMIT> from the field tree 20261209-a1fb97b (read only there):
# same symlinks, the same real outputs/workbench files and calibration; its direct_edge_nolock variant copied with only
# the tree path changed (checked), then the variant chain of 2026-12-09 night / 2026-12-10 generated from it, each by its
# own checked generator: rest_seam -> neighbour_detach -> order_pieces -> side_step. start-field.sh is the reference
# script with this tree, the side_step variant, install/moveit-dev21 (payload_neighbour_record_only_v1) and a new header.
# Never touches a running field tree. Usage: make_field_tree.sh COMMIT
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
REF=/home/jd/eco65-field/20261209-a1fb97b
TREE=/home/jd/eco65-field/20261210-$COMMIT
OLD=single_carton.field_obsR_20261209_direct_edge_nolock.json
V1=single_carton.field_obsR_20261209_rest_seam.json
V2=single_carton.field_obsR_20261210_neighbour_detach.json
V3=single_carton.field_obsR_20261210_order_pieces.json
V=single_carton.field_obsR_20261210_side_step.json
[ -e "$TREE" ] && { echo "exists: $TREE"; exit 1; }
[ -d "$MAIN/install/moveit-dev21" ] || { echo "missing install/moveit-dev21"; exit 1; }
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
W="$TREE/outputs/workbench"
for step in "20261209_rest_seam $OLD $V1" "20261210_neighbour_detach $V1 $V2" "20261210_order_pieces $V2 $V3" "20261210_side_step $V3 $V"; do
  set -- $step
  rm -f "$W/$3"
  python3 "$TREE/docs/evidence/$1/make_variant.py" "$W/$2" "$W/$3"
done
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$OLD" "$V" "$REF" <<'PY'
import sys
src, dst, tree, commit, old, variant, ref = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
start = lines.index('set -u')
old_header = lines[1:start]
header = ['#!/bin/bash',
          f'# 2026-12-10 现场树：代码 = 提交 {commit}（分支 feat/eco65-direct-next-20261209，未推送）；原生规划进程改用 install/moveit-dev21'
          '（多了"脱垛段被抓箱与临箱接触只记录"的能力）。',
          f'# 配置 {variant} = 上一棵树的 {old} 依次再加（用户决定 2026-12-09 晚、2026-12-10）：',
          '#   - 下层顶边、并排侧边两处包络修正（12-09 晚）；',
          '#   - 脱垛段允许被抓箱与临箱接触（只记录，不否决；静止重叠也只记录）；',
          '#   - 批内已取走的箱子留在缝里的观测点云贴邻块一起删掉；',
          '#   - 一层只有两只箱子时先左后右（取代 12-07 的"中间并列先右"；三只及以上仍中-左-右）；',
          '#   - 靠壁的左箱 / 右箱：直线外拉的转运都过不了时，先离开侧壁横移（最多 3 cm，不超过与邻箱的空隙）再外拉，转角不停车。',
          '#   接近段没有中转：左箱做批首时请把观测起始姿态调到直线接近不擦左壁。',
          '#   规划进程用单独的 ROS 域 42（同机其它模拟进程在默认 0 号域里会拖住规划进程启动，导致规划超时）。',
          '# 以下为上一棵树的说明（仍然有效）：'] + \
         [l for l in old_header if '启动：' not in l and '界面运行时' not in l and not l.startswith('#!/')] + \
         [f'# 启动：bash /home/jd/eco65-field/start.sh （或 bash {tree}/start-field.sh；先做只读检查，通过后才打开界面）。',
          '# 界面运行时不要改动本目录任何文件（计划会失效）。日志写到 /home/jd/eco65-field/logs/。']
body = lines[start:]
body = [('T=' + tree) if l.startswith('T=') else l for l in body]
cfg = [l for l in body if l.startswith('CFG=')]
assert len(cfg) == 1 and old in cfg[0], cfg
body = [l.replace(old, variant) if l.startswith('CFG=') else l for l in body]
dev = [k for k, l in enumerate(body) if 'install/moveit-dev20' in l]
assert len(dev) == 1, dev
body[dev[0]] = body[dev[0]].replace('install/moveit-dev20', 'install/moveit-dev21')
# The planning workers' internal ROS nodes in a domain of their own (offline replays 2026-12-10: with another session's
# simulation workers in the default domain 0, single workers hung after loading the robot model and native requests
# timed out after 120 s; with an own domain the same frames planned normally at load 10.9). The UI itself, the camera
# and the robot use no ROS; the workers talk to the UI over their standard input / output.
body.insert(dev[0]+1, 'export ROS_DOMAIN_ID=42   # 本树规划进程单独的 ROS 域：避免与同机其它会话的模拟进程互相干扰（2026-12-10 离线重放发现）')
text = '\n'.join(header + body)
assert 'moveit-dev21' in '\n'.join(body) and 'moveit-dev20' not in '\n'.join(body)
assert 'T=' + tree in text and variant in text and ref + '/' not in '\n'.join(body) and 'ROS_DOMAIN_ID=42' in text
open(dst, 'w', encoding='utf-8').write(text)
PY
chmod +x "$TREE/start-field.sh"
echo "$TREE"
