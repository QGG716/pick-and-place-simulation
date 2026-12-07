#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261207-<COMMIT> like 20261207-a96a611 (read only there):
# same symlinks (.venv*, build, install, assets/layout, outputs/* -> main tree), copied local workbench files and
# calibration, the field variant copied as a real file with the camera extrinsics inside this tree, start-field.sh.
# Never touches a running field tree. Usage: make_field_tree.sh COMMIT
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
REF=/home/jd/eco65-field/20261207-a96a611
TREE=/home/jd/eco65-field/20261207-$COMMIT
V=single_carton.field_obsR_20261207_support_skip_rebind.json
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
# the field variant: generated from the reference tree's running configuration, extrinsics inside this tree
EXT="$TREE/outputs/single_carton/calibration/20261130-141615-ab3b62-rz180-offline/extrinsics.user_accepted_20261130.json"
[ -f "$EXT" ]
rm -f "$TREE/outputs/workbench/$V"
"$MAIN/.venv-workbench/bin/python" "$TREE/docs/evidence/20261207_field_support_standing/make_variant.py" --sources "$MAIN/outputs/workbench" \
  "$REF/outputs/workbench/single_carton.field_obsR_20261207_default_size.json" "$TREE/outputs/workbench/$V" --extrinsics "$EXT"
# start-field.sh: the reference tree's script with this tree, dev20, the new variant and a new header
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$V" <<'EOF'
import sys
src, dst, tree, commit, variant = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
body = lines[lines.index('set -u'):]
header = f"""#!/bin/bash
# 2026-12-07 下午 现场窗口（用户决定 15:2x："一是支撑体碰撞只记录、已取箱不再做复核、先右后左、吸附失败跳过都进现场，
#   二是观测起点不要做那么严格的要求……重点不是回到观测点，重点是尽快开展下一轮观测和规划"）。
# 代码 = 提交 {commit}（本机分支 feat/eco65-field-20261207b = a96a611 之后的主线 + 84af7a3 + 本次改动，未推送）；原生规划进程 install/moveit-dev20。
# 配置 {variant} = 上一棵树 20261207-a96a611 的配置（_ui_sweep + 缺边按默认尺寸 175x133x113，长宽面朝机械臂）再加：
#   - 被抓箱子与支撑体的碰撞只记录、不否决（带载各段；机械臂、工具、吸盘照常判）；记录在任务目录 *-payload-support-contact.json；
#   - 两箱并排、到层中线距离差 2 cm 以内时先抓右边（面向箱堆的右手）；
#   - 吸附失败的箱子本次作业不再抓，同一帧接着规划下一箱（连续 3 次吸附失败才结束作业）；
#   - 观测起点放宽：机械臂离观测帧的关节不超过 0.5° 时帧照用，规划从当时的实测关节出发（执行前 0.02° 起点核对不变）。
# 没有"已取箱仍在"复核：第 1 箱若没被真正取走，第 2 箱仍会照常执行（用户决定"已取箱不再做复核"）。
# 真空不开时吸附失败只记录，照常空跑完整流程（12-01 决定）。
# 现场要看：两箱并排时先抓哪一个；吸附失败后是否接着抓另一箱；第 3 轮是否还会因"机械臂已离开常驻观测起点"结束；执行中是否出现"机械臂实时状态过期"。
# 界面运行时不要改动本目录任何文件（计划会失效）。日志写到 /home/jd/eco65-field/logs/。界面一启动，后台的离线测量队列会自动暂停。"""
text = header + '\n' + '\n'.join(body)
old_t = [l for l in body if l.startswith('T=')][0]
text = text.replace(old_t, 'T=' + tree)
text = text.replace('install/moveit-dev19"', 'install/moveit-dev20"')
old_cfg = [l for l in body if l.startswith('CFG=')][0]
text = text.replace(old_cfg, 'CFG="$T/outputs/workbench/' + variant + '"')
assert 'moveit-dev20' in text and variant in text and 'T=' + tree in text
open(dst, 'w', encoding='utf-8').write(text)
EOF
chmod +x "$TREE/start-field.sh"
echo "$TREE"
