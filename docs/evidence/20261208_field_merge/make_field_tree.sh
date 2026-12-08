#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261208-<COMMIT> like 20261207-b3567f4 (read only there): same symlinks
# (.venv*, build, install, assets/layout, outputs/* -> main tree), copied local workbench files (remote_detector /
# remote_vlm local.json of the current GPU server) and calibration, the field variant generated as a real file with the
# camera extrinsics inside this tree, start-field.sh. Never touches a running field tree. Usage: make_field_tree.sh COMMIT
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
REF=/home/jd/eco65-field/20261207-b3567f4
TREE=/home/jd/eco65-field/20261208-$COMMIT
V=single_carton.field_obsR_20261208_field_merge.json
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
# the field variant: the reference tree's running configuration + this merge, extrinsics inside this tree
EXT="$TREE/outputs/single_carton/calibration/20261130-141615-ab3b62-rz180-offline/extrinsics.user_accepted_20261130.json"
[ -f "$EXT" ]
rm -f "$TREE/outputs/workbench/$V"
"$MAIN/.venv-workbench/bin/python" "$TREE/docs/evidence/20261208_field_merge/make_variant.py" --sources "$MAIN/outputs/workbench" \
  "$REF/outputs/workbench/single_carton.field_obsR_20261207_support_skip_rebind.json" "$TREE/outputs/workbench/$V" --extrinsics "$EXT"
# start-field.sh: the reference tree's script with this tree, the new variant and a new header (dev20 unchanged)
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$V" <<'EOF'
import sys
src, dst, tree, commit, variant = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
body = lines[lines.index('set -u'):]
header = f"""#!/bin/bash
# 2026-12-08 现场窗口（用户决定："除了'放箱改到横带'和'双相机视觉重叠区融合'这俩外，其余都合并并建树，K=1不打开"）。
# 代码 = 提交 {commit}（主干 feat/v0.6-eco65-ubuntu-real-integration，未推送）；原生规划进程 install/moveit-dev20。
# 配置 {variant} = 上一棵树 20261207-b3567f4 的配置（_ui_sweep + 缺边按默认尺寸 175x133x113 + 支撑体碰撞只记录 + 先右后左
#   + 吸附失败跳过 + 观测起点放宽 0.5°）再加：
#   - 本箱支撑体正面竖直、与上箱正面对齐（不再按倾斜外凸画到上箱前面）；
#   - 外拉 = 沿拉出方向的厚度 + 6 cm（只有这一档）；测得的厚度比默认大 12 mm 以上时，按箱型取能包住它的那条边；
#   - 批内已取箱背后原帧没看到的空间不加进场景（12-06 决定"整块不加"）。
# 没有："已取箱仍在"复核（开关缺省关闭，"已取箱不再做复核"）；外拉按失败原因换档（K=1 不打开）；横带放箱；双相机。
# 真空不开时吸附失败只记录，照常空跑完整流程（12-01 决定）。
# 现场要看：高箱外拉是否够（只有 6 cm 一档）；脱垛时是否还被本箱支撑体否决；两箱并排先抓右边、吸附失败后是否接着抓另一箱。
# 界面运行时不要改动本目录任何文件（计划会失效）。日志写到 /home/jd/eco65-field/logs/。"""
text = header + '\n' + '\n'.join(body)
old_t = [l for l in body if l.startswith('T=')][0]
text = text.replace(old_t, 'T=' + tree)
old_cfg = [l for l in body if l.startswith('CFG=')][0]
text = text.replace(old_cfg, 'CFG="$T/outputs/workbench/' + variant + '"')
assert 'moveit-dev20' in text and variant in text and 'T=' + tree in text
open(dst, 'w', encoding='utf-8').write(text)
EOF
chmod +x "$TREE/start-field.sh"
echo "$TREE"
