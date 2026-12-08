#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261208-<COMMIT> like 20261208-a86f6eb (read only there): same symlinks
# (.venv*, build, install, assets/layout, outputs/* -> main tree), copied local workbench files (remote_detector /
# remote_vlm local.json of the current GPU server) and calibration, the field variant generated as a real file with the
# camera extrinsics inside this tree, start-field.sh. Never touches a running field tree. Usage: make_field_tree.sh COMMIT
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
REF=/home/jd/eco65-field/20261208-a86f6eb
TREE=/home/jd/eco65-field/20261208-$COMMIT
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
# the field variant: the reference tree's running configuration + this merge, extrinsics inside this tree
EXT="$TREE/outputs/single_carton/calibration/20261130-141615-ab3b62-rz180-offline/extrinsics.user_accepted_20261130.json"
[ -f "$EXT" ]
rm -f "$TREE/outputs/workbench/$V"
"$MAIN/.venv-workbench/bin/python" "$TREE/docs/evidence/20261208_multi_type/make_variant.py" \
  "$REF/outputs/workbench/single_carton.field_obsR_20261208_field_merge.json" "$TREE/outputs/workbench/$V" --extrinsics "$EXT"
# start-field.sh: the reference tree's script with this tree, the new variant and a new header (dev20 unchanged)
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$V" <<'EOF'
import sys
src, dst, tree, commit, variant = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
body = lines[lines.index('set -u'):]
header = f"""#!/bin/bash
# 2026-12-08 晚 现场窗口：多箱型 + 多层卸货准备（用户决定 2026-12-08，见 AGENTS.md "December 8 evening"）。
# 代码 = 提交 {commit}（分支 feat/eco65-multi-type-support-20261208，未合并、未推送）；原生规划进程 install/moveit-dev20（原生未改）。
# 配置 {variant} = 上一棵树 20261208-a86f6eb 的配置（field_merge）再加：
#   - 两种箱型：原箱 175x133x113、大箱 213x140x113；最大箱子尺寸 0.20 -> 0.23 m；
#   - 按测得的面匹配箱型（任何朝向；宽 133/140 分不清时取大的），朝里的厚度由箱型定；
#   - 正面越过自己顶面/侧面那条公共棱的点不算本箱（修正"正面和顶面被分成一块"）；
#   - 被画面边缘截断的箱子不再拒绝，截断的边按箱型补全；
#   - 本箱支撑只认绑定支撑和 6 cm 内的观测支撑面（不再按"顶面贴着箱底"认支撑）；"只记录"列表只放原生认可的类别。
#   - 只看到一个面的箱子，按正面前后 4 mm 数紧挨邻箱的点（并排站立的大箱不再互相重叠）；被截断的边只当下界，不参与箱型匹配。
#   - 前后两排同尺寸的箱子不再并成一个：侧面量深超过箱型厚度 5 mm 以上的部分是后排箱（12-08 晚用户看三维查看器指出 18:23 的 3 号、7 号）。
# 现场要看：大箱/原箱混放时是否都能识别；前后两排是否分开；下排侧放箱子的外拉是否够；最底排截断箱能否规划；先上层后下层、每层卸完重新观测。
# 启动：bash /home/jd/eco65-field/start.sh （或 bash {tree}/start-field.sh；先做只读检查，通过后才打开界面）。离线回放：今天 18:12-18:23 七帧真实箱堆全部 PLAN_READY。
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
