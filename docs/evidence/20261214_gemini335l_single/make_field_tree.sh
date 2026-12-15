#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261214-<COMMIT> for one Gemini 335L (user 2026-12-14 "相机碰撞盒照旧，
# 标定要重新做，两台相机都没问题，改完后生成现场树，接入相机测试") from a D435i field tree REF (read only there; default
# 20261214-491d4bb with its variant single_carton.field_obsR_20261214_eight_norecheck.json, the latest field state):
# same symlinks, the same real outputs/workbench files (GPU connection files, the source variant) and calibration
# folder, with the tree path rewritten (checked); the main tree's collision snapshots plus this worktree's Gemini 335L
# snapshot (checked byte-identical). The field variant <source>_gemini335l.json is generated here by this
# commit's make_variants.py from the tree's source variant and checked equal (paths aside) to the one generated in the
# worktree beside the offline replays. start-field.sh is the reference script with this tree and this variant (dev21,
# ROS domain 42 kept) and a new header; it uses the newest "<variant>.calib-<session>.json" the calibration panel's
# "写入配置" wrote, when there is one, and says which. Never touches a running field tree.
# Usage: make_field_tree.sh COMMIT [REF_TREE SOURCE_VARIANT]
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
WT="$MAIN/outputs/gemini-single-20261214"
REF=${2:-/home/jd/eco65-field/20261214-491d4bb}
SRC=${3:-single_carton.field_obsR_20261214_eight_norecheck.json}
TREE=/home/jd/eco65-field/20261214-$COMMIT
V=${SRC%.json}_gemini335l.json
[ -f "$REF/outputs/workbench/$SRC" ] || { echo "missing $REF/outputs/workbench/$SRC"; exit 1; }
SNAP=outputs/eco65_native/gemini335l_body_20261214
[ -e "$TREE" ] && { echo "exists: $TREE"; exit 1; }
[ -d "$MAIN/install/moveit-dev21" ] || { echo "missing install/moveit-dev21"; exit 1; }
[ -f "$WT/$SNAP/snapshot.json" ] || { echo "missing $WT/$SNAP (build_snapshot.sh)"; exit 1; }
[ -f "$WT/outputs/workbench/$V" ] || { echo "missing $WT/outputs/workbench/$V (make_variants.py)"; exit 1; }
cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" >/dev/null && (cd "$TREE" && git lfs checkout >/dev/null)
(cd "$REF" && find . -maxdepth 4 -type l -not -path './.git/*' -not -path './outputs/single_carton/*' -printf '%P\t%l\n') |
while IFS=$'\t' read -r rel target; do
  [ -e "$TREE/$rel" ] || [ -L "$TREE/$rel" ] && continue
  mkdir -p "$(dirname "$TREE/$rel")"; ln -s "$target" "$TREE/$rel"
done
mkdir -p "$TREE/outputs/workbench" "$TREE/outputs/single_carton" "$TREE/outputs/eco65_native"
for f in "$REF"/outputs/workbench/*; do b=$(basename "$f"); [ -L "$f" ] && continue; [ -e "$TREE/outputs/workbench/$b" ] || cp -a "$f" "$TREE/outputs/workbench/$b"; done
cp -a "$REF/outputs/single_carton/calibration" "$TREE/outputs/single_carton/"
cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
rm -rf "$TREE/$SNAP"; cp -rL "$WT/$SNAP" "$TREE/$SNAP"
(cd "$WT/$SNAP" && find . -type f -print0 | sort -z | xargs -0 sha256sum) > "${TMPDIR:-/tmp}/gemini-snap-wt.sha"
(cd "$TREE/$SNAP" && find . -type f -print0 | sort -z | xargs -0 sha256sum) > "${TMPDIR:-/tmp}/gemini-snap-tree.sha"
cmp -s "${TMPDIR:-/tmp}/gemini-snap-wt.sha" "${TMPDIR:-/tmp}/gemini-snap-tree.sha" || { echo "snapshot copy differs"; exit 1; }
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
W="$TREE/outputs/workbench"
TMPV=$(mktemp -d)
"$TREE/.venv-workbench/bin/python" "$TREE/docs/evidence/20261214_gemini335l_single/make_variants.py" "$W/$SRC" "$TMPV" >/dev/null
python3 - "$TMPV/$V" "$WT/outputs/workbench/$V" "$W/$SRC" "$TREE" "$REF" "$W/$V" <<'PY'
import json, sys
from pathlib import Path
new, replayed, src, tree, ref, dst = sys.argv[1:]
load = lambda p: json.loads(Path(p).read_text(encoding='utf-8'))
v = load(new)
norm = lambda c: json.loads(json.dumps(c, ensure_ascii=False).replace(tree, ref))
assert norm(v) == load(replayed), 'not the variant generated beside the offline replays'
s = load(src)
changed = sorted(k for k in set(v) | set(s) if v.get(k) != s.get(k))
assert changed == ['camera', 'camera_extrinsics', 'camera_extrinsics_basis', 'camera_extrinsics_field_correction',
                   'execution_config', 'field_variant_basis'], changed
assert v['camera']['model'] == 'GEMINI_335L' and v['camera_extrinsics'] == '' and 'camera_extrinsics_field_correction' not in v
assert (Path(tree) / v['execution_config']).is_file()
Path(dst).write_text(json.dumps(v, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
print('variant', Path(dst).name, 'changed vs', Path(src).name, ':', changed)
PY
rm -rf "$TMPV"
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$SRC" "$V" "$REF" <<'PY'
import sys
src, dst, tree, commit, old, variant, ref = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
start = lines.index('set -u')
old_header = lines[1:start]
stem = variant[:-len('.json')]
header = ['#!/bin/bash',
          f'# 2026-12-14 晚 现场树（Gemini 335L）：代码 = 提交 {commit}（分支 feat/eco65-gemini335l-single-20261214，未推送）；',
          '# 原生规划进程 install/moveit-dev21、ROS 域 42 未变。',
          f'# 配置 {variant} = 上一棵树 {ref.rsplit("/", 1)[-1]} 的 {old} 只改相机（用户 2026-12-14',
          '# "相机碰撞盒照旧，标定要重新做，两台相机都没问题，改完后生成现场树，接入相机测试"）：',
          '#   - 相机：一台奥比中光 Gemini 335L 装在 D435i 原位置，848×480@30，软件对齐、去畸变。序列号先空着：',
          '#     只接一台 Gemini 时界面自动连它（接两台会提示"多台 Gemini 335L，必须配置序列号"）。',
          '#   - 外参先空着，要用"坐标与标定"页的标定面板给这台 Gemini 重新标定（标定板列表里已有现场 AprilGrid 5×5 80 mm）。',
          '#     标定前界面、相机、机械臂、真空照常连接，检测分割照常显示，但规划会被拦住（"缺少现场参数"）。',
          f'#     标定通过后点"写入配置"，生成 {stem}.calib-<会话>.json（外参 + 这台相机的序列号）；',
          '#     关掉界面重新启动，本脚本会自动改用最新的那份并在开头显示文件名。',
          '#   - D435i 的临时外参修正（沿相机朝向 15 mm、向上 42 mm）不再使用（重新标定代替它）。',
          '#   - 碰撞模型里的相机体换成 144×62×88 mm 的盒子（Gemini 外形 + 原相机体包络，四周再加 10 mm）。',
          f'#   换回 D435i：运行上一棵树 bash {ref}/start-field.sh。',
          '# 以下为上一棵树的说明（仍然有效）：'] + \
         [l for l in old_header if '启动：' not in l and '界面运行时' not in l and not l.startswith('#!/')] + \
         [f'# 启动：bash /home/jd/eco65-field/start.sh （或 bash {tree}/start-field.sh；先做只读检查，通过后才打开界面）。',
          '# 界面运行时不要改动本目录任何文件（计划会失效；标定面板写出的新配置文件除外）。日志写到 /home/jd/eco65-field/logs/。']
body = lines[start:]
body = [('T=' + tree) if l.startswith('T=') else l for l in body]
cfg = [i for i, l in enumerate(body) if l.startswith('CFG=')]
assert len(cfg) == 1 and old in body[cfg[0]], cfg
i = cfg[0]
body[i:i + 1] = [
    f'CFG="$T/outputs/workbench/{variant}"',
    '# Gemini 335L 标定后：标定面板"写入配置"生成的最新一份（外参 + 序列号）优先（2026-12-14）。',
    f'CAL=$(ls -t "$T/outputs/workbench/{stem}.calib-"*.json 2>/dev/null | head -1)',
    'if [ -n "$CAL" ]; then CFG="$CAL"; echo "使用标定后生成的配置：$CAL";',
    'else echo "还没有这台 Gemini 335L 的标定配置：界面、相机、机械臂能用，可以标定；标定前规划会被拦住"; fi']
text = '\n'.join(header + body)
assert 'moveit-dev21' in '\n'.join(body) and 'ROS_DOMAIN_ID=42' in text
assert 'T=' + tree in text and variant in text and ref + '/' not in '\n'.join(body)
open(dst, 'w', encoding='utf-8').write(text)
PY
chmod +x "$TREE/start-field.sh"
echo "$TREE"
