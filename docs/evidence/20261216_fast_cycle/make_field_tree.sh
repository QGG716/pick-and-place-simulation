#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261216-<COMMIT> (user 2026-12-16: five instructions on field job 252594fe,
# see README.md) from the field tree REF (read only there; default 20261215-90b7300): same symlinks, the same real
# outputs/workbench files and calibration folder, with the tree path rewritten (checked); the main tree's collision
# snapshots plus REF's Gemini 335L camera body snapshot (checked byte-identical). Both field variants (D435i, Gemini 335L)
# are generated here by this commit's make_variant.py from the tree's source variant and checked equal to the worktree's
# (the extrinsics path aside). start-field.sh is REF's with this tree, these variants and a new header. dev21 and ROS
# domain 42 kept. The Gemini 335L calibration of 2026-12-16 (session CAL, written by "标定模块提取" into tree CALTREE) is copied
# into the tree and bound to its Gemini variant as the panel's "写入配置" does; CALTREE is only read. The history stores (earlier plans, release side) are seeded afterwards by seed_history.sh. Never
# touches a running field tree.
# Usage: make_field_tree.sh COMMIT [REF_TREE]
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
WT="$MAIN/outputs/fast-cycle-20261216"
GWT="$MAIN/outputs/gemini-single-20261214"
REF=${2:-/home/jd/eco65-field/20261215-90b7300}
SRC=single_carton.field_obsR_20261215_eight_far.json
SRCG=single_carton.field_obsR_20261215_eight_far_gemini335l.json
D=single_carton.field_obsR_20261216_fast_cycle.json
G=single_carton.field_obsR_20261216_fast_cycle_gemini335l.json
TREE=/home/jd/eco65-field/20261216-$COMMIT
SNAP=outputs/eco65_native/gemini335l_body_20261214
CALTREE=/home/jd/eco65-field/20261216-ce0cc43
CAL=20261216-144109-5bf5f7
CALCFG="$CALTREE/outputs/workbench/single_carton.field_obsR_20261216_eight_lift_gemini335l.calib-$CAL.json"
[ -f "$CALCFG" ] && [ -f "$CALTREE/outputs/single_carton/calibration/$CAL/extrinsics.json" ] || { echo "missing calibration $CAL in $CALTREE"; exit 1; }
[ -f "$REF/outputs/workbench/$SRC" ] || { echo "missing $REF/outputs/workbench/$SRC"; exit 1; }
[ -f "$REF/$SNAP/snapshot.json" ] || { echo "missing $REF/$SNAP"; exit 1; }
[ -e "$TREE" ] && { echo "exists: $TREE"; exit 1; }
[ -d "$MAIN/install/moveit-dev21" ] || { echo "missing install/moveit-dev21"; exit 1; }
for v in "$D" "$G"; do [ -f "$WT/outputs/workbench/$v" ] || { echo "missing $WT/outputs/workbench/$v (make_variant.py)"; exit 1; }; done
cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" >/dev/null && (cd "$TREE" && git lfs checkout >/dev/null)
(cd "$REF" && find . -maxdepth 4 -type l -not -path './.git/*' -not -path './outputs/single_carton/*' -printf '%P\t%l\n') |
while IFS=$'\t' read -r rel target; do
  [ -e "$TREE/$rel" ] || [ -L "$TREE/$rel" ] && continue
  mkdir -p "$(dirname "$TREE/$rel")"; ln -s "$target" "$TREE/$rel"
done
mkdir -p "$TREE/outputs/workbench" "$TREE/outputs/single_carton" "$TREE/outputs/eco65_native"
for f in "$REF"/outputs/workbench/*; do
  b=$(basename "$f"); [ -L "$f" ] && continue
  case "$b" in *.calib-*) continue ;; esac   # Gemini calibrations: carried over at start (tools/field_camera.py)
  [ -e "$TREE/outputs/workbench/$b" ] || cp -a "$f" "$TREE/outputs/workbench/$b"
done
# GPU connection files: the main checkout's (start.sh "ssh -p P root@H" keeps them current there), not REF's older address.
for b in remote_detector.local.json remote_vlm.local.json; do
  [ -f "$MAIN/outputs/workbench/$b" ] && cp -a "$MAIN/outputs/workbench/$b" "$TREE/outputs/workbench/$b"
done
cp -a "$REF/outputs/single_carton/calibration" "$TREE/outputs/single_carton/"
cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
rm -rf "$TREE/$SNAP"; cp -rL "$REF/$SNAP" "$TREE/$SNAP"
(cd "$GWT/$SNAP" && find . -type f -print0 | sort -z | xargs -0 sha256sum) > "${TMPDIR:-/tmp}/smooth-snap-wt.sha"
(cd "$TREE/$SNAP" && find . -type f -print0 | sort -z | xargs -0 sha256sum) > "${TMPDIR:-/tmp}/smooth-snap-tree.sha"
cmp -s "${TMPDIR:-/tmp}/smooth-snap-wt.sha" "${TMPDIR:-/tmp}/smooth-snap-tree.sha" || { echo "Gemini snapshot copy differs"; exit 1; }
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
"$TREE/.venv-workbench/bin/python" "$TREE/docs/evidence/20261216_fast_cycle/make_variant.py" "$W/$SRC" "$W" >/dev/null
python3 - "$W" "$WT/outputs/workbench" "$TREE" "$D" "$G" "$SRC" <<'PY'
import json, sys
from pathlib import Path
tw, ww, tree, d, g, src = sys.argv[1:]
load = lambda p: json.loads(Path(p).read_text(encoding='utf-8'))
def neutral(c):
    c = json.loads(json.dumps(c)); c['camera_extrinsics'] = 'X' if c.get('camera_extrinsics') else ''
    return c
for v in (d, g):
    assert neutral(load(f'{tw}/{v}')) == neutral(load(f'{ww}/{v}')), f'{v}: not the variant generated in the worktree'
dv, gv, s = load(f'{tw}/{d}'), load(f'{tw}/{g}'), load(f'{tw}/{src}')
assert dv['camera_extrinsics'] == s['camera_extrinsics'] and dv['camera_extrinsics'].startswith(tree + '/'), dv['camera_extrinsics']
assert Path(dv['camera_extrinsics']).is_file()
assert (dv.get('camera') or {}).get('model', 'D435I') == 'D435I' and gv['camera']['model'] == 'GEMINI_335L' and gv['camera_extrinsics'] == ''
changed = sorted(k for k in set(dv) | set(gv) if dv.get(k) != gv.get(k))
assert changed == ['camera', 'camera_extrinsics', 'camera_extrinsics_basis', 'camera_extrinsics_field_correction',
                   'execution_config', 'field_variant_basis'], changed
assert (Path(tree) / gv['execution_config']).is_file() and (Path(tree) / dv['execution_config']).is_file()
print('variants', d, g, 'D435i vs Gemini differ in', changed)
PY
cp -a "$CALTREE/outputs/single_carton/calibration/$CAL" "$TREE/outputs/single_carton/calibration/"
(cd "$TREE" && PYTHONPATH="$TREE/src" PYTHONDONTWRITEBYTECODE=1 "$TREE/.venv-workbench/bin/python" - "$TREE" "$W/$G" "$CAL" "$CALCFG" <<'PY'
import json, os, sys
from pathlib import Path
from unloading_sim.workbench.single_carton import tcp_calibration as tc
tree, gemini, cal, source = sys.argv[1:]
gemini = Path(gemini); out = gemini.with_name(f'{gemini.stem}.calib-{cal}.json')
tc.field_config_with(gemini, Path(tree) / 'outputs/single_carton/calibration' / cal / 'extrinsics.json', out)
new, old, src = (json.loads(Path(p).read_text(encoding='utf-8')) for p in (out, gemini, source))
new['camera_extrinsics_basis'] += (f'; calibration session {cal} of 2026-12-16, taken from {source} at tree build '
                                   '(user 2026-12-16 "Gemini 标定已经完成，详询“标定模块提取”，除剪叉升降外，其余改动都合并进现场树")')
out.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding='utf-8')
changed = {k for k in set(new) | set(old) if new.get(k) != old.get(k)}
assert changed == {'camera', 'camera_extrinsics', 'camera_extrinsics_basis'}, changed
assert {k for k in new['camera'] if new['camera'][k] != old['camera'].get(k)} == {'serial'}
assert new['camera']['serial'] == src['camera']['serial'] != ''
assert new['camera_extrinsics'].startswith(tree + '/')
a, b = (json.loads(Path(c['camera_extrinsics']).read_text())['matrix'] for c in (new, src)); assert a == b
st = Path(source).stat(); os.utime(out, (st.st_atime, st.st_mtime))   # the calibration's time (tools/field_camera.py takes the newest)
print('Gemini calibration', cal, 'serial', new['camera']['serial'], '->', out.name)
PY
)
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$D" "$G" "$REF" "$SRC" "$SRCG" <<'PY'
import sys
src, dst, tree, commit, d, g, ref, old_d, old_g = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
start = lines.index('set -u')
old_header = [l for l in lines[1:start] if '启动：' not in l and '界面运行时' not in l]
header = ['#!/bin/bash',
          f'# 2026-12-16 现场树：代码 = 提交 {commit}（分支 feat/eco65-fast-cycle-20261216，未推送）；原生规划进程 install/moveit-dev21、ROS 域 42 未变。',
          '# 用户 2026-12-16 针对作业 252594fe（5 箱、泵没开）的五条：',
          '#   1 跨轮继承生效：按吸附位姿找以前的规划，先用它的关节解和释放点；所有检查照做。',
          '#   2 释放区逆解、回程线算过一次就存下来，后面的箱子直接用（回程轨迹仍逐箱规划、逐箱审计）。',
          '#   3 不再等压力：阀开 0.7 s 即脱垛，关 0.6 s 即离开；压力只记录，不判断。',
          '#   4 第三层右箱走顶吸：顶面和正面之间被深度图磨圆的公共棱按 8 mm 找。',
          '#   5 吸附结果不影响下一箱：这一轮吸没吸住，后面的批内规划都继续用。',
          '# 2026-12-16 下午（用户“Gemini 标定已经完成，详询“标定模块提取”，除剪叉升降外，其余改动都合并进现场树”）：',
          '#   Gemini 335L（序列号 CP2AA630010R）用当天的标定 20261216-144109-5bf5f7；标定页修好三处（角点找偏约 2 px、示意图方向、采集时等关节读数）。',
          '#   这棵树不含剪叉升降：升降要停在整体 300 mm 再作业。',
          '#   Gemini 配置没有 D435i 那份“多压 15 mm、上移 42 mm”的临时修正：第一次先只规划，看箱子位置对不对，再做单箱。',
          '# 注意：机械臂放完箱几秒内就回到箱堆，手搬箱子时先停作业；没搬走的箱子，本批后面的规划当它已经不在，可能撞上。',
          '#       真空板断线、超过 3 s 没有心跳、阀门写入失败、电机报警仍然停作业。',
          f'#   D435i 用 {d}，Gemini 用 {g}，两者只差相机、外参和碰撞模型里的相机体。',
          f'# 以下为上一棵树 {ref.rsplit("/", 1)[-1]} 的说明（压力判断、吸附失败、配置文件名以上面为准，其余仍然有效）：'] + \
         old_header + \
         [f'# 启动：bash /home/jd/eco65-field/start.sh （或 bash {tree}/start-field.sh；先做只读检查，通过后才打开界面）。',
          '# 界面运行时不要改动本目录任何文件（计划会失效；标定面板写出的新配置文件除外）。日志写到 /home/jd/eco65-field/logs/。']
body = '\n'.join(lines[start:])
assert body.count('T=' + ref) == 1 and body.count('/' + old_d) == 1 and body.count('/' + old_g) == 1
body = body.replace('T=' + ref, 'T=' + tree).replace('/' + old_g, '/' + g).replace('/' + old_d, '/' + d)
text = '\n'.join(header) + '\n' + body
assert 'moveit-dev21' in body and 'ROS_DOMAIN_ID=42' in body and ref + '/' not in body and 'eight_far' not in body
open(dst, 'w', encoding='utf-8').write(text)
PY
chmod +x "$TREE/start-field.sh"
bash -n "$TREE/start-field.sh"
echo "$TREE"
