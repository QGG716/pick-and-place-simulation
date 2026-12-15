#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261215-<COMMIT> (user 2026-12-15 "把"连续作业 6"的改进都合进来，相机做成d435和
# gemini可选，改完后生成现场树") from the Gemini 335L field tree REF (read only there; default 20261214-a54b14b, the tree
# start.sh pointed to): same symlinks, the same real outputs/workbench files (GPU connection files, the source variant
# eight_norecheck) and calibration folder, with the tree path rewritten (checked); the main tree's collision snapshots
# plus REF's Gemini 335L camera body snapshot (checked byte-identical with the Gemini worktree's). Both field variants
# (D435i, Gemini 335L) are generated here by this commit's make_variant.py from the tree's source variant and checked
# equal to the ones generated in the worktree (the extrinsics path aside). start-field.sh is REF's with this tree, a new
# header and the camera choice (tools/field_camera.py: --camera d435i | gemini, else the one camera type on USB; a Gemini
# calibration of another field tree is carried over when this tree has none); --check-only stops after the config check.
# dev21 and ROS domain 42 kept. Never touches a running field tree.
# Usage: make_field_tree.sh COMMIT [REF_TREE]
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
WT="$MAIN/outputs/field-smooth-20261214"
GWT="$MAIN/outputs/gemini-single-20261214"
REF=${2:-/home/jd/eco65-field/20261214-a54b14b}
SRC=single_carton.field_obsR_20261214_eight_norecheck.json
D=single_carton.field_obsR_20261215_eight_far.json
G=single_carton.field_obsR_20261215_eight_far_gemini335l.json
TREE=/home/jd/eco65-field/20261215-$COMMIT
SNAP=outputs/eco65_native/gemini335l_body_20261214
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
"$TREE/.venv-workbench/bin/python" "$TREE/docs/evidence/20261214_field_smooth/make_variant.py" "$W/$SRC" "$W" >/dev/null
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
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$D" "$G" "$REF" <<'PY'
import sys
src, dst, tree, commit, d, g, ref = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
start = lines.index('set -u')
old_header = [l for l in lines[1:start] if '启动：' not in l and '界面运行时' not in l]
header = ['#!/bin/bash',
          f'# 2026-12-15 现场树：代码 = 提交 {commit}（分支 feat/eco65-field-20261215，未推送）；原生规划进程 install/moveit-dev21、ROS 域 42 未变。',
          '# 用户 2026-12-15 "把"连续作业 6"的改进都合进来，相机做成d435和gemini可选，改完后生成现场树"。',
          '# 相机可选：',
          '#   bash start-field.sh                   USB 上只接了 D435i 或只接了 Gemini 335L：自动用那一台；',
          '#   bash start-field.sh --camera d435i    指定 D435i（两台都接着、或都没识别到时要指定）；',
          '#   bash start-field.sh --camera gemini   指定 Gemini 335L；',
          '#   bash start-field.sh --check-only      只做配置检查，不打开界面。',
          '#   bash start-field.sh --camera gemini --uncalibrated   换了一台还没标定的 Gemini：用未标定配置启动，在界面里给它标定。',
          f'#   D435i 用 {d}，Gemini 用 {g}，两者只差相机、外参和碰撞模型里的相机体。',
          '#   Gemini 外参：本树和旁边其它现场树里标定时间最新的那份（别的树的就拷进本树，按标定面板同样的规则写一份本树的配置）；',
          '#   能从 USB 读到这台 Gemini 的序列号、且有和它一致的标定时，只在一致的里面挑；都没有时界面照开，规划被拦住，先标定。',
          '# 配置 = 现场树 20261214-491d4bb 的 eight_norecheck 再加：',
          '#   - 连续作业 6（12-15）：箱顶后边缘一小撮点不再把整个顶面包络抬高（7 像素边带内、或连不成 30 像素的点不抬）；',
          '#   - 12-14 "一是1-5都改，二是到位规则取消，三是吸盘压力读快一点"：',
          '#     吸附失败那一轮直接结束本批、重新拍照规划；批内预规划最长 20 s；',
          '#     接近段和接触段一起提交，预接触点不停车（两段各自规划、审计、记录，在零速处衔接）；',
          '#     段末不再等"离终点 0.5°、持续 0.4 s"，最后一帧发出且跟踪正常即算完成（释放位、回程守卫用 3° 跟踪上限）；',
          '#     轨迹包改由界面进程后台写；首选吸面规划不出就搜同一箱的另一面，正面转过 45° 的箱优先顶吸；',
          '#     恢复不出、没有深度的检测沿相机射线做成障碍，不再整帧作废；吸盘压力两个达标读数间隔 ≥0.9 s 即判（原 1.0 s）。',
          '#   - 12-15 "真机跑了一次，两轮规划都失败"：检测自身的深度全在 3 m 有效上限以外、且都落在工作区外（地上 3.3-4.4 m 外的',
          '#     小纸箱、红袋子）时，算工作区外的物体忽略，不再沿相机射线 0.1-3 m 整段做成障碍（上一棵树 eeaae8e 接近段被它挡住）。',
          f'# 以下为上一棵树 {ref.rsplit("/", 1)[-1]} 的说明（相机部分以上面为准，其余仍然有效）：'] + \
         old_header + \
         [f'# 启动：bash /home/jd/eco65-field/start.sh （或 bash {tree}/start-field.sh；先做只读检查，通过后才打开界面）。',
          '# 界面运行时不要改动本目录任何文件（计划会失效；标定面板写出的新配置文件除外）。日志写到 /home/jd/eco65-field/logs/。']
body = lines[start:]
body = [('T=' + tree) if l.startswith('T=') else l for l in body]
i = [k for k, l in enumerate(body) if l.startswith('CFG=')]; j = [k for k, l in enumerate(body) if l.startswith('PY=')]
assert len(i) == 1 and len(j) == 1 and i[0] < j[0], (i, j)
body[i[0]:j[0] + 1] = [
    'PY="$T/.venv-workbench/bin/python"',
    '# 相机可选（用户 2026-12-15 "相机做成d435和gemini可选"）：--camera d435i | gemini；不写就用 USB 上接着的那一种。',
    'CAMERA=auto; CHECK_ONLY=0; UNCAL=(); ARGS=()',
    'while [ $# -gt 0 ]; do',
    '  case "$1" in',
    '    --camera) CAMERA=${2:-}; shift; [ $# -gt 0 ] && shift ;;',
    '    --camera=*) CAMERA=${1#--camera=}; shift ;;',
    '    --check-only) CHECK_ONLY=1; shift ;;',
    '    --uncalibrated) UNCAL=(--uncalibrated); shift ;;',
    '    *) ARGS+=("$1"); shift ;;',
    '  esac',
    'done',
    f'if ! SEL=$("$PY" "$T/tools/field_camera.py" --tree "$T" --camera "$CAMERA" "${{UNCAL[@]}}" --d435i-config "$T/outputs/workbench/{d}" \\',
    f'           --gemini-config "$T/outputs/workbench/{g}"); then',
    '  echo "未启动界面。"; exit 1',
    'fi',
    'CFG=$(sed -n "s/^CFG=//p" <<< "$SEL")',
    'echo "配置：$CFG"']
body = [l.replace('--config "$CFG" "$@"', '--config "$CFG" "${ARGS[@]}"') for l in body]
k = [n for n, l in enumerate(body) if l.strip() == 'echo "配置检查通过"']
assert len(k) == 1, k
body.insert(k[0] + 1, 'if [ "$CHECK_ONLY" -eq 1 ]; then echo "只做了检查，没有打开界面。"; exit 0; fi')
text = '\n'.join(header + body)
assert text.count('"${ARGS[@]}"') == 1 and '"$@"' not in '\n'.join(body)
assert 'moveit-dev21' in text and 'ROS_DOMAIN_ID=42' in text and 'T=' + tree in text and ref + '/' not in '\n'.join(body)
open(dst, 'w', encoding='utf-8').write(text)
PY
chmod +x "$TREE/start-field.sh"
bash -n "$TREE/start-field.sh"
echo "$TREE"
