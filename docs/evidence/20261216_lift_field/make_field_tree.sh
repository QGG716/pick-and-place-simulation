#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261216-<COMMIT> (user 2026-12-16 "剪叉升降的嵌入式程序已经写好，烧到了电路板中（真空控制
# 程序也在其中），你根据我发给你的控制命令word文档，把剪叉升降集成到现场树中") from the field tree REF (read only there; default
# 20261215-90b7300, the tree start.sh pointed to): same symlinks, the same real outputs/workbench files (GPU connection
# files from the main checkout, a saved lift calibration and Gemini calibrations included) and calibration folder, the
# tree path rewritten (checked). The two lift variants (D435i, Gemini 335L) are generated here by this commit's
# make_variant.py from the tree's 2026-12-15 variants and checked equal to the ones generated in the worktree.
# start-field.sh is REF's with this tree, the lift variants, a new header and "--no-lift" (the 2026-12-15 variants: the
# lift stays at 300 mm overall and no lift command exists). dev21 and ROS domain 42 kept. Never touches a running tree.
# Usage: make_field_tree.sh COMMIT [REF_TREE]
set -eu
COMMIT=$1
MAIN="/home/jd/下载/code/eco65 pick and place"
WT="$MAIN/outputs/lift-field-20261216"
REF=${2:-/home/jd/eco65-field/20261215-90b7300}
D0=single_carton.field_obsR_20261215_eight_far.json
G0=single_carton.field_obsR_20261215_eight_far_gemini335l.json
D=single_carton.field_obsR_20261216_eight_lift.json
G=single_carton.field_obsR_20261216_eight_lift_gemini335l.json
TREE=/home/jd/eco65-field/20261216-$COMMIT
for v in "$D0" "$G0"; do [ -f "$REF/outputs/workbench/$v" ] || { echo "missing $REF/outputs/workbench/$v"; exit 1; }; done
for v in "$D" "$G"; do [ -f "$WT/outputs/workbench/$v" ] || { echo "missing $WT/outputs/workbench/$v (make_variant.py)"; exit 1; }; done
[ -e "$TREE" ] && { echo "exists: $TREE"; exit 1; }
[ -d "$MAIN/install/moveit-dev21" ] || { echo "missing install/moveit-dev21"; exit 1; }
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
for b in remote_detector.local.json remote_vlm.local.json; do
  [ -f "$MAIN/outputs/workbench/$b" ] && cp -a "$MAIN/outputs/workbench/$b" "$TREE/outputs/workbench/$b"
done
cp -a "$REF/outputs/single_carton/calibration" "$TREE/outputs/single_carton/"
cp -an "$REF/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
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
"$TREE/.venv-workbench/bin/python" "$TREE/docs/evidence/20261216_lift_field/make_variant.py" "$W" "$W" >/dev/null
python3 - "$W" "$WT/outputs/workbench" "$TREE" "$D0" "$D" "$G0" "$G" <<'PY'
import json, sys
from pathlib import Path
tw, ww, tree, d0, d, g0, g = sys.argv[1:]
load = lambda p: json.loads(Path(p).read_text(encoding='utf-8'))
def neutral(c):
    c = json.loads(json.dumps(c)); c['camera_extrinsics'] = 'X' if c.get('camera_extrinsics') else ''
    return c
for old, new in ((d0, d), (g0, g)):
    o, n = load(f'{tw}/{old}'), load(f'{tw}/{new}')
    assert neutral(n) == neutral(load(f'{ww}/{new}')), f'{new}: not the variant generated in the worktree'
    changed = sorted(k for k in set(o) | set(n) if o.get(k) != n.get(k))
    assert changed == ['field_variant_basis', 'lift_control', 'site_layout'], changed
    assert (Path(tree) / n['site_layout']['roles']).is_file(), n['site_layout']['roles']
assert Path(load(f'{tw}/{d}')['camera_extrinsics']).is_file() and load(f'{tw}/{d}')['camera_extrinsics'].startswith(tree + '/')
print('variants', d, g)
print('lift calibration', 'carried over' if (Path(tw) / 'lift_calibration.local.json').is_file() else 'none yet: measure the overall height once in the window 剪叉升降…')
PY
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$D0" "$D" "$G0" "$G" "$REF" <<'PY'
import sys
src, dst, tree, commit, d0, d, g0, g, ref = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
start = lines.index('set -u')
old_header = [l for l in lines[1:start] if '启动：' not in l and '界面运行时' not in l]
header = ['#!/bin/bash',
          f'# 2026-12-16 现场树：代码 = 提交 {commit}（分支 feat/eco65-lift-field-20261216，未推送）；原生规划进程 install/moveit-dev21、ROS 域 42 未变。',
          '# 用户 2026-12-16 "剪叉升降的嵌入式程序已经写好，烧到了电路板中（真空控制程序也在其中）……把剪叉升降集成到现场树中"。',
          '# 剪叉升降（与真空同一块主控板、同一根串口线）：',
          '#   - 界面多一个"剪叉升降…"按钮：输入目标高度 → 确认一次 → 升降；■停止升降、Esc、停止按钮都会发停止；故障可复位。',
          '#   - 第一次用先标高度：升降停稳后量底板底到顶板上表面的整体高度（mm），填进窗口保存，重启界面。没标之前不能规划（能升降）。',
          '#   - 规划用的皮带、顶板等按板子报的停稳高度摆；高度变了，原来的观测和计划作废，重新观测规划。',
          '#   - 升降在动（或状态不明）时：机械臂不启动、阀门不动作、不取景；机械臂在动或持箱时：不能升降。作业不会自己升降，也没有皮带指令。',
          '#   bash start-field.sh --no-lift         不接升降（上一棵树的配置）：升降要停在整体 300 mm。',
          f'#   配置：D435i 用 {d}，Gemini 用 {g}。',
          f'# 以下为上一棵树 {ref.rsplit("/", 1)[-1]} 的说明（配置名以上面为准，其余仍然有效）：'] + old_header + \
         [f'# 启动：bash /home/jd/eco65-field/start.sh （或 bash {tree}/start-field.sh；先做只读检查，通过后才打开界面）。',
          '# 界面运行时不要改动本目录任何文件（计划会失效；标定面板写出的新配置文件、升降高度标定除外）。日志写到 /home/jd/eco65-field/logs/。']
body = '\n'.join(('T=' + tree) if l.startswith('T=') else l for l in lines[start:])
def once(a, b):
    global body
    assert body.count(a) == 1, (body.count(a), a)
    body = body.replace(a, b)
once('CAMERA=auto; CHECK_ONLY=0;', 'CAMERA=auto; CHECK_ONLY=0; LIFT=1;')
once('    --check-only) CHECK_ONLY=1; shift ;;\n', '    --check-only) CHECK_ONLY=1; shift ;;\n    --no-lift) LIFT=0; shift ;;\n')
once('if ! SEL=$(', f'if [ "$LIFT" -eq 1 ]; then D={d}; G={g}\n'
                    f'else D={d0}; G={g0}; echo "不接升降：升降必须停在整体 300 mm，规划按这个高度算。"; fi\nif ! SEL=$(')
once(f'"$T/outputs/workbench/{d0}"', '"$T/outputs/workbench/$D"')
once(f'"$T/outputs/workbench/{g0}"', '"$T/outputs/workbench/$G"')
once('echo "配置检查通过"\n', 'echo "配置检查通过"\n'
     'if [ "$LIFT" -eq 1 ] && [ ! -f "$T/outputs/workbench/lift_calibration.local.json" ]; then\n'
     '  echo "升降高度还没标定：打开界面后点“剪叉升降…”，量一次底板底到顶板上表面的高度并保存，再重启界面。"\nfi\n')
text = '\n'.join(header) + '\n' + body
assert 'moveit-dev21' in text and 'ROS_DOMAIN_ID=42' in text and '\nT=' + tree + '\n' in text and ref + '/' not in body
open(dst, 'w', encoding='utf-8').write(text)
PY
chmod +x "$TREE/start-field.sh"
bash -n "$TREE/start-field.sh"
echo "$TREE"
