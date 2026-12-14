#!/bin/bash
# Build the field tree /home/jd/eco65-field/20261214-<COMMIT> (user 2026-12-14 "生成现场树，做真机测试") from the field tree
# 20261211-06a8427 (read only there): same symlinks, the same real outputs/workbench files (GPU connection files included) and
# calibration, with the tree path rewritten (checked). The field variant single_carton.field_obsR_20261213_eight_single.json is
# regenerated here by make_variants.single() from the main tree's _box233_top_touch, checked equal to the one the offline
# replays used, and checked to differ from the reference tree's speed_half only by the 12-11 .. 12-13 switches (the main
# tree's speed_half equals the reference's except the calibration path, whose file content is checked identical); its
# camera_extrinsics then names this tree's calibration copy. start-field.sh is the reference script with this tree, this
# variant (dev21 and ROS domain 42 kept) and a new header. Never touches a running field tree. Usage: make_field_tree.sh COMMIT [GPU_FROM]
# GPU_FROM (optional, a later field tree): its remote_detector / remote_vlm .local.json (the GPU address the launcher switched
# there, 2026-12-14 westb:38887) replace the reference tree's. A COMMIT containing 1487ad1 (neighbour piece over the target's
# top, user 2026-12-14 "修好左箱这个临箱识别缺口，然后再真机测一遍") gets one more header line.
set -eu
COMMIT=$1
GPU_FROM=${2:-}
MAIN="/home/jd/下载/code/eco65 pick and place"
WT="$MAIN/outputs/eight-carton-20261213"
REF=/home/jd/eco65-field/20261211-06a8427
TREE=/home/jd/eco65-field/20261214-$COMMIT
OLD=single_carton.field_obsR_20261211_speed_half.json
V=single_carton.field_obsR_20261213_eight_single.json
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
if [ -n "$GPU_FROM" ]; then for b in remote_detector.local.json remote_vlm.local.json; do cp -p "$GPU_FROM/outputs/workbench/$b" "$TREE/outputs/workbench/$b"; done; fi
FIX=0; (cd "$WT" && git merge-base --is-ancestor 1487ad1 "$COMMIT") && FIX=1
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
grep -q "$TREE/outputs/single_carton/calibration" "$W/$OLD"
python3 - "$TREE" "$MAIN" "$WT" "$OLD" "$V" <<'PY'
import copy, hashlib, importlib.util, json, sys
from pathlib import Path
tree, main, wt, old, variant = (Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), sys.argv[4], sys.argv[5])
load = lambda p: json.loads(Path(p).read_text(encoding='utf-8'))
spec = importlib.util.spec_from_file_location('make_variants', tree / 'docs/evidence/20261213_eight_carton/make_variants.py')
mv = importlib.util.module_from_spec(spec); spec.loader.exec_module(mv)
ref_sh = load(tree / 'outputs/workbench' / old)                        # the reference tree's speed_half, path rewritten
main_sh = load(main / 'outputs/workbench' / old)
eight = mv.single(load(main / 'outputs/workbench/single_carton.field_obsR_20261212_box233_top_touch.json'))
replayed = wt / 'outputs/workbench' / variant
assert replayed.exists() and load(replayed) == eight, 'not the variant the offline replays used'
cal_ref, cal_main = Path(ref_sh['camera_extrinsics']), Path(main_sh['camera_extrinsics'])
assert cal_ref.is_relative_to(tree) and cal_ref.name == cal_main.name
assert hashlib.sha256(cal_ref.read_bytes()).digest() == hashlib.sha256(cal_main.read_bytes()).digest(), 'calibration differs'
strip = lambda c: {k: v for k, v in c.items() if k != 'camera_extrinsics'}
assert strip(ref_sh) == strip(main_sh), 'main speed_half differs from the reference tree'
assert eight['camera_extrinsics'] == main_sh['camera_extrinsics']
allowed = {'contact_search', 'detach_side_step', 'geometry', 'grip_face_policy', 'release_pose', 'variant_basis_20261211_belt_release',
           'variant_basis_20261211_box233', 'variant_basis_20261211_box233_top', 'variant_basis_20261211_box233_top_front'}
changed = {k for k in set(eight) | set(main_sh) if eight.get(k) != main_sh.get(k)}
assert changed <= allowed, sorted(changed - allowed)
out = copy.deepcopy(eight); out['camera_extrinsics'] = ref_sh['camera_extrinsics']
(tree / 'outputs/workbench' / variant).write_text(json.dumps(out, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print('variant', variant, 'changed vs speed_half:', sorted(changed))
if hasattr(mv, 'nostop'):
    # 2026-12-14 "把'三轮吸附未确认而停止'的条件去掉": the same variant + continuous_job.grip_failed_streak only.
    ns = mv.nostop(out)
    wt_ns = load(wt / 'outputs/workbench' / mv.NOSTOP_NAME)
    assert {k: v for k, v in ns.items() if k != 'camera_extrinsics'} == {k: v for k, v in wt_ns.items() if k != 'camera_extrinsics'}
    diff = {k for k in set(ns) | set(out) if ns.get(k) != out.get(k)}
    sub = {k for k in set(ns['continuous_job']) | set(out['continuous_job']) if ns['continuous_job'].get(k) != out['continuous_job'].get(k)}
    assert diff == {'continuous_job'} and sub == {'grip_failed_streak'}, (diff, sub)
    (tree / 'outputs/workbench' / mv.NOSTOP_NAME).write_text(json.dumps(ns, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print('variant', mv.NOSTOP_NAME, '= the above + continuous_job.grip_failed_streak')
    if hasattr(mv, 'norecheck'):
        # 2026-12-14 "取消箱间复核 ... 保留常驻进程池 ... D按你的意见改" + "0.02° 这个阈值太严格了，要放宽".
        nr = mv.norecheck(ns)
        wt_nr = load(wt / 'outputs/workbench' / mv.NORECHECK_NAME)
        assert {k: v for k, v in nr.items() if k != 'camera_extrinsics'} == {k: v for k, v in wt_nr.items() if k != 'camera_extrinsics'}
        diff = {k for k in set(nr) | set(ns) if nr.get(k) != ns.get(k)}
        assert diff == {'continuous_job', 'geometry', 'resident_pool_after_no_plan', 'stationary_rule'}, diff
        assert {k for k in set(nr['geometry']) | set(ns['geometry']) if nr['geometry'].get(k) != ns['geometry'].get(k)} == {'no_depth_detection_policy'}
        assert {k for k in set(nr['continuous_job']) | set(ns['continuous_job'])
                if nr['continuous_job'].get(k) != ns['continuous_job'].get(k)} == {'batch'}
        b0, b1 = ns['continuous_job']['batch'], nr['continuous_job']['batch']
        assert {k for k in set(b0) | set(b1) if b0.get(k) != b1.get(k)} == {'between_carton_recheck'}
        (tree / 'outputs/workbench' / mv.NORECHECK_NAME).write_text(json.dumps(nr, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        print('variant', mv.NORECHECK_NAME, '= nostop + between_carton_recheck, resident_pool_after_no_plan, no_depth_detection_policy, stationary_rule')
PY
NOSTOP=single_carton.field_obsR_20261214_eight_nostop.json
NORECHECK=single_carton.field_obsR_20261214_eight_norecheck.json
VUSE=$V; [ -e "$W/$NOSTOP" ] && VUSE=$NOSTOP; [ -e "$W/$NORECHECK" ] && VUSE=$NORECHECK
python3 - "$REF/start-field.sh" "$TREE/start-field.sh" "$TREE" "$COMMIT" "$OLD" "$VUSE" "$REF" "$FIX" <<'PY'
import sys
src, dst, tree, commit, old, variant, ref, fix = sys.argv[1:]
lines = open(src, encoding='utf-8').read().split('\n')
start = lines.index('set -u')
old_header = lines[1:start]
header = ['#!/bin/bash',
          f'# 2026-12-14 现场树：代码 = 提交 {commit}（分支 feat/eco65-eight-carton-20261213，未推送）；原生规划进程 install/moveit-dev21 未变。',
          f'# 配置 {variant} = 上一棵树的 {old} 依次再加（用户 2026-12-11 .. 12-14；"生成现场树，做真机测试"）：',
          '#   - 横带释放：纵带上没有可用释放点时，释放到两条横带 part_356 / part_387 上（12-11）；',
          '#   - 箱型 233×160×133 mm，最大外形 0.25 m（12-11）；',
          '#   - 顶吸：测得顶面不高于 0.36 m 的箱子吸顶面（第二层、底层），高于它的吸正面（顶层）；吸具长边沿 X 或 Y、在顶面内',
          '#     取离 J1 轴最近、至少 4 个吸盘能封住的位置；接近停在顶面上方 2 cm；吸顶面的箱子先沿正面水平拉出（抬 1 cm）再走；',
          '#   - 靠壁箱直线外拉都不行时：先竖直抬 3 cm，再离开侧壁横移最多 14 cm（不超过空隙），再外拉，转角不停车',
          '#     （顶层右箱要等中箱和左箱都取走才能横移到空出的中间位置）。',
          '#   前提：整机（机械臂、两条皮带、侧板、顶盖）相对箱堆近 0.15 m —— 箱堆正面到 J1 轴约 0.51 m（作业 51dcb764 时约 0.66 m）；',
          '#   离线 0.13-0.17 m 都能规划出 8 箱。只移机械臂、不移皮带和侧板，本树的布局就不对。',
          '#   第一次请先单箱、手放急停旁边看。',
          *(['#   12-14 晚修复（作业 3e664f7c 第 3 轮左箱）：两箱缝里属于另一只箱子的贴邻点云，切块后高出本箱顶面的那一小段',
             '#     仍算那只临箱（脱垛段允许被抓箱碰临箱、只记录，12-10）；以前被当成普通观测点，箱子在原位就被判碰撞。'] if fix == '1' else []),
          *(['#   12-14 晚（"没有开真空泵测运动规划，把\'三轮吸附未确认而停止\'的条件去掉"）：连续吸附未确认不再停止作业；',
             '#     吸附未确认的轮次也计入"开始作业"的箱数，作业到这个箱数（或没箱子、按停止）结束。'] if variant.endswith(('nostop.json', 'norecheck.json')) else []),
          *(['#   12-14 夜（作业 89ae9ad9 / d47746a3 / 38a94eaa 之后）：',
             '#     - 取消箱间复核：批内下一箱（含吸附失败后）不再拍复核帧，只看上一轮完成、释放确认，起点按实时关节判断',
             '#       （0.02° 内照原计划走；停稳且在 0.5° 内就从实时关节重规划接近段；否则这一批结束）；',
             '#     - 一次正常的"规划不出"（没有完整计划、预算用完）之后保留常驻进程池，下一次规划不再冷启动；取消或进程故障仍关闭；',
             '#     - 掩码里没有有效深度的检测，若其外圈 8 px 的有效点（至少 20 个）全在工作空间外，就按"工作空间外"忽略；',
             '#     - 取帧的停稳判据放宽："0.4 s 内关节变化不超过 0.02°"改为 0.1°（速度 0.5°/s 等其余不变）；',
             '#       执行起点检查（0.02°）和硬上限（0.5°）不变，臂还在收敛时执行前先等它停稳，必要时从实时关节重规划接近段。']
            if variant.endswith('norecheck.json') else []),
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
assert 'moveit-dev21' in '\n'.join(body) and 'ROS_DOMAIN_ID=42' in text
assert 'T=' + tree in text and variant in text and ref + '/' not in '\n'.join(body)
open(dst, 'w', encoding='utf-8').write(text)
PY
chmod +x "$TREE/start-field.sh"
echo "$TREE"
