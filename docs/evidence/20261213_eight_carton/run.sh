#!/bin/bash
# Offline runs of 2026-12-13 "顶3、中2、下3这8箱的连续卸货". Offline only, nice 19, own ROS domain (46), dev21, this worktree's src.
# Usage: run.sh NAME VARIANT LAYER D [extra replay args...]
#   LAYER top (frame 0860883c, 3 cartons) | l2 (frame ae234be9, 2 cartons) | bottom (synthetic frame of 20261212_base_shift_layers, 3)
#   D = robot base shift along base -X (whole unit, --stack-closer-m D; 0 = the field position)
WT="$(cd "$(dirname "$0")/../../.." && pwd)"; cd "$WT"
M="/home/jd/下载/code/eco65 pick and place"; T=/home/jd/eco65-field/20261211-06a8427/outputs/single_carton
export PYTHONPATH="$WT/src" ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-46} M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
name=$1; V=outputs/workbench/single_carton.field_obsR_$2.json; layer=$3; D=$4; shift 4
case $layer in
  top) rec=$(ls -d $T/0860883c*); n=3;;
  l2) rec=$(ls -d $T/ae234be9*); n=2;;
  bottom) rec="$M/outputs/base-shift-layers-20261212/bottom-frame"; n=3;;
  *) echo "unknown layer $layer"; exit 1;;
esac
tag=d$(printf '%03d' $(python3 -c "print(round($D*100))"))
o=outputs/eight-carton-20261213/$name/$layer-$tag; [ -d $o/batch ] && { echo "exists $o"; exit 0; }; mkdir -p $o
shift_args=(); [ "$D" != "0" ] && shift_args=(--stack-closer-m $D)
echo "== $name $layer $tag $(date +%T)"
nice -n 19 .venv/bin/python tools/replay_single_carton_record.py "$rec" --config $V --scene-only --output $o/scene "${shift_args[@]}" "$@" > $o.scene.log 2>&1 || { echo "SCENE_FAILED"; tail -3 $o.scene.log; exit 1; }
nice -n 19 .venv/bin/python tools/batch_feasibility.py $o/scene --config $V --output $o/batch --max-cartons $n --direct-next > $o.batch.log 2>&1
grep '^{' $o.batch.log | tail -4 | cut -c1-240
echo "RUN_DONE $(date +%T)"
