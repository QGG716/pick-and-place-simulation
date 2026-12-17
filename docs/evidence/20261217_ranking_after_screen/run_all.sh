#!/bin/bash
cd "/home/jd/下载/code/eco65 pick and place/outputs/fast-cycle-20261216"
export PYTHONPATH="/home/jd/下载/code/eco65 pick and place/outputs/fast-cycle-20261216/src" M710_MOVEIT_INSTALL_PREFIX="/home/jd/下载/code/eco65 pick and place/install/moveit-dev23" ROS_DOMAIN_ID=77
A=/home/jd/eco65-field/20261217-3dd040c; B=/home/jd/eco65-field/20261217-3dd040c-gate80
CA=/tmp/claude-1000/s/796857172330/scratchpad/rank_after_screen/20261217-3dd040c.json
CB=/tmp/claude-1000/s/796857172330/scratchpad/rank_after_screen/20261217-3dd040c-gate80.json
for spec in "$A d480b5239eff401ab6e47b0c7dc53d32 $CA" "$A a3d790dc07ae49b0917e70835433c2af $CA" "$B 1d1bddc7d47447ab977f7a9e8c33ec10 $CB" "$B 470c5790cba5457cbc2e6bb5b8a1a86f $CB" "$B cf821db52dbd4c45a4498c66fdb37482 $CB"; do
  set -- $spec
  for v in old new; do
    o=/tmp/claude-1000/s/796857172330/scratchpad/rank_after_screen/$v-${2:0:8}; rm -rf $o
    s=$(date +%s.%N)
    OLD=$([ $v = old ] && echo 1 || echo 0) nice -n 5 .venv-workbench/bin/python /tmp/claude-1000/s/796857172330/scratchpad/rank_after_screen/run_replay.py tools/replay_single_carton_record.py $1/outputs/single_carton/$2 --config $3 --frozen-scene --output $o > /tmp/claude-1000/s/796857172330/scratchpad/rank_after_screen/$v-${2:0:8}.log 2>&1
    echo "$v ${2:0:8} rc=$? wall=$(echo "$(date +%s.%N) - $s" | bc)" >> /tmp/claude-1000/s/796857172330/scratchpad/rank_after_screen/summary.txt
  done
done
echo DONE >> /tmp/claude-1000/s/796857172330/scratchpad/rank_after_screen/summary.txt
