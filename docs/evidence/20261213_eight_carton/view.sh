#!/usr/bin/env bash
# 三维查看器：2026-12-13 "顶3、中2、下3 这 8 箱"的离线结果。只显示，不改场景、不动机器人。
# 用法：docs/evidence/20261213_eight_carton/view.sh [single|two|rise] [查看器的其他参数]
#   single（默认）：只用一个底座位置 -X 0.15 m（用户 2026-12-13 "机械臂底座的位置只能有一个"），同一套配置
#                   single_carton.field_obsR_20261213_eight_single.json：顶层正吸（右箱先抬 3 cm、向 -Y 横移 14 cm 再外拉），
#                   第二层、底层顶吸
#   two：被否掉的两位置方案（顶层 -X 0.05 m、下面两层 -X 0.15 m，配置 _eight_final）
#   rise：-X 0.15 m 时顶层右箱外拉抬升 4 cm 仍失败的对照（配置 _eight_final 的 r04p02 变体）
# 底座移动：图以现在的底座为原点；橙杆 + 半透明橙块 = 移动前的底座，白杆 = 现在的底座，杆顶橙色箭头 = 移动方向和距离
#   （“底座移动视角”从侧面看，“相机视角”从相机看）
cd "$(dirname "$0")/../../.."
group=${1:-single}; [ $# -gt 0 ] && shift
W=outputs/workbench; O=outputs/eight-carton-20261213
case $group in
  single) config=$W/single_carton.field_obsR_20261213_eight_single.json
          args=(--replay "$O/single/top-d015=顶层·正吸·底座-X0.15m"
                --replay "$O/single/l2-d015=第二层·顶吸·底座-X0.15m"
                --replay "$O/single/bottom-d015=底层·顶吸·底座-X0.15m");;
  two) config=$W/single_carton.field_obsR_20261213_eight_final.json
       args=(--replay "$O/final/top-d005=顶层·正吸·底座-X0.05m"
             --replay "$O/final/l2-d015=第二层·顶吸·底座-X0.15m"
             --replay "$O/final/bottom-d015=底层·顶吸·底座-X0.15m");;
  rise) config=$W/single_carton.field_obsR_20261213_eight_r04_p02.json
        args=(--replay "$O/r04p02/top-d015=顶层·正吸·底座-X0.15m·外拉抬升4cm");;
  *) echo "用法：$0 [single|two|rise]"; exit 2;;
esac
export M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-46}
exec nice -n 10 .venv/bin/python tools/view_field_failures_in_sim.py "${args[@]}" --config "$config" --size 1800x1050 "$@"
