# 2026-12-17：大臂门放宽到 60°，顶吸放置位在端点筛选后选，换面场景修复

用户 "按这两条改，大臂门可适当放宽，改完直接切换上真机"，针对现场作业 0869155c（树 20261217-18a9abd，第 5 层三箱）。

## 起因
- 18a9abd 在生成候选时只留吸盘最多（12 个）的放置位。这个位置在接近终点需要大臂偏离竖直 50.3°，被 45° 大臂门拿掉
  （上一作业 9803857e 里 12/11/10 个吸盘的位置同样是 50.3-52.7°）。
- "换另一面"（12-14 加）把中箱改成正面包络 0.168×0.158×0.219 m，但沿用了顶面包络 0.232×0.158×0.168 m 的场景；
  它在多目标预搜索里与顶吸并行，原生程序报 SINGLE_CARTON_TARGET_WORLD_MISMATCH，整个规划 4 s 内中断，
  顶吸的审核被取消，左右两箱没搜。

## 改动
- 代码（始终生效）：
  - `planner.top_placement_cap`：`max_placements` 改在端点筛选之后用：从通过筛选（CLEAR）的顶吸候选里取生成顺序中
    （吸盘最多优先）前 N 个 TCP 位置，每个位置的所有方向（J6 两个朝向）都留；没有 CLEAR 时从全部筛选过的里取。
    记录 `<箱>-top-placement-cap.json`。候选生成不再截断。
  - `planner.target_world`：目标的包络与共享场景里同编号的箱子不同（换面）时，本目标的场景用它替换，另行上传。
  - 单个目标的请求被原生程序以 `SINGLE_CARTON_*` 拒绝时，只记这个目标失败（TARGET_REQUEST_REFUSED_BY_NATIVE），
    继续下一个目标；进程故障、取消、时间用完仍按原样结束。
- 变体 `single_carton.field_obsR_20261217_gate60*.json` = `top_one*` + `posture_preference.upper_arm_max_from_vertical_deg` 60。

## 检查
- 测试见 `tests/test_top_grip_one_placement_20261217.py`。没有做失败帧的离线重放（用户要求直接上真机）。实机验收 NOT_RUN。
