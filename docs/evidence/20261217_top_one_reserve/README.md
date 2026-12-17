# 2026-12-17 深夜：顶吸只留一个放置位，接近段搜索离 layout 多留 1 mm

用户 2026-12-17 "第 1 项照改，选 a"，针对现场作业 9803857e（树 20261217-af5a089，第 5 层中箱）。

## 起因
- 中箱 30 个顶吸候选（12..4 个吸盘各一个放置位 × J6 两个朝向），接近路线几乎相同；90 s 内只搜了 4 个。
- 4 个都在接近段被否：OMPL 找出的路径吸盘硬质部分（part_002_rigid / part_006_rigid）离左侧挡板
  layout_part_072 只有 1.492-1.498 mm（要求 1.5 mm）。失败点在接近段约 1/3 处（J1 约 68°，起点 98°，终点 7°）。

## 改动（显式开关，默认关）
- `contact_search.top_contact.placement.max_placements`：只保留排序后前 N 个 TCP 位置（吸盘最多优先），每个位置上找到的
  长边方向都保留（+X / -X 即 J6 两个朝向）。变体取 1。
- `approach_search_layout_reserve`：接近段请求带 `search_object_reserve`（所有 site STEP layout 零件，1 mm）；原生搜索阶段
  对这些零件要求 1.5 + 1.0 = 2.5 mm，最终发送路径检查仍是 1.5 mm。原生能力 `search_object_reserve_v1`，`install/moveit-dev23`。
- 变体 `single_carton.field_obsR_20261217_top_one*.json` = `layout_lip*` + 两项（`make_variant.py`）。

## 检查
- 新测试 `tests/test_top_grip_one_placement_20261217.py` 和相关测试集 43 项通过。
- dev23：`m710_clearance_test optimized` / `reference`、`tools/check_eco65_single_carton_native.py` 通过；
  临时脚本确认 dev23 接受该参数（接近段小规划 PASS），不存在的零件编号被拒（SEARCH_OBJECT_RESERVE_OBJECT_INVALID）。
- 未做：失败帧的离线重放，所以没验证这一帧的接近段能否在 2.5 mm 下搜出路径。实机验收 NOT_RUN。
