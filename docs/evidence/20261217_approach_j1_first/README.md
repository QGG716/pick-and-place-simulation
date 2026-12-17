# 2026-12-17：接近段先转 J1，过渡点圆角不停车

用户 "用a"，针对现场作业 ec31040a（树 20261217-6944926，第 5 层中、左两箱顶吸）。

## 起因
- 从观测起点（J1 98°）直连到顶吸接近终点（J1 6° / 22°）的关节直线，在 J1 70~75° 时吸盘硬质部分离左侧挡板
  layout_part_072 1.490~1.498 mm（要求 1.5 mm）；经观测位过渡是同一条线；OMPL 5 s 内 4 次都没搜出路径
  （回查前几次作业，不加 1 mm 搜索余量时也一样，所以之前"OMPL 路径贴界"的判断是错的）。

## 改动
- 变体 `single_carton.field_obsR_20261217_j1_first*.json` = `gate60*` +
  - `approach_via_point {mode: J1_AND_WRIST_FIRST}`（已有机制，2026-12-02 起默认关）：直线不通时经过渡点
    "J1、腕部到目标，大臂小臂保持起点"（再按 5° 后倒），两段都按原规则筛查。
  - `via_blend {mode: BLEND_THROUGH_VIAS, fractions [0.4, 0.2, 0.1], without_blend: NOT_USED}`：过渡点圆角，整条路径一次
    检查、一次时间最优化，不停车；圆角都不通过时不用过渡点（照旧直连及其回退），不会在过渡点停车。
- 代码：`via_blend.without_blend`（JOIN_AT_REST 缺省不变 | NOT_USED）。

## 检查
- `tests/test_approach_j1_first_20261217.py` 及相关过渡点测试 120 项通过。
- 离线重放见下方。实机验收 NOT_RUN。
