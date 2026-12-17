# 2026-12-17 evening: workspace floor at the site layout's floor (user "地面按layout来改，铝型材就是放在地面上的")

Field job 44b6060f (tree 20261217-497c9df): batch 1 took the fourth layer (3/3, the stacked-mask seam split worked on the
real frame). Batch 2, fifth layer (top z -0.036 m): all three cartons measured, then refused before any candidate
(GEOMETRY_UNCERTAINTY_OVERLAP_AT_REST x 6): their envelopes reach z -0.205..-0.210 (measured bottoms -0.198 / -0.185 /
-0.145), 5.5-6.0 cm through the site workspace's lower bound z -0.15 m (`site_boundary_2_0`, a configured region bound
since 2026-11, not a measurement). The RGB-D floor of that frame is about -0.82 m on both sides of the stack (x -1 .. -3 m):
three or four more layers stand below, cut off by the image border.

Change (configuration only, `make_variant.py`): `real_site.field_layout_floor_20261217.json` = the previous site scene with
`workspace_bounds_m[0][2]` = the lowest point of the site layout STEP parts in base_link, computed with the planner's layout
loader (CAD design transform): -0.7901 m, the feet of the 80 x 80 aluminium-profile frame posts (layout_part_051 / 173 /
405 / 300). Variants `single_carton.field_obsR_20261217_layout_floor*.json` = stack_split with only `site_scene` changed.

Effects: layout parts kept in the scene 30 -> 175 (the frame, lift and both BAS01 belts below -0.15 m were pruned as wholly
outside the bounds and are now obstacles); the voxel grid 1.8 x 1.6 x 2.09 m at 4 cm = 95 400 cells (limit 300 000); stack
support bodies reach down to the new floor; a release that finds no IK at its start height may now be lowered further
(down to the floor instead of -0.15 m, with the belts as obstacles); a released carton is modelled landing on the belt
(-0.27 m) instead of the old floor plane.

Not run: offline planning replays (fifth layer frame of 44b6060f and an upper-layer frame) - the field UI was open.
Physical acceptance NOT_RUN.
