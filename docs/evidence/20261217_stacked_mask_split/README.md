# 2026-12-17 a mask over two stacked cartons is cut at their seam (user "方案 1：按接缝切开")

Field job 6c9672cc (tree 20261217-cc22e66): layers 2 and 3 (5 cartons) ran; at the fourth layer (frame d409d628) the
middle carton's mask ran over the front of the carton below (fronts coplanar). Its front plane was 0.291 m high, the
recovery refused it (MASK_MIXED_NEIGHBOR_OR_NONCUBOID -> HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD); as the layer's
first carton in the middle-left-right order it stopped the batch with an empty queue, reported as NO_ELIGIBLE_TARGET [].

Change (explicit `geometry.stacked_mask_split {mode: SPLIT_AT_HORIZONTAL_SEAM_WHEN_FRONT_TALLER_THAN_A_CARTON, basis}`,
absent = unchanged; `single_carton/stacked_mask_split.py`), before the box recovery (runtime.perceive, standing
observation, offline replay): a front toward the robot (normal within 20 deg of base X) higher than
max_carton_extent_m + 12 mm with a horizontal RGB seam (mean vertical gradient per 3 mm height bin >= 3 x the median,
at least 0.10 m below the front top and 0.03 m above its bottom, upper part no higher than the limit) is cut along a
line through the first front rows below the seam; the upper part keeps the detection index, the lower part is
appended (repeated for three cartons). Records `stacked-mask-split.json`, `stacked_mask_split` in each detection.
Also: an empty batch queue stopped at an unmeasured carton now ends `LAYER_STOPPED_AT_UNMEASURED_CARTON` (with the
detection and its reason; stop frame written) instead of NO_ELIGIBLE_TARGET [] - label only.

Frame d409d628 (stop frame record ba0a6ceb, field configuration loader): before - boxes 1, 4, rejected 0
(HIDDEN_EXTENT), 2, 3 (RESTING_UNDER); after - boxes 0 (0.253 x 0.168 m face), 1, 4, rejected 2, 3 and the cut-off
lower part 5 (RESTING_UNDER). Cut: front 0.291 m, seam z -0.043 m at 5.0 x the median, upper front 0.162 m
(`d409d628_after_split.png`).

Scan of 77 saved frames of the field trees 12-12..12-17 (383 masks, `scan.txt`, `scan_13_cuts.png`): 13 cuts, all two
stacked fronts of one column in one mask, upper fronts 0.105-0.162 m; before the facing and 0.10 m rules a person's
legs (2) and cuts 5-6 cm below the top (4) were found and are now left alone.

Not run: planning replays of the frame (the field UI was open: no heavy replay beside it). Tests:
`tests/test_stacked_mask_split_20261217.py` + continuous job / stop frame / start sets, 84 passed. Physical acceptance
NOT_RUN.
