# 2026-12-17 night: order fix and cup lips vs layout parts record only (user "第 1 项（修排序）直接做，第 2 项选 a")

Field job 7d6819a1 (tree 20261217-31d3625, fifth layer, top z -0.04 m) ended NO_COMPLETE_PLAN after 90 s:

1. The right carton (det 2) was seen by its top face only (its front cut by the image border, HIDDEN_EXTENT); the order
   test took that face as a carton resting on the middle one (footprints overlap 2.6 cm, the stack stands 12 deg off
   -X), so the middle carton was skipped CARTON_RESTING_ON_TOP and only the left carton was queued.
   Fix (code, always on, continuous/job.py target_order): an unmeasured carton counts as resting on a measured box only
   when its visible top is more than the layer tolerance (0.05 m) above the box's top. Test
   `test_unmeasured_carton_beside_at_the_same_top_does_not_block_20261217`.
2. The left carton's top grip (12 cups on the top) planned contact, detach, transfer and return on 6 candidates; each
   failed its direct approach by cup lip part_006_lip 1.496 mm from side panel layout_part_072 (1.5 mm required), then
   the 5 s OMPL fallback, until the 90 s deadline.
   Fix (option a): `layout_lip_contact {mode: CUP_LIPS_MAY_TOUCH_SITE_LAYOUT_RECORD_ONLY, basis}`: the terminal lip of
   every connected cup may touch every site STEP layout part (category site_layout_cad) in every stage; cup bodies,
   connectors, plates, the rest of the tool, the robot and the carried carton keep every rule. Every segment's sent path
   is re-checked without it (record only, `*-layout-lip-contact.json`). Native capability
   `layout_lip_contact_record_only_v1` (eco65_single_carton.h, the pairs after the target-cup pairs) in
   `install/moveit-dev22` (dev21 untouched).

Variants `single_carton.field_obsR_20261217_layout_lip*.json` = layout_floor + layout_lip_contact (`make_variant.py`).
Physical acceptance NOT_RUN.
