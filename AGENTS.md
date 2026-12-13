# December 13 full-face simulation: upper-arm gate opened step by step, second pass over L4 / L5 (offline)

User 2026-12-13: "适当放开上臂门，再试试L5和L4未卸下的箱子" (with 12-10 "你先逐渐放开、依次测试，最后我再来定"). Offline simulation only;
simulator options, default off; no change to `single_carton/*.py`, the field path, configuration or trees. Everything of the
sections below stays in force unless named here.

- Simulator `--resume-chain RUN` (a finished `--decisions-20261212` run): the cartons it unloaded stay gone, the ones it left are
  tried again in the job order, continuing its chain from its last unloaded carton (end pose, lift height, clock, that carton's
  release / clearing / empty return); its attempt folders are linked and report and timeline merged. `--gate-steps-deg 65,70,75,80,90`
  (needs --decisions-20261212): per carton on L4-L6 the upper-arm gate (checked on the approach-end IK branches only) opened step by
  step, the first step with a plan kept; transverse belt over every step first, then longitudinal; chained start first, then the
  observation start. Steps and the 90 deg cap are the implementer's values.
- Result (`docs/evidence/20261213_gate_pass2/README.md`, resumed from `full-gate60`): L5 C1 at 65 deg, L4 C3 at 70, L4 C2 at 75
  (top grip, longitudinal belt, all chained; upper arm 61-73 deg at the approach end, 70-86 deg at the contact end): 23 of 30
  (transverse 13, longitudinal 10), timeline 1324.2 s. L4 C1 none up to 90 deg: at 90 its top-grip approach paths keep tool part_000
  1.497-1.498 mm from the left side panel 072 (1.5 mm required). L5 C1 on the transverse belt fails at every step only on its empty
  return (not executed when chained): cup lips 1.493-1.496 mm from 072. Pending the user: the gate value, the L4 C1 approach, whether
  each chained carton's return must still be planned. 3D viewer `--run chain-g60-pass2`. Physical acceptance NOT_RUN.

# December 12 full-face simulation: chained cartons, lift in the pick-and-place cycle, transverse belt at the synchronised height (offline)

User 2026-12-12: "一是从上箱的释放点直接去下一箱的抓取点，相邻两箱的抓放要衔接起来，二是所有箱子尽量放横带，落箱高度是箱底-5cm，三是把横带升降
加入抓放环节，参考 .../feat/v0.5-moveit2-native-single-carton，四是横带达不到落箱高度要求的，才放纵带". Offline simulation only
(no device, no lift or belt command); explicit switches and simulator options, default off; the field path, configuration and
trees unchanged. Everything of the sections below stays in force unless named here.

- `release_strategy.transverse.free_release {mode: ANY_POINT_ON_THE_TRANSVERSE_BELTS_LIFT_SYNCHRONISED, receiver_part_patterns,
  basis}` (transverse_sync.py): any point on belts 356 / 387 with the belt surface exactly at the carton's rest bottom - sync_drop
  (0.05 m), the carton carried out at its height; a height outside the lift range is LIFT_OUT_OF_RANGE and that carton goes to
  plan B (longitudinal belt). Supersedes, under this mode, the 12-10 LIFT_CLAMPED free release (other lift heights / the clamp,
  the carton lowered to 5 cm above the belt).
- Simulator `--decisions-20261212` (with 12-10b): per carton every grip on the transverse belt first, then the longitudinal belt;
  the next carton starts from the previous end (plan A: withdraw end, plan B: release pose); only when no plan from there (or the
  lift sweep blocked there) the previous plan's empty return is executed and the carton planned from the observation start; the
  empty return keeps the observation start's J1 (`planner.return_j1_reference`, None = unchanged). A lift move happens before the
  approach with the robot at rest, checked once natively against the swept envelope `world_at_lift(..., h_high)` (v0.5 checked
  10 mm steps); `chain-timeline.json` orders segments, 1 s grip / release dwells, waits for the belts to clear (before a lift move
  and after a transverse release, 12-07 item 5), lift moves (0.05 m/s), rule L for plan B after plan B. Lift speed and dwells are
  the implementer's values pending the user; gate 60 deg as round 2 (pending).
- Bug fix: `LiftMechanism.boxes(h, h_high)` includes the largest slider shift (at dy = 0) when the interval crosses it (only the
  swept envelope; `boxes(h)` unchanged).
- Result (gate 60, `docs/evidence/20261212_chain_lift/README.md`): 20 of 30 (transverse 13, longitudinal 7: L10 / L11 out of the
  lift range, L9 C1 whose contact hits the raised longitudinal belt part_191 at h 0.445); 18 chained, 2 back via the observation
  start (L9 C2 / C3: approach from the longitudinal release pose grazes part_191); L5 C2 newly planned from the chained start;
  drops 0.050 m, edges 0.00 deg; timeline 1190.7 s, motion 1546 -> 1108 s (-28 %) at 0.10 rad/s. L4 C2 / C3, L5 C1: gate 60 deg.
  The field re-observes each layer (lift home, arm at the observation start), which breaks the chain there: pending the user.
- 3D viewer: `tools/view_face_layers_in_sim.py --run chain-g60 --view 1` plays the whole chain (lift parts moving, cartons taken
  and riding the belts by the clearing model; display only). Physical acceptance NOT_RUN.

# December 10 second round of the full-face simulation (current active override)

User 2026-12-10, seven items on the first round (quoted in docs/evidence/20261210b_face_round2/README.md): as many cups on the
face as possible, the array along Y or Z; carton edges parallel to the belts at release; L8 C3 "J1逆时针转大半圈 ... 要杜绝";
top grips may seal partially when out of reach; L4-L6 "适当放宽大臂门"; on item 3 (lift / longitudinal belt following) "按现状来";
on the gate value "你先逐渐放开、依次测试，最后我再来定". Everything of the sections below stays in force unless named here.
All explicit switches, default off, PYTHON flow only; the field path and configuration are unchanged.

- `contact_search.single_contact.orientation: MOST_SEALS_LONG_SIDE_Y_OR_Z` (geometry.py): front grips try the array
  upright (long side along Z, the configured one) and lying (long side along Y, both ways), ordered by the expected sealing
  cups, the configured one first on a tie. Supersedes, under this switch, the 11-28 upright array as the only orientation.
- `contact_search.top_contact.partial_seal_shift {mode: TOWARD_ROBOT_AFTER_CENTRED, steps_m, min_sealing, basis}`: after the
  centred top contact, the same pose shifted in the top face towards the J1 axis by steps_m (22.5 / 45 / 67.5 / 90 mm), kept
  with at least min_sealing (4) sealing cups. With either switch, CLEAR candidates are planned most sealing cups first
  (order only, every check unchanged).
- `release_pose.edge_alignment` (ported from a04e246) for the longitudinal release; `posture_preference.j1_window_deg`
  [-60, 120] (implementer's values): IK branches (approach, release, release reference) outside the window are not used, and
  every planned and sent state must lie inside it.
- Simulation `--decisions-20261210b --relaxed-gate-deg G`: the first round plus these, L4-L6 top grip first with the
  upper-arm gate at G (50-90 deg swept; was removed on L4 / L5). Results (180 s per attempt, before the most-seals order;
  the 600 s rerun was stopped by the user after gate 50 L6): L7-L11 15/15 (12 transverse, 3 longitudinal), L6 3/3 from 60 deg
  (2/3 at 50), L5 only C3, L4 none at any gate; top-down 19 of 30 at 60 deg. L4 / L5 C1 / C2 pass the gate from 61-83 deg but
  every candidate's straight approach from the observation start brings cup lip part_002_lip within 1.5 mm of the left side
  panel layout_part_072 (OMPL 5 s finds no detour); their contact, +Z detach and nearest-belt release do plan. Gate value
  pending the user. Physical acceptance NOT_RUN.

# December 10 full-face simulation by the user's ten items (current active override)

User 2026-12-10 on the face-layer 3D viewer, ten items (quoted in docs/evidence/20261210_face_decisions/README.md): L1-L5
"够不着就算了，从够得着的地方开始搞"; L10 / L11 "放置位不必固定在纵带的固定位，放到横带和纵带（x坐标小于机械臂基座的位置）上都行";
side-panel cartons "吸附后先沿+Y运动再沿+X脱垛，或者吸箱子的右侧面 ... 在直线脱垛失败后，都可以用此规则" (and -Y / left face for
L8 C3); C3 of L9-L11 "若是放纵带，则可以尝试脱垛后多沿+X方向运动一段"; L9 C3 "放横带（优先）"; questions on L7 C2 / C3 top grips
and L6 C1; L4 / L5 "首选顶吸放横带，再把对大臂和小臂的构型限制去掉"; "沿着y轴方向的两段传送带都是横带". Everything of the sections
below stays in force unless named here. All explicit switches, default off, PYTHON flow only; the field path and configuration
are unchanged.

- `detach_two_leg_profiles {mode: LATERAL_OR_LIFT_THEN_OUT_OF_STACK, out_of_stack_base_xy, side_walls_y_m, near_wall_m,
  lateral_shift_m, lateral_rise_m, top_lift_m, pull_clearance_m, basis}` (planner.py): detach profiles of two straight
  LINs joined at rest in the one detach segment (`plan_lin_legs`; the sent path audited in full), after the configured
  profiles: a front grip within near_wall_m of a side wall first moves away from it (LATERAL_<mm>MM_THEN_OUT), a side grip
  along its face normal (its own straight pull is not used), a top grip lifts (LIFT_<mm>MM_THEN_OUT); then out of the
  stack by the envelope extent along that direction + the clearance. In a merged detach_transfer the turn leaves the last
  leg. Supersedes, under this switch and after the straight profiles, "正吸的脱离方案只能是走直线" (2026-11-28).
- `contact_search.side_contact {mode: SIDE_FACE_CENTER_LONG_SIDE_ALONG_FACE_LENGTH, long_side_toward, ...}` (geometry.py):
  a box bound to a side face (horizontal normal closer to base Y): array centred, long side along the face's longer side.
- `release_strategy.transverse.free_release {mode: ANY_POINT_ON_THE_TRANSVERSE_BELTS_LIFT_CLAMPED, receiver_part_patterns,
  lift_offsets_m, basis}` (transverse_sync / transverse_plan): plan A for every grip face; lift at the synchronised height
  clamped into the range, then lower by each offset (never LIFT_OUT_OF_RANGE); the carton, attitude kept, carried by one LIN
  from the detach end onto any listed belt, 5 cm above it (least move inside, 10 mm reserve). Supersedes, under this switch,
  "H_sync never clamped" (12-07) and the single receiver; the simulation lists both belts along Y (layout_part_356 on the
  lift, layout_part_387 behind it).
- Simulation `tools/simulate_eco65_face_release_layers.py --decisions-20261210`: the above with the implementer's values
  (shift 6 / 12 cm with 1 cm rise, top lift 2 cm, walls within 6 cm, lift offsets 0 / -15 / -30 / -45 cm), L1-L3 not
  attempted, L4 / L5 top grip first without the 45 deg upper-arm gate (soft preference, arm-facing rule and every other check
  unchanged; supersedes "偏竖直 >45° 不尝试" for these two layers in this simulation only), straight pull clearances
  6 / 16 / 26 cm, longitudinal region TCP x -0.18..-0.02, y -0.34..-0.26, side grips for C1 / C3 after front and top.
  Results at 20 mm (docs/evidence/20261210_face_decisions): layer by layer L4-L11 17 of 24 (10 transverse, 7 longitudinal;
  12-09: 9), top-down 14 of 33 (12-09: 4). "Lateral 6 cm then out" saved the L11 / L10 / L9 corner cartons (longitudinal),
  "lift 2 cm then out" the L7 / L6 top grips (transverse); side grips and the longer pulls saved none. Still failing:
  L8 C3 (panel 341, link_2 / link_5 self clearance), L6 C1 (45 deg gate for every grip; L6 not in item 9), L5 C1 / C2 and
  L4 (lift parts and arm-tool clearance; IK exists without the gate). Plan A front grips take 103-136 s (two 39 s wrist
  turns). Bug fixed on the way: a colliding second-leg start was taken for "carton blocked at rest" (L5 C1 rerun). The 3D
  viewer opens these runs first. Physical acceptance NOT_RUN.

# December 9 top suction and the full face by release layers (current active override)

User request 2026-12-09 "一是加入顶吸，二是按'改正后的分层大致是这样'，看能否把一面箱子都卸完" (after the review of plan A on
the 25 records: front grips onto the transverse belt only between the lift range limits, mostly the "upper arm near
vertical, forearm rising, wrist down" configuration; long-edge-inward cartons never fit the belt), decisions the same day:
"CAD 底脚底面" (ground for the full-face simulation: CAD Y -0.111 = base z -0.789, the lift range measured from it; the
U1 measurement of the robot base height above the floor is still open) and "夹到行程内" (a top grip onto the transverse
belt: belt = rest bottom - 5 cm clamped into the lift range, released 5 cm above the belt; supersedes "H_sync never
clamped" for top grips only, under the switch below). Everything of the sections below stays in force.

- `contact_search.top_contact {mode: TOP_FACE_CENTER_LONG_SIDE_ALONG_FACE_LENGTH, long_side_toward, max_normal_from_z_deg,
  basis}` (absent = unchanged): when the target box is bound to an observed top face (the native binding needs the
  gripped face as the box's local +Z, so one search has one grip face), the array centre at the face centre, its long
  side along the face's longer side, one candidate per listed direction; seal / contact checks unchanged.
- `release_strategy.transverse.top_suction {lift: CLAMP_TO_RANGE | SYNC_NOT_CLAMPED, basis}` (absent = a top grip gets no
  plan A, PLAN_A_TOP_SUCTION_NOT_CONFIGURED): plan A for a top grip lifts straight up (the configured pull; further up
  when the release is higher), carries the carton at the kept attitude in one LIN onto the belt (least move inside the
  10 mm reserve), releases 5 cm above it, withdraws along the normal. Top grip = face normal more than 45 deg from
  horizontal, pointing up (the detach_profile_policy split).
- Planner attribute `strategy_plans` (offline drivers only; absent = plan A then plan B). PYTHON flow only; the field
  path is not wired (no re-framing of measured boxes on their top face, no grip order in the continuous job); the field
  configuration is unchanged.
- Offline full-face simulation `tools/simulate_eco65_face_release_layers.py` (field cycle, 175x133x113 LONG_HORIZONTAL,
  3 x 11, per carton plan A then plan B, preferred grip by the 2026-11-27 rule), evidence
  `docs/evidence/20261209_top_suction_face_layers`: at 20 mm from the scissor end 4 of 33 top-down, 9 of 30 layer by layer
  (L6-L11 only, one onto the transverse belt: L6_C3 top grip); at 120 mm (about the field distance) 8 of 33 layer by
  layer (L7-L11, all front grips onto the longitudinal belt). L1-L5 have no IK within the 45 deg upper-arm gate for
  either grip: a full face is not unloadable with this layout. No threshold, clearance or criterion changed; physical
  acceptance NOT_RUN.
- 3D viewer `tools/view_face_layers_in_sim.py` (user 2026-12-10 "先在三维里看"): clickable face map (released transverse /
  longitudinal / no plan / not tried / fixed structure, short reason) and, per carton, the plan playback or each failed
  attempt's states from its own records (gate-rejected joints, carried carton where the direct transfer line first lost
  the clearance, straight line as far as continuous numeric IK follows it, pose without IK with the nearest pose without
  the gate, lift beyond its range). Display only; numeric IK there is display, not planning.

# December 7 release onto the transverse belt with the lift synchronised, grasp attitude kept; longitudinal belt as fallback (current active override)

User decisions 2026-12-07 with the task file `任务书_放箱改到横带_升降同步_20261207.md` (copy in
docs/evidence/20261207_transverse_sync/): (1) "剪叉机构的放置高度是400mm，升降范围是0-600mm", (6) "400 mm是离地面，
0–600 mm是在400mm的基础上再往上", (10) "400 mm是剪叉顶板上表面"; (2) "升降同步（带面 = 箱底 − 5 cm）"; (3) "首选吸具水平
（保持抓取姿态）放到横带，不行的话再把横带和纵带降到现有高度后，再放到纵带"; (4) "横带运行方向是+Y到-Y"; (5) "下层箱的接近被带上的
箱子挡住时：等清空后再规划"; (7) "升降和传送带都是用485接口"; (8) "位置反馈用拉线传感器"; (9) "横带速度是0.2m/s"; (12) "升降、输送带、
拉线传感器都在同一条总线上，是当前工程的上位机在控制". On the phase 0 report (2026-12-07): "保持原时序" (the lift reaches H_sync
before the approach, task 4.4.2 unchanged) and "确认 4.6". Everything of the earlier sections stays in force.

- `release_strategy` (transverse_sync.py; absent = unchanged; PYTHON flow, OBSERVATION_RELEASE_SEPARATE with a release region,
  site layout roles and lift; config.issues checks each): order [TRANSVERSE_SYNC_KEEP_GRASP, LONGITUDINAL_TOOL_DOWN_AT_HOME_LIFT],
  every threshold with its basis, no defaults. Plan A (transverse_plan.py) runs the unchanged search, checks and audits on the world
  with the lift at H_sync = release-point envelope bottom - 0.05 m (`mechanism.boxes(h)`, h in every moved object and the scene
  fingerprint; out of the 400-1000 mm top-plate range -> LIFT_OUT_OF_RANGE, never clamped): the straight OUTWARD pull continued along
  the same normal until the carton enters across the transverse belt (STEP layout_part_356, 10 mm edge reserve), a straight transfer
  along the belt at the kept attitude, release (landing support must be the belt part, attitude within 2e-4 rad), the withdraw LIN
  along the face normal, the empty return; segments approach, contact, detach, transfer, withdraw, return_empty. Failing that, plan B
  = the current release rule and scene unchanged, the whole target planned again. Reason codes LIFT_OUT_OF_RANGE,
  RECEIVER_FIT_FAILED, PLAN_A_NO_SEGMENT(stage, cause) with cause RAISED_TRANSVERSE_BELT counted separately.
- November 16 section 6 "Still excluded: conveyor or lift commands" is superseded for the lift only (decision 2); conveyor commands
  stay excluded. No lift command reaches a device: `lift_interface` NOT_AVAILABLE (field variant: plan A not searched,
  LIFT_INTERFACE_NOT_AVAILABLE, plan B = current behaviour) or OFFLINE_PLAN_A_NOT_EXECUTABLE (offline only; Cycle.ready refuses a
  plan A result); AVAILABLE is refused by the configuration check until the field adapter (task section 6) is reviewed.
  rs485_bus.py: the one exclusive bus owner (Modbus RTU, serialised), station / baud checks, the draw-wire reader refusing without the
  manufacturer's register table (U2 pending), Kinco frames only from configured object addresses with commands enabled - not wired
  to any cycle.
- Task 4.6 (confirmed): `release_strategy.receiver_vision` - detections whose centre lies in the transverse / turning belt volume
  (belt surface + 0.20 m at the observation's lift height) are RECEIVER_OCCUPANT, never targets, still obstacles; the
  debug_near_target_obstacles front corridor (still on) does not remove RGB-D objects touching that volume (the near rule unchanged).
- Variants: `single_carton.field_obsR_transverse_sync_20261208.json` (= `_20261208_support_front_pull` + release_strategy
  NOT_AVAILABLE + receiver_vision) and offline `single_carton.offline_transverse_sync_plan_a_20261208.json`. The active field
  configuration is unchanged. Offline replay of the 25 0a records (docs/evidence/20261207_transverse_sync): plan A 5/25 (another
  wrist configuration, +41-46 s per carton), fallback causes raised belt 15, belt too narrow for the 5 short cartons 5; plan B
  deterministic 5/5 identical to the current behaviour. Not done: the outfeed corridor / WAIT_CLEARING in the batch flow (pure functions only), per-candidate
  lift height in the C++ candidate loop, 4.7 order timing, the lift adapter in the cycle. STEP mechanism inconsistent with the field
  (upper slider beyond its HG30 rail end 7-59 mm over 400-950 mm). Physical acceptance NOT_RUN.

# December 7 own support front vertical and aligned, pull by the extent along the pull, thickness check (current active override)

User decisions 2026-12-07 (after the 0a analysis: 96 of 125 rejected release points were the five
long-edge-inward records 21610fb9, a4fd78b6, bf0ab8b6, ca7aee32, f2482243, all hitting their own
support on the transfer line). Everything of the earlier December 7 sections stays in force.

- "在真实场景中，上层箱子和下层支撑体沿在x轴最大值处是对齐的", "支撑体去掉倾斜外凸（正面竖直），让顶面前棱
  和上箱正面对齐": `geometry.support_front_policy {mode: VERTICAL_ALIGNED_TO_UPPER_FACE,
  alignment_tolerance_m: 0.05, basis}`. The possible-lower-body box of `infer_supports` and
  `general_supports` was aligned with the fitted (2-4 deg tilted) support plane, so its front leaned
  out by height x tan(angle): the top-front edge stood 14-46 mm (median 29) in front of the upper's
  measured face at the target (0a replays; the task table 15-47). Now: front a vertical plane through
  the upper's measured bottom-front edge (when the lower's own front bound is within 0.05 m, else
  vertical at that bound, recorded LOWER_FRONT_NOT_ALIGNED), top still the support plane, nothing
  above it; built as a top slab (plane pose) plus a body (vertical front), ids `<body>_top` /
  `<body>_body` with the body's category, binding and support plane. With an aligned front the lower's
  own returns in the removed lean stay represented by the support (the user's premise above, confirmed
  2026-12-07 "可以，就这样"; recorded per body); the same switch cuts an observed support and a rest-overlap support piece under the target
  at that plane (task section 1.2: measured 7.6-16.3 mm past it on 9 of 9 such objects of the 0a / be8ad081
  targets).
- "外拉 = 厚度 + 6 cm，对高箱是ok的", "矮箱的余量定 6 cm": `detach_pull_extent {mode:
  ALONG_PULL_DIRECTION, basis}` - the straight pull is the envelope's extent along the face normal
  plus the clearance (was its largest extent; also the merged segment's straight minimum of the
  OUTWARD profiles); the new variant has `detach_outward_clearance_m: [0.06]`.
- Thickness check (answer to "如果厚度测得不准，要怎么办"): `missing_boundary_policy.thickness_check
  {mode: GROW_TO_TYPE_EDGE, tolerance_m: 0.012, basis}` - own measured thickness above the default
  by more than the tolerance takes the carton-type edge that covers it (THICKNESS_GREW_TO_TYPE_EDGE);
  an evidenced face edge matching no type edge falls back to the maximum extent and the largest-extent
  pull (CARTON_SIZE_MISMATCH); an edge without boundary evidence is a lower bound (largest consistent
  edge); midway spans take the larger; `carried_box` uses the same per-axis assignment.
- Explicit switches, default off, PYTHON planning flow only; new dated variant
  `single_carton.field_obsR_20261208_support_front_pull.json` (= `..._20261207_default_size.json`
  + the three). Offline replays (docs/evidence/20261207_support_front_pull): 25/25 0a and both
  be8ad081 cartons PLAN_READY; the five long-edge-inward records take their first release point with
  no own-support rejection (V0 of this task: 66), 18.7-22.7 mm from their own support on the transfer
  (V0: 1.6-4.5); straight pull of the tall cartons 0.248 -> 0.179 m, detach_transfer -2.4 s median.
  No threshold, release grid or J1 rule changed; the active field configuration is unchanged.
  Physical acceptance NOT_RUN.

# December 7 field decisions: missing boundary at the default size, carried carton vs supports record-only (current active override)

User decisions 2026-12-07 after field job d1845009 (tree 20261207-c3051ff, variant `_ui_sweep`, frame
be8ad081: no complete plan; the left carton's left edge had no boundary evidence and grew 7.2 cm by
the maximum extent, so every loaded transfer swept side panel layout_part_072; the right carton was
rejected by SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION at the detach end). Everything of the earlier
sections stays in force unless named here.

- "缺失边界、取最大尺寸这条要取消掉，缺失边界，按默认尺寸"; the default size the same day "长175mm×宽
  133mm×高113mm" with "最近的测试都是长宽这一面面向机械臂" (first chosen 170x128x101):
  `geometry.missing_boundary_policy {mode: DEFAULT_SIZE, size_m: [length, width, height], facing,
  basis}`. A measured box's edge with no boundary evidence (MISSING_BOUNDARY_MAXIMUM_EXTENT, the
  visible face's edges and the unobserved back) ends at the opposite measured edge plus that axis's
  default dimension, never inside the measured span plus its pixel pad; facing
  LENGTH_WIDTH_FACE_TOWARD_ROBOT (default): the thickness is the height, the face axes take length and
  width in the order closest to their measured spans (CLOSEST_SPANS: any dimension may be the
  thickness); free-ray, shadow, seam and colour bounds replace it only when tighter; own returns
  still grow it. This supersedes, under this switch, "the true carton must
  stay inside the envelope" (November 19) and the maximum extent for missing edges (November 23): a
  carton larger than the default may exceed its envelope. Rejected detections, unresolved neighbour
  extrusion and `max_carton_extent_m` checks are unchanged.
- "与支撑体的碰撞，只记录，不否决" (scope chosen: "只限被抓的箱子"): `payload_support_contact {mode:
  PAYLOAD_SUPPORT_CONTACT_RECORD_ONLY, basis}`. In every loaded stage the carried carton vs every support
  body (confirmed stack supports, observed supports, unresolved rest-overlap pieces, the target's own
  detach supports except a measured touching neighbour's adjacent-contact plane) is an allowed pair and
  its support-plane rule (0.4 mm) is left out of the request; each loaded sent path is checked again
  with the unchanged rules after PLAN_READY (`record_only_audits`, file `*-payload-support-contact.json`),
  never a decision. Robot, tool and cups keep every rule; unloaded stages are unchanged.
- Both are explicit switches, default off, PYTHON planning flow only. The worker binds every allowed
  pair, so `payload_support_contact` needs the native capability `payload_support_record_only_v1`
  (pairs from `single_carton_contact.payload_support_record_only.object_ids`, appended after the
  supports); without it the planner refuses at worker start. Until that native change, the field
  tree `20261207-9a7d815` runs `single_carton.field_obsR_20261207_default_size.json` (`_ui_sweep` +
  the default size only; offline replay of be8ad081: both cartons PLAN_READY alone). The active
  field configuration is unchanged. Physical acceptance NOT_RUN.

# December 6 software gap round 4 (current active override)

User decision 2026-12-06 with the task file `task_eco65_software_gap_round4_20261206.md`
(copy `docs/evidence/20261206_round4/`; its own text says "第三轮" and "D9", written
from 756bc8a; recorded here as D12 because the round 3 section below already uses
D9-D11 and the variant name 20261207). Everything of the round 3 and earlier
sections stays in force unless named here.

- D12 "1. 箱体恢复加建场景，从 3.4 s 压到目标的 0.5 s。2. 把候选循环整体搬进 C++ 进程，
  去掉每个请求约 2.4 ms 的往返。3. 让注定失败的目标尽早被否掉。0b 里这类目标每次白花中位
  4.5 s，5f 每条能省 1.0–2.3 s。":
  (1) carton recovery + scene ("segmentation result arrives -> scene ready", measured
  on the dated variant's real path first) towards a 0.5 s median with unchanged results:
  `boxes`/`rejected` JSON byte-identical, scene world objects byte-identical (geometry,
  category, id, order), 0a plans identical in deterministic mode; C++ ports follow
  `libm710_kernels` (ctypes, GIL released during the call, interface version, start-up
  self-test refusing start beyond tolerance); parts that cannot be reproduced bit for
  bit (`np.linalg.inv` and the like) stay Python.
  (2) the remaining Python on the candidate critical path goes to C++ slice by slice
  under `candidate_loop_implementation` (candidate generation incl. the GEOMETRIC probe
  grid, endpoint-screen orchestration, J1 direction rule, holding post-check; the lane
  thread's evidence serialisation off the critical path or without the GIL, same file
  names and contents), compared to rounding (D9), keeping the release-grid point
  parallelism and the per-segment audit overlap. The task's `cpu_placement` is round 3's
  `cpu_affinity` (P_LANES_E_AUDITS, unchanged semantics); in-process multithreading
  (task 3.5) only if the CPU placement data supports it, else report and keep off.
  (3) early rejection with unchanged results: class A (a cheaper check of the same rule
  and geometry decides the same rejection first, like 5f / LINE_FIRST) and class B
  (cancel work still running for an object already rejected) as explicit switches,
  default off; reordered checks may change a failure label only where listed case by
  case; class C (needs a criterion change, e.g. "the first profile pulls out too little,
  skip the whole profile") is only reported as options for the user, never implemented.
  The Python flow stays the reference; C++ slices follow the same order and labels.
- Machine change preparation (a new x86 field PC may come): process counts, thread
  counts and CPU sets are configuration, never i5-12500H (4P+8E) constants;
  `tools/machine_equivalence_check.sh` runs every start-up self-test, the native checks
  and 5 0a records in deterministic mode against saved references and names the library
  or kernel that differs. Every timing table states CPU model, P/E core counts,
  threads, kernel version and preemption mode.
- New dated variant `single_carton.field_obsR_software_gap_20261208.json` (the task's
  20261207 is round 3's merged variant) carries only switches that passed equivalence
  and gain beyond the 0.17 s pairing noise.
- Recorded 2026-12-06 "直接做整条车道": already in the round 3 section below.

Unchanged: speed 0.10 rad/s and acceleration 0.20 rad/s^2, every threshold, geometry
rule and audit semantics (no criterion change is authorised in this round: an item that
would need one stops and is written up with options); every new mechanism is an explicit
switch, default off; Python flows stay the reference; the active field configuration is
not changed; native changes only into new development prefixes (dev19 on), never
`install/moveit`; `m710_clearance_test` optimized/reference and
`check_eco65_single_carton_native.py` before each native commit; every C++ part copying
numpy/scipy/glibc rounding is in the start-up self-test of its process. No robot
self-filter cache (D5 5.6), no model-input change, no detection-model change. No device
is connected; physical acceptance stays NOT_RUN.

# December 6 software gap round 3 (current active override)

User decisions 2026-12-06 on the round-2 reviews (task file
`docs/evidence/20261206_round3/task_eco65_software_gap_round3_20261206.md`);
everything of the December 5 sections below stays in force unless named here.

- D9 "切片这项工作继续做，按'到舍入相同'": new native slices and the remaining
  candidate-lane work are compared to the Python reference to rounding, not bit for
  bit: selected target, candidate index, segment structure, release point and the
  failure labels of failed candidates identical; sent points |dq| <= 1e-12 rad;
  segment durations within 1e-9 s; audit verdicts identical. Carton geometry
  (box recovery): position and size within 1e-9 m, orientation within 1e-9 rad,
  accept/reject and reject reasons identical. `ECO65_VERIFY_*` modes compare with
  these tolerances and write a mismatch record beyond them or on any differing
  decision. Parts already bit-identical (tcp_fk, LIN retime, merged-segment turn
  loop) stay as they are; their start-up self-tests use the same tolerances (a
  last-bit difference is recorded, only a difference beyond tolerance refuses
  start-up).
- D10 "独立规划进程的优先级按 nice 5": `batch_preplan_process` uses nice 5 in the
  merged variant (was the implementer's value pending review).
- D11 "箱体恢复还是要做，但要提速，同意你说的提前判拒、搬进 C++ 和只在每批第一箱做一次":
  carton recovery runs once per batch head (a test pins it), a provable early
  reject `box_recovery_early_reject` (default off; recovered boxes byte-identical,
  rejected detection indices and reason labels identical, consumers' fields
  identical, shorter evidence marked EARLY_REJECT with its basis), and
  `box_recovery_implementation: PYTHON | NATIVE_LIBRARY` (default PYTHON, compared
  under `ECO65_VERIFY_BOX_RECOVERY=1` with the carton tolerances above).
- Recorded 2026-12-06 (was only in code comments and evidence): "直接做整条车道"
  - the candidate lane goes to C++ slice by slice (round 2 section 4.3 step 1).
- Recorded 2026-12-05 (already below): "改成独立进程规划" - batch preplans in a
  separate planning process; kept by the merge of feat/eco65-plan-process-20261205.
- Until the merged variant passes the round-3 tasks 3.1 and 3.2, field batch runs use
  the separate-process variant, not the mainline variant (its preplans still run in
  the UI process and may stop the arm again as in eb2f57f6).
- User decision 2026-12-07 "换 _ui_sweep" (on the round 3 results,
  `docs/evidence/20261206_round3/README.md`): field batch runs now use the merged variant with
  the 3.2 switches and the recheck sweep, `single_carton.field_obsR_software_gap_20261207_ui_sweep.json`
  (passed 3.1 and 3.2; in-batch gap 2.98 -> 0.65 s), in field tree
  `/home/jd/eco65-field/20261207-c3051ff` with `install/moveit-dev19` (same source and prefix as
  round 4 queue F's fake-IO run of this variant: 6 cartons, 0 stale, cycle tick max 26.9 ms).
  This replaces the separate-process variant of the item above. Thresholds and criteria unchanged.

Unchanged: speed 0.10 rad/s and acceleration 0.20 rad/s^2, every threshold,
geometry rule and audit semantics; every new mechanism is an explicit switch,
default off; the active field configuration is not changed (new dated variants);
native changes only into new development prefixes (dev19 on), never
`install/moveit`; `m710_clearance_test` optimized/reference and
`check_eco65_single_carton_native.py` before each native commit. No device is
connected; physical acceptance stays NOT_RUN.

# December 5 batch preplans in a separate planning process (current active override)

User decision 2026-12-05 "改成独立进程规划", after field job eb2f57f6 (the UI-process
cycle check `cycle._tick` did not run for 0.39 s while the next carton was preplanned in
the same process; its unchanged 0.1 s live-robot freshness check stopped the approach;
sender and feedback were on time; docs/evidence/20261205_plan_process).

- `batch_preplan_process: {mode: SEPARATE_PROCESS, nice, basis}` (absent = in-process,
  unchanged; PYTHON planning flow only): one resident planning process, started with
  `python -m` from the UI's own source tree, builds its own SinglePlanner (same
  configuration file, equal config digest required) with its own worker pool and runs the
  unchanged `plan_cycle_isolated` (deadline passed through). It imports no device, motion
  or valve code.
- The UI process re-issues every permit itself at promotion (same session as at dispatch,
  the unchanged register() evidence rule, permit list equal to the segments) and refuses
  the plan unless its recomputed binding equals every package's binding, no newer task
  started and the planner is open. A planning-process failure is reported
  (`PLAN_PROCESS_*`), never replaced by in-process planning. A full garbage collection runs
  at promotion (the previous cycle COMPLETE).
- `nice 5` in the field variant: user decision 2026-12-06 D10 "独立规划进程的优先级按 nice 5".

All thresholds, checks, clearances, pressure gates, stop semantics and motion limits are
unchanged. Physical acceptance stays NOT_RUN.

# December 5 software gap round 2 (current active override)

User decisions 2026-12-05 on the review of the 4 s software-gap task (task file
`eco65_software_gap_round2_20261205.md`); everything of the December 3 section
below stays in force unless named here.

- D1 "合成一段时清空门的位置，按你的意见来": with DETACH_TRANSFER_ONE_SEGMENT the
  receiver gate sits after the grip pressure confirmation and before the
  detach_transfer segment is committed (the arm waits at rest at the contact
  pose with the holding monitor on); approach and contact never wait. Already
  implemented that way on 2026-12-03 (Cycle._advance, GATED_MOVEMENTS); tests
  `test_software_gap_20261203.py::test_closed_gate_waits_at_rest_holding_then_opens`
  and `test_software_gap_round2_20261205.py::test_d1_gate_after_grip_confirmation`.
- D2 "用 CONTINUOUS_STANDING（常驻观测）": the new dated field variant observes
  with `observation_mode=CONTINUOUS_STANDING`.
- D3 "面朝方向，就是面朝 −X（不需正对）": `target_order.facing_base_xy=[-1, 0]`
  (facing base -X, left = base -Y). Middle/left/right sort only by the
  projection on base Y; a stack whose detected direction deviates from -X is
  neither rejected nor re-oriented, the deviation angle is only recorded in
  the job record.
- D4 "5.4 按你的意见来": unchanged - equal distance takes the left one first;
  both sides from the middle outwards; the space behind a taken carton is an
  obstacle.
- D5 "5.5–5.9 按你的意见来": 5.5 fast tier off for batch head and in-batch in the
  variant, in-batch preplans run the full chain with the plan validity as
  their deadline; 5.6 no joint-identical self-filter cache, no relaxed
  criterion; 5.7 the outward detach's added rise (1 cm, unchanged amount)
  goes along the near-vertical carton edge like the vertical exit profile
  (bit-identical for an untilted carton) - the only criterion change of this
  round; 5.8 wall-clock IK budget: report first, a deterministic attempt-count
  mode for tests only; 5.9 carton reconstruction + scene speed-up is in scope.
- D6 "其余我没提到的，都按你的 review 20261205 的意见来": the batch recheck counts
  "taken space" only inside a taken carton's nominal measured box shrunk by
  10 mm and outside every remaining carton's envelope (else unchanged); a plan
  re-made after expiry is rechecked on the same frame before promotion; a
  preplan whose previous drop envelope is unknown waits clearing_time_s or
  ends the batch (DROP_ENVELOPE_UNKNOWN); record-only audits never hold the
  planning pool; native kernel libraries are loaded and version-checked at
  worker start; 5c and the job cache stay off.
- D7 "要做到批首 3.8 s，还得靠把整段候选检查搬进 C++，这也要开始做":
  `candidate_loop_implementation: PYTHON | NATIVE_IN_PROCESS` (default
  PYTHON, Python kept as the reference; equivalence per the round-2 task
  section 4.1, compared under the deterministic IK mode).
- D8 (2026-12-05 evening, on the step 1 critical-path report
  `docs/evidence/20261205_round2/4_1_step1/README.md`) "一是三处直接做C++，二是
  箱体恢复并行，开关要打开": (1) the three independent serial pieces of the
  candidate lane - the release region point's transfer line / loaded endpoint
  / empty return line checks, the 5f detach end precheck against the first
  region points, and the LIN retime's per-point forward kinematics - are done
  directly in C++ as the first step 1 slices (no Python-level concurrency
  first); decisions identical to the sequential Python reference (4.1),
  explicit switches, default off. (2) `box_recovery_processes: 4` is on in the
  dated variant `single_carton.field_obsR_software_gap_20261206.json` (25 field
  frames byte-identical to serial, 2026-12-05); the active field configuration
  is not changed.

Unchanged: speed 0.10 rad/s and acceleration 0.20 rad/s^2, every threshold,
geometry rule and audit semantics except D5 5.7; every new mechanism is an
explicit switch, default off; the active field configuration is not changed;
native changes go only into new development prefixes (`install/moveit-dev15`
on), never `install/moveit`. Physical acceptance stays NOT_RUN.

# December 3 batch pick from one observation, software gap per carton (current active override)

User decisions 2026-12-03 with the task "ECO65 批量抓放——一次观测规划多箱、按视角表
换视角，软件时间压到每箱 4 s 以内（不含真机运动）" (task file
`eco65_software_gap_4s_prompt.md`, section 7). Scope is software time only:
robot motion, vacuum pressure judgements and arrival dwells keep every
threshold. The camera is on link_1: observation needs the arm at rest at the
observation pose.

Earlier items of this task:
- L "清空等待挪到'下一轮转运段开始前'": in USER_CONFIRMED_SELF_CLEARING the
  next carton's transfer is not committed before t_release(k) +
  clearing_time_s (release pressure confirmation, monotonic); observation,
  planning and the approach/contact/detach segments no longer wait. Those
  three segments are planned and audited with the previous carton's drop
  envelope as an obstacle. Supersedes, for this mode only, November 16
  section 6 "until the policy is satisfied the next cycle does not start".
  OPERATOR_CONFIRM_EACH is unchanged. A camera that can see the drop region
  is never masked by the implementer: stop and report.
- M (as proposed): the record-only audits (`mast_record`,
  `target_cup_record`) run after PLAN_READY, asynchronously, into a separate
  evidence file keyed by the package digest; they never enter a registered
  package. The plan evidence record is still written before PLAN_READY.
- N (as proposed): `fast_planning` FAST_THEN_FULL, 2.0 s per target, direct
  Pilz and the existing ordered screening only, no OMPL; a timeout is
  "not searched to completion" (never infeasible) and moves to the next
  target; a frame with no fast plan runs the existing full chain
  (FULL_CHAIN_FALLBACK). In-batch planning uses the fast tier only.
- P (as proposed): pure-function caches inside one job (release-region IK and
  end-state static checks, `derive_tool_down_release`, release -> observation
  return Pilz plans and their static-object audit), reused only for
  byte-identical inputs, verified bit for bit under
  `ECO65_VERIFY_JOB_CACHE=1`. Relaxes, within this scope, the literal
  November 16 section 6 "no path carried across rounds".
- Q (as proposed): FreezeGate may prove rest with joint samples received
  after the release pressure confirmation (including the return's arrival
  dwell); thresholds unchanged, the frame is still received after the
  release confirmation.
- R "检测推理部署位置还是放在GPU上": detection/segmentation stay on the remote
  GPU server; only transfer and scheduling change. Model input (resolution,
  crop, JPEG 95) is never changed to meet a number.

Batch pick (user's flow 2026-12-03: "在初始位置用相机拍摄，然后尽量把当前看到的箱子都规划
出来。当规划出的箱子都放完后，再去看当前层的其他箱子，但其他箱子可能看不全，得转动J1把箱子看全"):
- B1 "箱与箱之间要做本地深度复核"; B2 "后面的箱子边执行边规划"; B3 "帧在整批内有效，
  上限 300 s"; B4 "换视角用离线验证过的观测位表，我稍后提供"; B5 "每箱的计划在上一箱执行时
  才算，计划仍按 120 s 有效"; B6 "不做多视角融合"; B7 "看第一批时，就应该能知道下一批要
  朝哪里看，每一层的抓放顺序都是先中间，再左侧，最后右侧"; B8 left/right "以面向箱堆时的
  左右手为准".
- Rules changed by B1-B8: November 16 section 6 "a new frozen frame after each
  release, planned from it" becomes: inside a batch the batch-head frame is
  reused, gated by the local depth recheck; section 6 "no observation or plan
  across rounds" and "no N+1 lookahead planning" are lifted inside a batch;
  `continuous_job.target_order` TOP_LAYER_FIRST_CENTRE_OUT becomes
  TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT (old mode still selectable); observation
  poses after the job start come from the user's view table instead of the
  operator (until the table arrives, the job has one view: the operator's
  manual start, view switching off).
- User decision 2026-12-04 "可以，按建议裁" (0f: 14 of 25 second cartons
  rejected by the taken carton's resting support body, 1.64 m wide on that
  carton's own plane): in the batch predicted scene a support body bound to a
  taken carton is clipped along its own lateral axis to that carton's
  envelope footprint (envelope with its pad) and kept; depth, height, measured
  beside/interface pieces and every other object are unchanged. Batch mode
  only; the single-frame scene is unchanged.
- User decision 2026-12-05 "可以，按共用下层箱裁" (0f after that clip: 7/25
  second cartons still rejected by a 7 mm strip of the clipped body carrying
  the taken carton's support plane): inside a batch a taken carton stays an
  other upper of its lower for the November 26 shared-lower rule
  (`stack_support.shared_lower_world`, unchanged): its body is kept only on
  its side of the next target's adjacent contact plane facing it (else the
  target envelope's lateral side) and is that target's adjacent contact there
  (payload only, detach only, 0.4 mm). Batch mode only.
- User decision 2026-12-05 "这两条都做" (5c and 5e step 3):
  `multi_target_planning` SPECULATIVE_NEXT_TARGETS (implementer's design: the
  first target on the task pool, unchanged; the next k-1 on their own reset
  pools, used only in order after every earlier target failed; a target that
  issued OMPL requests may differ from the serial search, recorded); 5e step
  3 proceeds kernel by kernel into C++ (`native_kernels`, one switch per
  kernel, shared with the in-process loop), decisions compared with the
  Python reference on saved records before a switch is turned on in a
  variant.
- Every new mechanism is an explicit switch, compared on saved records before
  it is turned on in a dated `outputs/workbench/` variant; batch off is
  bit-identical to before. Still ask: drop region visible to the camera;
  detection speed needing a model-input change; planning load delaying the
  sender; left/right mapping disagreeing with the view table; a view failing
  offline validation; any threshold, criterion or geometry not named here.

All thresholds, checks, clearances, pressure gates, stop semantics and motion
limits are unchanged. Physical acceptance stays NOT_RUN.

# December 2 detach and loaded transfer as one segment (current active override)

User decision 2026-12-02 "合成一段", after two field cycles of 2dceba8 ("持箱转运
还是分了两段"; the arm stopped 1.5-2 s between the straight detach and the
transfer, docs/evidence/20261202_detach_transfer_one_segment).

- `cycle_structure.loaded_motion=DETACH_TRANSFER_ONE_SEGMENT` with
  `loaded_motion_basis` (OBSERVATION_RELEASE_SEPARATE only; field
  configuration, absent = SEPARATE_SEGMENTS): one loaded segment
  `detach_transfer` (movement DETACH_TRANSFER_LOADED). The detach stays the
  planned straight LIN until a turn 2 / 1 / 0.5 cm before its end (never
  before the carton's largest extent; implementer's values pending user
  review), then a tangent joint-space turn into the direct joint line to the
  screened region point, one time-optimal parametrisation (joint limits x0.95,
  the LIN's Cartesian limits on the straight part, acceleration fraction
  lowered until the sent interpolation stays inside the limits). The turn is
  screened under the transfer rules; none passing joins the two at rest
  inside the segment. The sent path is audited in two parts: up to the turn
  under the detach context, from the turn under the transfer context (failure
  there: next region point; before it: next detach profile). The profile's own
  detach LIN is still audited (not executed) and still decides the profile.
- The turn rounds only the junction of the straight pull and the direct line
  (no via point; the proposal the user accepted with "合成一段" said "不停车，
  平滑转进直连释放点的路线"); the December 2 `via_blend` off default is unchanged.

All thresholds, checks, clearances and motion limits are unchanged. Physical
acceptance stays NOT_RUN.

# December 2 observation start separate from a release region, direct segments (current active override)

User decisions 2026-12-02, after the diagnosis that every direct approach and
direct loaded return swept side panel layout_part_072 because the release was
the observation start (docs/evidence/20261202_direct_segments_root_cause):
"圆角过渡治标不治本，不可取"; "接近段和携箱返回段搞成两段式也不可取"; "要做到脱垛后直接到释放点";
then (1) "观测位和释放位分开 ... 让J1绕逆时针再转一点，也就是现在的'回观测位'",
(2) "释放点沿皮带前移", (3) "同意脱垛直线多拉出 6–10 cm", (4) "关掉圆角过渡",
(5) "释放位置可以不固定，在当前区域内就行".

- `cycle_structure.mode=OBSERVATION_RELEASE_SEPARATE` (field configuration,
  not a code default): approach from the observation start S, contact, detach,
  loaded transfer as one direct PTP to R, release, empty return to S
  (`withdraw: NONE` with its basis, user decision "去掉退离6cm": five segments;
  the released carton is modelled dropped straight down onto the highest scene
  surface below it, a field premise; absent `withdraw` keeps the 6 cm LIN).
  `return_to: OBSERVATION_START_KEEP_J1` (user "启动时的姿态以及J1的角度，都是我手动的，
  无法做到那么精准，算法要有适应性才行", "不止是J1,J2–J6我也搞不到那么准"): every round
  ends at the configured observation_start J2-J6 with that round's own J1; a
  rough manual start matters for the first approach only, which passes through
  that pose when its direct line is blocked (OBSERVATION_START_VIA). R is the release_pose tool-down pose (j1 FROM_RELEASE_POINT); with
  `release_pose.position_region` the first grid point (configured point
  first, then by distance) whose loaded endpoint, direct transfer line,
  layout clearance and empty-return line pass is used per candidate; an audit
  rejection moves to the next point. No via, no OMPL for the transfer. J1
  direction checks are optional (absent = none). This supersedes, for this
  mode, the December 1 "release J1 same as start".
- Code defaults: `via_blend` off unless configured; `approach_via_point`
  DISABLED; `detach_outward_clearance_m` 0.06 then 0.10 (two straight
  profiles). The four-segment loaded-return chain is unchanged.
- Payload layout clearance uses batched source-URDF FK (same values).
- Implementer's values pending field check: region x -0.16..-0.04, y
  -0.32..-0.28, 2 cm grid; observation start [92.4, 60, -110, 30, 90, -87.3]
  deg; the drop from 0.20 m onto the inclined belt grows about 6 cm.

All thresholds, checks, clearances and motion limits are unchanged. Physical
acceptance stays NOT_RUN.

# December 1 single entry, measured-contact seal record-only, release height (current active override)

User decision 2026-12-01 "按建议改": the continuous window is the one entry: "▶ 开始作业"
with a box count 1-20 (1 = one single-carton cycle) starts motion (the manual
"▶ 执行单箱" button was restored next to it on the user's later request "单箱执行的按钮
还是要恢复", same execute conditions), and "查看完整轨迹预览" is optional there (supersedes the
November 29 "stays the execute precondition" for that window only; the separate
single-carton entry keeps it). Field configuration only: `actual_contact_seal`
RECORD_ONLY (the measured contact FK seal check is recorded, the pressure gate and
`grip_failure_policy` RECORD_RELEASE_AND_CONTINUE_EMPTY follow), release_pose
start_height_m 0.20 m. The gripper pressure gate cannot prove a held carton when
every passive check valve closes (field bf0ab8b6). Physical acceptance stays NOT_RUN.

# November 29 plan playback and live synchronisation in the 3D simulation view (current active override)

User request of 2026-11-29: "仿真环境已经建好，我想实现，一是规划出的路径可以在仿真环境中查看，
二是真机运行时，仿真也同步运行".

- `single_carton/scene_motion.py` drives the existing 3D view (`scene_gpu.py`,
  Tk fallback `scene_view.py`): PLAYBACK replays the complete plan's exact sent
  points on the display robot (target carton on the tool from the contact end
  to the release, planned TCP traces, play/pause/slider/speed bar; the measured
  pose stays visible as a see-through robot); LIVE shows the measured joints
  (the running cycle's own feedback, no added device call), the carton on the
  tool while the cycle holds it, the measured TCP trail and the send progress.
  A playback ends by itself when a cycle or reset starts executing or the plan
  changes. `tools/view_plan_in_sim.py` replays a saved record offline.
- Implementer's display choices pending user review: vacuum and release dwells
  are fixed 1 s display pauses; the carried carton is drawn by the plan's
  attachment transform (not a measured carton pose) and stays at its release
  pose afterwards; no physics is simulated; refresh 10 Hz while executing.
- Display only: nothing here enters a scene, a plan, a check, an execute
  blocker, a device or a valve. "查看完整轨迹预览" stays the execute
  precondition; it also starts the 3D playback when the view is shown.

All thresholds, checks, gates, clearances and motion limits are unchanged.
Physical acceptance stays NOT_RUN.

# November 28 operator assistant: Qwen VLM brain with local ASR/TTS (in force where not superseded)

User request of 2026-11-28: "给当前工程加个QWEN的VLM作为大脑，一是要看懂周围的环境，
主要是判断是否可以开始抓放以及箱堆是否存在坍塌风险，二是可以和操作员实时沟通，要有ASR+VLM+TTS",
with the decisions: VLM on the remote GPU server; its verdict "只做提示"; ASR/TTS
"现场 PC 本地 CPU"; voice "问答 + 语音停止".

- `unloading_sim.workbench.brain` (panels in the continuous entry's "观测与检测"
  tab only, user request 2026-11-30; `configs/brain/eco65_brain.json`, docs
  `docs/eco65_brain.md`):
  Qwen3.5-9B (user choice 2026-11-28 "用Qwen3.5-9B", thinking off) on the GPU server through SSH (code and every model
  file SHA-256 verified, no listening port, host details only in the ignored
  `outputs/workbench/remote_vlm.local.json`, no password stored) assesses the
  live colour frame (can_start, collapse_risk, people, hazards) and answers the
  operator; sherpa-onnx SenseVoice/silero VAD/MeloTTS on the field PC CPU
  through `arecord`/`aplay` (no system package change).
- Authority ADVISORY_ONLY_NO_GATE: the verdict never enters an execute
  blocker, a job round condition, a plan or a check; an unparseable reply is
  INVALID_OUTPUT, never "safe". Voice can never start a job or move the robot.
- A transcript containing a stop word triggers the same software stop as the
  stop button (ContinuousJob.stop / TaskManager.stop), never releases a held
  load and does not replace the hardware emergency stop. The assistant's own
  speech never contains a stop word.
- Tests and `--ui-smoke` (auto_start False) never connect the VLM or open
  the microphone.

All thresholds, checks, gates, clearances and motion limits are unchanged.
Physical acceptance stays NOT_RUN.

# November 26 continuous multi-carton job entry and measured touching neighbours (current active override)

User decisions of 2026-11-26, with the request "当前的流程要改造成多箱连续抓放，
上位机界面也要适应" (field frame 296b0e51: two cartons side by side on a larger
one): (1) receiver clearing "落箱默认会被自动清空" -> USER_CONFIRMED_SELF_CLEARING;
(2) continuous plan validity "30 s" (frozen exposure receipt to motion start),
superseding the section 6 default of 5 s for this entry; (3) target order
"先高后低，同一层里先中间后两边"; (4) "按此扩展，现在实现": the November 24
adjacent contact plane rule also covers a touching neighbour that is itself a
measured box.

- `unloading_sim.workbench.continuous` (`eco65-workbench-continuous`)
  implements November 16 section 6 on the unchanged single-carton
  TaskManager: one click starts one job; each round observes a new frozen
  frame after the release and the clearing wait, plans with the recorded
  target order (`continuous_job.target_order=TOP_LAYER_FIRST_CENTRE_OUT`,
  layer tolerance 0.05 m, implementer's value; a measured box with another
  detected carton resting on it is not searched), and executes through
  `TaskManager.execute` after the execute-button device blockers (manual
  preview excepted). `continuous_job.receiver_clearing.clearing_time_s` is the
  implementer's 3 s pending the user's figure. The start-joint check must be
  ENABLED. Job records live under `<record_root>/jobs/<job_id>/`.
  `dry_run_no_vacuum` ends the job after one round (nothing is carried).
- Measured touching neighbour: while target A is searched, a measured carton B
  reaching one of A's contact planes is clipped to the neighbour side of that
  plane (B's own nearest returns) and becomes an `adjacent_contact` object
  bound to A (payload only, detach only, 0.4 mm guard; robot and tool keep the
  full clearance). A's envelope is unchanged. Each target gets its own
  registered scene when this applies; the other way round for B.

All thresholds, clearances, motion limits and pressure gates are unchanged.
Physical acceptance stays NOT_RUN.

# November 25 optimisation switches default ON in code; camera lowered (current active override)

User decisions of 2026-11-25: (1) the mast is rebuilt as the final collision
model (pitch mount -90 deg, bar +90 deg about J1, pole at the bar end) except
that the camera sits lower along link_1 -Z; the field extrinsics file
`configs/workbench/reference/active_extrinsics.json` stays unchanged ("就用现在的
标定文件"), and its heading/pitch difference to the model camera is ignored for
now ("先忽略"); (2) the single face-centre contact replaces the 32-candidate
search; (3) the observation start is the pose where the camera faces the stack
(J1 about 80-90 deg per the calibration), not a box position's start; the box-3
approach configuration is the good one; (4) "所有的优化在代码里都把开关打开，而不是
做到现场配置里".

- `single_carton/optimization_defaults.py` fills, at `config.load`, every
  planning, candidate-search, flexible-cup collision-criterion and vision switch
  added since 2026-11-16 that a configuration does not set. An explicit value in
  a file (including `mode: DISABLED` or `false`) still wins; a default never
  contradicts an explicit prerequisite; `planning_module=NATIVE` keeps the
  previous defaults. This supersedes, for these switches only, "default
  unchanged" and "an equivalence report ... before it may become a default"
  in the November 16/22 sections. Debug/dry-run premises, check disablements,
  gates, execution lock, cycle structure and site parameters are not defaults.
- `configs/workcells/eco65_camera_drop_v2.yaml` (supersedes v1): the camera
  and its pitch mount ("现场相机下移时，俯仰座是跟着一起下来") 0.21274 m down
  (model optical-centre height 0.50372 m to the calibrated 0.29098 m); pole,
  bar, clamp and seat unchanged. Collision model only.
- `target_cup_approach_contact` (code default ON; "吸盘是柔性的，所以只记录，
  不拒绝"): in the approach stage only, every connected cup lip and cup body
  may touch the target envelope (native capability
  `target_cup_approach_contact_v1`); connectors, plates, tool and robot keep
  every rule. Before registration the approach sent path is checked again
  without this permission and the first shortfall per chunk is recorded in
  the plan evidence; the record never changes a decision.
- The user authorised rebuilding the production `install/moveit` from the
  current source (backup `install/moveit-prod-backup-20261125`).
- `posture_preference.wrist_down_priority=SECONDARY` (code default; "降为次要"):
  IK branches are ordered by the arm score (upper arm, forearm, joint travel);
  the J4->J5 toward -Z term only orders branches whose arm scores lie within
  `wrist_down_secondary_band` (0.05, implementer's value) of their group's best.
- `posture_preference.arm_facing=FRONT_FIRST` (code default; "加上朝向偏好"):
  IK branches whose wrist centre lies more than 90 deg from the arm front (the
  horizontal direction from the J1 axis to the source joint_2 origin, link_1
  -X for ECO65), i.e. reaching over the arm's back, are ordered after every
  front-facing branch; nothing is removed and no state is rejected.

All checks, thresholds, clearances and motion limits are unchanged. Physical
acceptance stays NOT_RUN.

# November 22 start/release separated cycle and planning-latency options (current active override)

User decision of 2026-11-22: a round starts at the frozen q_start S, plans the
grasp (approach, contact/vacuum, detach), carries the carton CLOCKWISE to the
release pose R, releases it there and returns COUNTERCLOCKWISE from R to S for
the next round; the planning flow references
`feat/v0.6-eco65-moveit2-native-single-carton` (directed-J1 cycle policy V2,
Pilz-first stage chain) and the realtime plan (steps 0-14, reviews R1-R16);
target < 2 s.

- `cycle_structure={mode: START_RELEASE_SEPARATE, release_j1_offset_deg,
  transfer_j1: CLOCKWISE, return_j1: COUNTERCLOCKWISE, basis}`; absent keeps
  the four-segment cycle. R = S with the J1 offset (-180 deg, 2026-11-21 (4)),
  inside the official bounds. Segments: approach, contact, detach, transfer
  (loaded, to R), withdraw (empty LIN along the gripped face normal by the
  candidate's own precontact standoff), return_empty (to S). For this mode
  only, this supersedes the November 21 "the release pose is the observation
  pose and the frozen q_start ... the next box is planned directly from there"
  and the exclusion of J1 direction constraints, for transfer and return_empty.
- J1 direction is a raw-joint sign check (CLOCKWISE = J1 non-increasing) on the
  goal and on every probe and sent state, cumulative reverse <= 1e-6 rad; not a
  MoveIt constraint and no collision rule is relaxed. The withdraw is exempt
  and records its J1 change.
- The released carton keeps its full envelope at its release pose for withdraw
  and return_empty; the withdraw keeps the unchanged native contact-stage rules
  (target, face and measured box rigidly moved), return_empty has no contact
  permission. Its vacated stack volume is not an obstacle after the transfer
  (VACATED_BY_TRANSFER, implementer's modelling choice pending user review).
  Where the carton goes after release is not modelled; receiver
  qualification stays deferred.
- Cycle: TRANSFER_LOADED, RELEASE at q_release (pressure gate unchanged),
  WITHDRAW_EMPTY, RETURN_EMPTY, COMPLETE only back at q_start. Stop/fault never
  releases a held load.
- Implementer's reading pending user confirmation: observation stays at S; S
  keeps the capture J1, so the unrotated camera and active extrinsics apply
  (the November 21 rotated-camera variant serves observation at R). The active
  field file is unchanged; the new settings are in
  `outputs/workbench/single_carton.start_release_cycle.json`.
- Optional latency mechanisms, default unchanged, PYTHON flow only (NATIVE
  fails closed): `parallel_screening` (candidates screened concurrently with
  per-candidate IK seeds, so the outcome is independent of thread timing but
  can differ from sequential seed sharing), `lane_clients` 1-3 (independent
  chains of one candidate on fixed workers), `concurrent_audits` (all pending
  segment audits at once on disjoint worker subsets) and
  `sent_path_probe=GEOMETRIC` (probe states per knot interval from the local
  analytic speed bound, unchanged 1 mm pair-displacement rule, November 16
  3b; the send grid is unchanged).

No threshold, clearance, collision geometry, planner search density,
Pilz/OMPL budget, motion limit or pressure gate changes. Development stays
offline; physical acceptance stays NOT_RUN.

User decision of 2026-11-22 (later): request receipt and dispatch, robot model,
scene management, FK/IK, motion planning, collision and clearance checks,
pick-place process rules, trajectory preparation and validation, task
management and diagnostics may move to C++ where needed. This supersedes the
November 16 section 1 "move only measured hot paths" for these modules; UI,
configuration, device connection, network restore, model inference and
reports stay Python. Each migration still keeps an explicit switch (default
unchanged), an equivalence report on saved records before it may become a
default, and fails closed. Mechanisms added under it (PYTHON flow, optional):
- `solution_path_check=CLEARANCE_PREDICATE`: the worker checks the planner's
  returned waypoints with the request's clearance predicate only, instead of
  MoveIt's isPathValid (mesh intersection + the same predicate). For ECO65
  every clearance pair has a positive required gap on convex solids that
  contain the meshes, with the same ACM and touch-link exemptions, so the
  predicate implies the intersection test; the start-state exception and
  the failure statuses are those of the pipeline.
- `sent_path_audit=ADAPTIVE_CONTACT`: contact and support segments skip only
  pair distances proven from the last exact sample by the unchanged lever
  bound; every state-dependent single-carton rule (lip penetration and
  normal guards, seal coverage, payload-support penetration, workspace) is
  evaluated exactly at every sample; same samples as SAMPLED.
- `native_ik_batch` (one `sc_ik_batch` request runs the identical `ik`
  request per seed), `compact_requests` (requests carry only the face and
  measured-box fields the native policy reads; probe paths are persisted once
  per segment as float64 .npy with SHA-256 and referenced by each chunk
  record), `binary_transport` (protocol-2 frames in the PYTHON flow).
- Native builds for development go to `build/moveit-dev` and
  `install/moveit-dev` (`M710_MOVEIT_INSTALL_PREFIX`), never over the live
  install while it runs.

# November 21 rotated camera, start/release pose, J6 gate removal and wrist-down preference (in force where not superseded)

User decisions of 2026-11-21: (1) the start pose is the original start with the
tool rotated 180 deg clockwise about J6 (J6 - 180 deg, seen from the J6 positive
end); (2) the wrist rotation limits are removed: `wrist_branch_limits.
max_j6_travel_deg=null` (J5 sign/zero band and J4 travel were removed on
2026-11-18); official joint bounds stay; (3) J4->J5 (link_4 -> link_5 origins)
toward base -Z is a soft posture preference, `posture_preference.
wrist_down_weight` with a basis, never a state gate; (4) cartons are released on
the base +Y side, at the start pose with J1 rotated 180 deg clockwise, and the
camera is rotated 180 deg clockwise about Z on its existing mount (mounting pitch
and mast base unchanged) so that it observes the stack from the release pose;
the next box is planned directly from there.

- This supersedes the November 19 "camera mounting stays unchanged" and "do not
  modify wrist_branch_limits or posture_preference" only for the items above.
- The cycle structure is unchanged: the release pose is the observation pose and
  the frozen q_start (J1 - 180 deg, J6 - 180 deg from the original start, set by
  the operator); approach, contact, detach, loaded return to q_start, release.
- The rotated camera uses nominal extrinsics derived from the calibrated ones
  (180 deg about the link_1 Z axis through the optical centre), status
  NOMINAL_USER_CAMERA_ROTATION_2026_11_21_REQUIRES_RECALIBRATION; the original
  calibration bytes/status are preserved. Field use requires recalibration after
  the physical rotation. The mast/camera collision model is not changed.
- The active field configuration keeps the previous wrist/posture settings and
  extrinsics until the camera is physically rotated; the new settings live in a
  separate field variant. `max_j6_travel_deg=null` and `wrist_down_weight` are
  implemented in the PYTHON planning flow only; NATIVE fails closed.
- User decision 2026-11-21 ("降到 5 s"): optional `native_ompl_budget_s` with
  `native_ompl_budget_basis` sets the budget of the OMPL fallback only (the Pilz
  direct request keeps `native_solver_budget_s`); both field configurations use
  5 s (no saved real-site OMPL search succeeded within 25 s). It is a search
  setting, still capped by the unified deadline; PYTHON flow only, NATIVE fails
  closed.

All other rules below stay in force; development is offline and physical
acceptance stays NOT_RUN.

# November 20 seam-band ownership, stereo shadow, RGB colour boundary, own carton returns and front-face bound (in force where not superseded)

User decisions of 2026-11-20, given on the November 19 pending items:
(1) in a confirmed stack the upper carton's visible face decides the seam band;
(2) the D435 no-return band left of a carton is the background screen and the
depth difference separates them; (3) the 7-14 px continuation rule against
silhouette depth fattening is confirmed; (4) the detection-box-edge rule
follows the implementer's reading and may change; (5) the remaining right/back
returns at rest are the carton's own points; (6) where the envelope growth
in front of the contact face or the 2.4 mm requirement is unreasonable, fix it;
(7) RGB colour easily separates the carton from its surroundings. User
decision 2026-11-21: the field detection thresholds are box 0.25 / text 0.25
(were 0.35 / 0.30; field frame 7fc259a5 returned one whole-stack box), with
`detector.threshold_basis` recorded; the shared example is unchanged.

- Stack support plane: the upper measured bottom's direct bound (lowest
  observed face sample minus one pixel footprint plus the 3 mm depth-noise
  allowance), or the seam line minus its uncertainty where the seam bounded
  that edge, whichever is lower. The lower visible top is occlusion-limited; it
  only checks consistency (conflict above, >15 mm spread). This supersedes
  "lowest of the upper measured bottom, the lower visible top and the seam
  line". Returns inside the upper envelope between that plane and the upper
  measured bottom + 4 mm, within 15 px of the upper mask, labelled upper, lower
  or unlabelled, are the upper's; below the plane, the lower's. Other
  instances are never claimed. This supersedes "other instance masks remain"
  only inside this band of a confirmed stack.
- `geometry.stereo_shadow_boundary_policy={mode,basis}`: DISABLED (default;
  shared example) or INVALID_BAND_BEFORE_FARTHER_RETURN_IS_BACKGROUND with a
  basis. Only image-left in-plane edges of the measured front face, after the
  direct boundary failed: face, at most 6 px coplanar fattening, a no-return
  band, then a return farther by the 12 mm direct step. Same strip/coverage
  rule and pad as the direct boundary; used only when tighter than free rays.
  Recorded USER_POLICY_INVALID_BAND_IS_BACKGROUND_BEYOND_DEPTH_STEP; the band
  never becomes free space.
- Detection-box edge: a seam segment touching the box is excluded only when
  no other detected instance covers >= 50 % of the 1-6 px band beyond it.
- Own carton returns: own-mask returns, plus unlabelled returns within 15 px of
  the mask, 4-connected without a 12 mm depth jump to the accepted face
  samples, are the carton. The envelope grows (never shrinks) to contain them
  plus the pad, except in front of the measured front face (recorded only);
  inside the envelope they are claimed by the target.
- Stack support representation: besides lower-instance returns, upper-
  instance and unlabelled returns inside the support body, at most 15 mm
  under the plane and within 15 px of the upper mask, are represented by the
  support (below the upper visible face is the lower). Deeper unlabelled
  objects and other instances keep their own colliders.
- `geometry.rgb_color_boundary_policy={mode,uncertainty_m,basis}` (user
  decision: RGB colour easily separates the carton from its surroundings):
  DISABLED (default; shared example) or CARTON_COLOUR_DIFFERS_FROM_SURROUNDINGS,
  uncertainty 0.005-0.02 m. Only an in-plane front-face edge still MISSING
  after direct, free-ray, stereo-shadow and seam rules; face chroma (Lab a*b*)
  inside, none of it 3-14 px outside (<= 10 %), no foreground in that band, no
  coplanar continuation 7-14 px out, not at the image border. Bound = mask
  boundary + 3 px footprint + uncertainty; recorded
  USER_POLICY_RGB_COLOUR_DIFFERS_FROM_SURROUNDINGS_NOT_DEPTH_BOUNDARY.
- Stack support pieces (replacing a global front extension of the support
  body): stack returns directly under the upper envelope, <= 15 mm under the
  plane and not inside the body, become 10 mm support pieces aligned with the
  plane, top exactly on it, same category/plane/basis as the body. Observed
  boxes whose points are all under the plane keep their pad below it.
  Near-target refinement covers every run within NEAR_TARGET_M (60 mm).
- Holding capacity: tipping about the convex hull of the sealing CAD rings
  (suction at cup centres, load at the COM, sent-state FK acceleration)
  replaces the point-cup least-norm peel model; safety factor 2 and friction
  0.5 unchanged. Optional `holding_capacity.cup_suction_force_n` with a basis
  (bounded by CAD area x |grip threshold|); the field file uses the user's
  42 N per cup (2026-11-20).
- User decision 2026-11-21 ("try IK branch 4"), superseding the November
  16 3h limit of three branches: up to four distinct approach IK branches are
  checked in the unchanged order (Python screen and C++ composite stop at
  the first clear branch, equivalence kept); when that branch's approach path
  fails, the next unchecked branch is endpoint-checked and planned (PYTHON
  planning path).
  link_3 vs tool part_026 stays a checked pair (no exemption); OMPL validation
  density is unchanged (already 5e-05). A Cartesian LIN segment that still
  exceeds joint limits after the x2 uniform slowdown is planned again
  natively at 0.5/0.25/0.1/0.05 velocity/acceleration scale and fully
  rechecked; motion limits are unchanged. Position-identical native knots
  closer than 1 ms (Pilz LIN end duplicate) are merged before the send grid;
  the sent path is still densely checked.
- The stack lower is chosen (and corroborated) only from interface returns
  under the upper measured footprint plus the 3 mm measured-extent pad, not
  the 60 mm near-target neighbourhood (a representation constant).
- Another instance's pixels within 6 px of the target mask (stereo
  fattening) or of the target's own face chroma (not for neutral faces),
  depth-connected to its measured surface and inside its envelope, are the
  target's own; at depth jumps they are removed as flying.
- User decision 2026-11-21: a silhouette depth ramp IN FRONT of the measured
  face is a stereo artifact and is removed only when all hold: within 14 px
  of the target mask boundary, more than the 4 mm face band in front of the
  front face, depth-continuous with the measured face, not another
  instance's pixel, and outside the mask not of the carton's face colour.
- Optional `contact_search.precontact_m` (0.02-0.15 m, default 0.03); the
  field file uses 0.06 (2026-11-21) so the joint-space approach ends farther
  from the target and the remaining distance is a LIN.
- Front face (+Z) bound: fitted plane + 3 mm depth-noise allowance, never
  inside an accepted face sample. The pixel-footprint pad and extreme-sample
  double count no longer apply to the face along its normal. The 2.4 mm pair
  clearance is kept: it protects the rigid cup core against the real face and
  lip compression; only the envelope's double count was unreasonable.

All other November 19 items and the unchanged list below stay in force; the
true carton stays inside the envelope; development is offline and physical
acceptance stays NOT_RUN.

# November 19 carton geometry robustness and coplanar seam policy (in force where not superseded)

User decisions of 2026-11-19 20:41, given with the geometry-robustness task:
(1) a coplanar seam may be trusted where the SAM mask boundary coincides with a
strong straight RGB edge, only under the explicit policy
`geometry.coplanar_seam_policy={mode,uncertainty_m,basis}`; (2) the camera
mounting stays unchanged: do not implement or propose relocation, and views
that cannot measure an edge keep an explicit failure class; (3) all other
robustness fixes follow the implementer's proposal (tilted support clip,
corner-proof direct boundaries, absolute second-plane evidence, connected side
thickness, free rays on every visible face, +/-3 px RGB-edge band, nested masks
and stack-box NMS, interval-envelope stack support). The user then directed
that this session, not other sessions, carries out the work.

Seam policy: mode DISABLED (default; shared example) or MASK_RGB_EDGE_COINCIDENT
with uncertainty_m 0.005-0.02 m (field values may only enlarge it) and a
non-empty basis. It applies only to the four in-plane edges of the measured
front face that remain MISSING after direct and free-ray evidence; never to
thickness; a confirmed stack support decides the bottom. The interval records
USER_POLICY_RGB_SEAM_NOT_DEPTH_BOUNDARY; the measured box is unchanged. It is a
field premise, not depth evidence. No collision exemption is added: an at-rest
overlap lying entirely in the seam band is reported as
COPLANAR_SEAM_CONTACT_NOT_PERMITTED and any seam contact rule is the user's
decision. A stack support plane is the lowest of the upper measured bottom, the
lower visible top and the seam line minus its uncertainty.

Unchanged: 2.4 mm pair clearance, 5 mm tool/robot reserve, 1 mm rest depth,
0.4 mm support penetration, 0.40 m maximum extent, 6 mm free margin, 2 px guard,
3 mm depth noise, 2 mm plane residual, 715 solids, 12 cups, CAD seals and 3 mm
edge band, pressure gates, motion limits, 5 ms period, stop and lock
semantics, camera extrinsics and status, unknown_policy and the named
pointcloud list. The true carton must stay inside the envelope; changes only
replace unevidenced enlargement by evidenced bounds, and every new threshold
records its calibration basis. Development is offline (no device, no motion
or valve command); physical acceptance stays NOT_RUN.

# November 19 user-confirmed upper-carton pointcloud artefacts (in force where not superseded)

The user selects ONLY the current failed upper-carton pointcloud object list,
not a 60 mm exclusion neighbourhood. Apply USER_CONFIRMED_NAMED_LIST to
unclaimed RGB-D returns inside the original listed base_link volumes, with no
added margin or automatic list expansion. Bind the manifest SHA-256 and source
observation/failure record. Record per-object counts and the ignored-mask hash.
Other instance masks, returns below the measured bottom/support noise window,
observed supports, fixed geometry, neighbour hidden volumes, workspace bounds,
robot/tool solids and the full attached payload remain. This supersedes
observed-point retention only within that finite source-bound scope. It is a
field premise, not sensor-proven free space. KEEP remains selectable. A higher
unresolved instance or an upper measured centre outside the reference measured
box prevents applying the exception to another box. The original 60 mm scene
refinement neighbourhood keeps its previous representation-only purpose.

# November 19 user-requested 5 mm tool-to-robot clearance (in force where not superseded)

The latest user explicitly changes the existing 40 mm tool/robot collision
reserve to 5 mm. Set `tool_robot_clearance.clearance_m=0.005` in the current
field configuration and shared single-carton example, with the user-request
basis. This supersedes only the 40 mm requirement and the prohibition on
changing that field below. Preserve all solids, pair exemptions, the other
2.4 mm pair rules, complete carton uncertainty volumes and device/stop checks.
This change does not certify a path or authorize startup motion. Re-plan and
audit with the new source-bound configuration; historical 40 mm evidence stays
historical. Physical acceptance still needs an operator-started complete cycle.

# November 19 registered site layout and conservative payload safety (in force where not superseded)

Work from latest HEAD on `feat/v0.6-eco65-ubuntu-real-integration` (not before
ecca7896); preserve all commits and LFS resources. Development, commit and push
are authorized. Import only the user's actual site layout STEP as static CAD
design geometry, never measured geometry, after frozen RGB-D registration
passes RMS <= 5 mm and p95 <= 10 mm. This overrides the no-layout/conveyor/stack
import rule only for that registered layout. Explicit, justified part exclusions
remove duplicate hardware and movable objects; never guess exclusions.

Build the full scene once, then update it from confirmed pick/release results
and new frozen observations, with conservative retention and required rebuilds.
This supersedes only scene carry-over in November 16 section 6; plans, IK seeds
and paths never carry over. Each native task still resets with a fixed seed and
a new versioned scene handle. The continuous-job entry is not implemented here.

The user confirms execution-unlock prerequisites are fulfilled. Do not modify
execution_lock, wrist_branch_limits, posture_preference or tool_robot_clearance.
Add start tolerance and a non-waivable hard cap, exposure-bound plan validity,
measured-box versus conservative-envelope separation, holding-capacity checks,
and unresolved-neighbor extrusion along camera rays by the configured maximum
carton extent. Detections entirely outside the workspace do not block tasks.

User-approved values: start tolerance 0.02 deg (measured stationary encoder
jitter <= 0.006 deg; absent tolerance defaults to 0.01 deg, absolute schema cap
0.05 deg), hard cap 0.5 deg, single-carton plan validity 120 s from frozen-frame
receipt, maximum carton extent 0.40 m, scene maximum age 300 s. Holding capacity
uses vacuum.hold_below_kpa, friction 0.5, safety factor 2.0, effective area factor
0.8; basis: engineering estimate pending field pull-off calibration. Record each
basis in configuration; field values may only tighten the authorized bounds.

Keep all 715 collision solids, 12 cups, 2.4 mm pair clearance and pair rules,
40 mm tool/robot reserve, seals/contact/lip/attachment rules, 0.10 rad/s and
0.20 rad/s^2, 5 ms CANFD and monitor thresholds, -60/-30/-10 kPa pressure gates,
two fresh heartbeats spanning >= 1 s, 3 s timeouts, stop semantics and explicit
PYTHON/NATIVE equivalence rules. No other threshold changes. Development uses
fake IO or inert mode only: imports, startup, connection and preview never move
hardware or write valves. Physical acceptance stays NOT_RUN. Commit each step
separately, run directed checks and write dated evidence. If actual STEP is
absent, finish the converter and synthetic STEP tests, then stop at step 5 and
record "waiting for real STEP"; do not substitute simulation layouts.

# November 18 user-requested posture retry (in force where not superseded)

The user requests removal of the J5 wrist-flip restriction, a 180-degree
rotation about J6 relative to the displayed grasp orientation, and upward
contact shifts with partially sealing passive cups, followed by an offline
retry and 3D display. Disable the J5 same-sign/zero-band rule explicitly with
the user basis. The subsequent explicit reply also removes J4's relative
travel gate (max_j4_travel_deg=null); retain J6's travel limit, official joint bounds, 40 mm
tool/robot reserve, all collision geometry, seal contours, pressure gates and
the existing execution lock. No physical motion is authorized by this retry.

For this request only, the prior candidate and closest-q_start ordering may
include bounded rotated/raised contacts and a soft source-URDF link-direction
cost (upper arm toward base +Z, forearm toward the base XY plane, plus raw
joint continuity). These are preferences, not fixed joint commands or new
state rejection thresholds. Recheck actual CAD seals after each transform;
unsealed cups retain geometry and common-valve passive semantics. Keep TCP,
calibration, attachment transforms, frozen observations and q_start unchanged.
Python and native composite ordering must agree. Archived retries remain
NOT_EXECUTABLE / physical NOT_RUN, even if all four path audits pass.

# November 16 real-time refactor and continuous multi-carton job (in force where not superseded)

Work from the actual latest HEAD on `feat/v0.6-eco65-ubuntu-real-integration`;
preserve prior commits and LFS assets. The user authorizes development, commit
and push. Every rule in the sections below stays in force unless a numbered
item here names what it supersedes. Development tests use fake IO or inert
smoke mode. Physical acceptance of everything in this section is NOT_RUN until
a real operator-started run produces the evidence.

## 1. Scope and latency target

Refactor three modules of the ECO65 real-site chain for latency: vision
(frozen-frame carton geometry and site scene), motion planning, and online
scheduling (task, cycle and execution orchestration). Move only measured hot
paths from Python to C++. UI, configuration, device connection, network
restore, model inference, reports, offline tools and tests remain Python.
FANUC, M710, Isaac and offline-simulation entries are frozen: no refactor, and
their retained regressions keep passing.

Target: `prepare_plan` entry to `PLAN_READY`, p95 <= 2.0 s on the saved field
records, with a success rate no lower than the measured baseline. Vision and
scheduling latency are measured and reported separately. A missed target is
reported per stage; it is never met by weakening or skipping a check.

## 2. Invariants

Unchanged by this refactor: the 2.4 mm required pair clearance and every pair
rule; all 715 robot/tool collision solids and all 12 cups; contact,
seal-coverage, lip-penetration and attachment rules; full uncertainty
envelopes; unknown-space, target-envelope-point and receiver policies with
their recorded bases; contact-candidate generation and priority order (the
accepted candidate is still the highest-priority one whose plan and final
audit both pass); joint limits 0.10 rad/s and 0.20 rad/s^2; the 5 ms CANFD
period and every reviewed monitor threshold; the pressure gate (-60 / -30 /
-10 kPa, two fresh heartbeats spanning >= 1 s, 3 s timeouts); all stop
semantics.

Each migrated function keeps its Python implementation until an equivalence
report on saved records shows identical decisions. Selection is an explicit
`PYTHON | NATIVE` configuration value per module, default PYTHON until that
report exists. A NATIVE failure is reported; it never falls back silently.

## 3. Permitted performance mechanisms

a. Collision proxies. Conservative proxies (spheres or capsules that contain
   the source solids, conservatively rounded distance fields built from the
   current scene, boxes for payload envelopes) may prove a state clear when
   their distance lower bound exceeds the required clearance. Any state they
   cannot prove clear is decided by the existing exact FCL check on the
   original solids. Pairs with permitted contact never use proxies. Proxy
   generation is source-bound and hashed into the model identity.
b. Final audit. This supersedes "preserve ... search density and final
   sent-path audit" (November 11) only as follows: the final audit may advance
   along the geometric path of the exact quintic sent trajectory with steps
   bounded by a proven distance lower bound, provided the clearance guaranteed
   between checked states is never lower than under the present 1 mm
   pair-displacement rule. The audit stays mandatory for every segment before
   registration. Uniform time scaling of an audited segment needs no new
   audit; any change of geometry does. Planner search density is unchanged.
c. Resident native workers may serve consecutive tasks. No world object,
   attachment, collision permission or random-generator state of an earlier
   task may affect a later one: scenes are versioned handles, and each task
   starts from a reset with a fixed seed.
d. One absolute monotonic deadline per planning request, passed to every
   native call. Expiry is reported as budget exhaustion, distinct from IPC
   failure and from physical infeasibility, with searched and unsearched
   candidate counts. Unsearched candidates are never reported as infeasible.
e. Composite native requests. This supersedes the form, not the purpose, of
   "Persist each request before dispatch and retain each Pilz/OMPL attempt
   separately": the composite request is persisted before dispatch; the worker
   appends every internal IK, Pilz, OMPL and validation attempt to its own
   journal while it runs, so a timeout or crash still leaves them. Replies and
   human-readable evidence may be written asynchronously. `PLAN_READY`
   requires the plan evidence record to be written; execution still refuses to
   start when the record writer has failed.
f. File binding may reuse a stored content hash while the file's device,
   inode, size, mtime_ns and ctime_ns are all unchanged; any difference forces
   a full rehash. Evidence states REUSED or REHASHED per file.
g. Binary IPC and shared memory for scenes and trajectories. Digests are
   computed over a canonical binary form, identically at issue and at claim.
h. IK may be analytic or batched multi-seed inside the worker. It stays
   deterministic, uses seeds of the current task only, and every solution is
   verified by native FK within the existing 2e-5 m and 2e-4 rad tolerances.
   The branch order (closest to q_start first, at most three checked) is kept.

## 4. Execution process

The timed sender, feedback receiver and motion supervisor may move to one C++
process. It uses the same vendor SDK binary (1.1.7), the same model, controller
generation and firmware checks, the same `rm_movej_canfd` high-follow call, the
same independent stop channel and owned UDP feedback. No kernel or system
package change: use real-time scheduling where the existing system grants it
and report the scheduling class actually obtained. The Python path stays
selectable until a fake-IO equivalence report exists.

## 5. Pre-execution checks and motion-time behaviour

Once planning meets the target, field configurations return `start_joint_check`
to ENABLED (0.01 degree) and `pre_execute_visual_recheck` to TARGET_ONLY.
DISABLED_BY_USER stays expressible with its recorded basis. A threshold change
is proposed with measured evidence and decided by the user, never applied by
the implementer.

Still excluded: motion-time replanning, replacing a running trajectory,
starting a segment at nonzero velocity, and using moving-camera frames to
judge a running path.

## 6. Continuous multi-carton job

A new explicit entry, `unloading_sim.workbench.continuous`
(`eco65-workbench-continuous`), may run consecutive carton cycles. For this
entry only, this supersedes "ONE operator-started ... carton cycle", "Only the
operator's single-carton execute button starts the physical cycle" and "no
multi-box scheduling". The single-carton, controlled-empty and read-only
entries keep their scopes. Startup, import, connect, preview and tests never
move hardware or write valve commands.

- One operator click starts one job. Each cycle inside it is the unchanged
  single-carton cycle (approach, contact, detach, loaded return to that
  cycle's frozen q_start, release) with its own task record. A job record
  links the task ids in order and stores each round's target order and skip
  reasons.
- A cycle starts automatically only when all of these hold: the previous
  cycle reached COMPLETE with release confirmed by the pressure gate; no load
  is held; no STOP_UNCONFIRMED; the session generation is unchanged; device
  data is valid; a new stationary frozen RGB-D was taken after that release;
  a complete plan exists with every final audit PASS; the start-joint check is
  ENABLED and passes; and motion starts no later than `plan_validity_s` after
  the frozen exposure (default 5 s; a field file may only tighten it).
  Otherwise the job re-observes and replans; it never reuses.
- No observation, plan, IK seed or path is carried from one cycle to the
  next. No N+1 lookahead planning.
- Target order is deterministic and recorded. A target whose planning fails
  is recorded with its reason and searched/unsearched counts, and the next
  target is tried within the same deadline. A planning failure is not a fault.
- The job ends, with no automatic resume or retry, on: operator stop; any
  cycle state other than COMPLETE; pressure loss; a device or session
  transition; a record write failure; a frozen q_start further than the
  arrival tolerance from the job's first q_start; no target detected
  (recorded as NO_TARGET_DETECTED, never as proof of an empty site); no
  complete plan for any detected target; receiver not cleared in time; the
  configured carton count reached. A new job needs a new operator click. A
  stopped job that may hold a load requires local handling exactly as today.
- Released cartons are objects this system placed. USER_CONFIRMED_CLEAR for
  unobserved space never covers them. The job configuration must name
  `receiver_clearing` with a recorded field basis:
  SENSOR_OBSERVED_CLEAR (the release envelope is measured free in the new
  frozen frame; available only with a measured receiver whose region is in
  view), USER_CONFIRMED_SELF_CLEARING (the user confirms each released carton
  leaves within `clearing_time_s`; recorded as field confirmation, not sensor
  evidence), or OPERATOR_CONFIRM_EACH. A missing policy or basis is a
  configuration error. Until the policy is satisfied the next cycle does not
  start, and where the release pose is a measured support the released
  carton's full envelope stays a collision object.
- One carton type per job: carton mass and controller payload stay the
  configured values and are checked as today.
- Only real complete evidence yields PHYSICAL_CYCLE_COMPLETE per cycle, and
  PHYSICAL_JOB_COMPLETE only when every cycle of the job has it.
- Still excluded: conveyor or lift commands, valve commands outside the
  reviewed set, visual servo, J1 direction and top-height constraints, and
  simulated objects in real scenes.

## 7. Tests and evidence

Run directed checks only. `m710_clearance_test optimized` and `reference`,
`tools/check_eco65_single_carton_native.py` and the directed pytest set of
`docs/eco65_real_site.md` must pass after every step. Each step writes its
report under `docs/evidence/` and appends a dated section to
`docs/eco65_real_site.md`, stating what was not run or not verified.

# November 12 real-site continuous single-carton entry (in force where not superseded above)

Work from the actual latest HEAD on `feat/v0.6-eco65-ubuntu-real-integration`;
preserve prior commits and LFS assets. The user authorizes development, commit
and push. The explicit single-carton UI automatically connects the configured
D435i, robot and vacuum transports asynchronously after the UI appears. Default
capture is 640x480@30fps, with no silent fallback or ambiguous camera selection.
Connection, capture and inference never authorize motion or valve commands.
Only the operator's single-carton execute button starts the physical cycle.
Before robot TCP connection, its background worker restores the explicitly
saved NetworkManager wired profile and checks the actual route. Reuse an active
profile without restarting it; do not create profiles, guess IPs, change the
default route, or interrupt an unrelated network. Failures stay in the device UI.

Continuous detection and same-frame SAM segmentation use one model owner and
bounded latest-frame scheduling. Independent result windows may be hidden
without affecting inference or execution. Task observations, q_capture and
q_start remain immutable; every session transition revokes old observations.
The default read-only and controlled-empty entries retain their separate scopes.

For real tasks, configurable carton priors (default 150x100x100 mm) may constrain
partially observed geometry. Do not reject image/occlusion boundaries alone or
present inferred thickness as measured. Keep credible observed contact patches,
finite pose/size ambiguity and the full conservative payload envelope separate.
All active seals must fit depth-supported CAD contours with edge margin; retain
passive common-valve semantics, every rigid solid and the measured pressure gates.

Use the separate base_link real-site scene: frozen RGB-D, measured fixed boxes,
and explicit blind-clearance evidence. The latest user explicitly confirms all
unobserved regions have been cleared and requests no collision checks for those
regions. Use USER_CONFIRMED_CLEAR with the source of that field confirmation;
omit unknown-only voxel colliders, record that this is not sensor-observed free
space, and retain observed obstacles, fixed boxes, neighbors, workspace bounds,
all robot/tool solids and the complete attached carton collision geometry.
Retain OCCUPIED as an explicit alternative, never silently infer clearance.
No simulated trailer/conveyors/lift/box stack/base placement enters real scenes.
The source snapshot supplies robot/tool/camera hardware geometry only. Honor the
user's explicit current AGENTS instruction deferring q_start receiving-region
qualification for this round: record RECEIVER_QUALIFICATION_DEFERRED_BY_USER,
never support certification. Keep the deferral explicit in configuration with
its user-instruction basis; do not invent receiver bounds or support IDs. Every
uncertainty envelope must pass the complete loaded return and release collision
checks before motion. Deferred qualification grants no environment contact
exemption; unknown-region clearance above is a separate user confirmation.
Retain the explicitly selected
measured-receiver policy for future use without silently falling back.

Keep pure 5 ms CANFD, feedback-based transitions and independent stop/pressure
supervision. Closing a result window is display-only. Fault/stop/close never
releases a held load. Development tests use fake IO or inert smoke mode; only a
real operator-started complete cycle can satisfy physical acceptance. Preserve
original calibration bytes/status and bind field confirmation separately.
See `docs/eco65_real_site.md` for current startup, configuration and acceptance.

# November 11 physical single-carton cycle (historical where superseded above)

The latest user removes the 150x100x100 mm restriction for real observed cartons:
select by a credible visible face and actual CAD seal coverage, with dimensions
measured automatically from visible face and side boundaries. The user confirmed
that a side face can be shown. Never fabricate hidden thickness from one plane;
keep full payload/neighbor collision, loaded return, mass and pressure checks.
Deduplicate synonymous detections of the same carton. This supersedes the fixed
carton requirement only in the real single-carton entry; historical offline scenes
and existing assets stay unchanged. No automatic motion or valve writes in tests.

The current user authorizes incremental development, commit and push on
`feat/v0.6-eco65-ubuntu-real-integration`, including `f13cda3daa850fac97337f730f6717d697c86c7f`.
The explicit `unloading_sim.workbench.single_carton` entry may execute ONE
operator-started native-planned carton cycle and the verified vacuum protocol.
This supersedes older empty-only/no-valve restrictions for this entry and the
shared adapters needed by it. Default observation and replay remain read-only;
retain RobotObserver's whitelist and the separate controlled-empty entry.
Startup, import, connect, preparation, preview and development tests never move
hardware or send suction/release commands. No legacy enable_hardware activation.

User-confirmed field premises: connected functional devices and verified frames;
camera on link_1, world=base, tool 1.5 kg, carton 2 kg, robot rating 5 kg. All
12 cups share one valve and have passive self-closing check valves (explicitly
confirmed this round). Never treat them as separately commanded cups: retain all
geometry, require complete seal contours on the observed target for anticipated
sealing cups, and verify actual gripper pressure before extraction. Preserve the
original calibration file bytes/status; bind the user's field confirmation
separately. No historical acceptance-report gate and no training-example fallback.

For confirmed passive self-closing cups, distinguish sealing IDs from permitted
target-lip contact IDs. Nonsealing terminal lips may meet this same target face
only under the existing 0.4 mm plane-penetration and 0.01 rad normal guards;
they do not count as seals. Bind exact source CAD lip IDs, retain rigid inserts
and all other collision pairs, and recheck sealed coverage/gap in the fixed
loaded attachment. Approach stages have no target contact permission.
Actual measured contact FK must also check every permitted lip for penetration
before establishing vacuum and throughout the pressure-confirmation dwell.

Physical single-carton planning uses the existing bounded RRTConnect adapter,
with the same monotonic deadline inside search extensions and clearance loops.
Keep solver-budget exhaustion distinct from IPC timeout and physical infeasibility.
Persist each request before dispatch and retain each Pilz/OMPL attempt separately.
Conservative transformed local AABBs may prune far collision pairs; preserve
original FCL solids, pair rules, margins, search density and final sent-path audit.
This deadline adapter does not enable J1 direction constraints or simulation modes.

The user explicitly deferred receiving-region qualification at q_start for this
round. Still validate the complete loaded return and release collision envelope;
record RECEIVER_QUALIFICATION_DEFERRED_BY_USER, never support certification.
Freeze q_start once; never substitute HOME or redefine it during execution.
The user approved at least two fresh pressure heartbeats spanning >=1 second,
with 3-second grip and release timeouts. Reference thresholds are -60 kPa grip,
-30 kPa holding-loss and -10 kPa release, using only the gripper channel. Keep
pressure freshness explicit; do not interpolate fake high-rate measurements.

Pure 5 ms CANFD transmission and the existing stop/feedback supervisor remain
mandatory. Stop/fault/close must never automatically release a held load, return
home, resume, retry a task or claim a stop without feedback. A release already
explicitly initiated at the returned start is recorded separately. A stopped
held-load task requires local handling. Only real complete evidence can yield
PHYSICAL_CYCLE_COMPLETE; all fake/native-only/development evidence is NOT_RUN
for physical acceptance. No conveyors, lift, multi-box scheduling, N+1 plans,
visual servo, J1 direction or top-height constraints. Keep all Git LFS assets.
See docs/eco65_single_carton.md for the implemented entry and record format.

# November 11 ECO65-B controlled empty execution (active override)

The explicit current user request authorizes development on
`feat/v0.6-eco65-ubuntu-real-integration` from the actual latest HEAD. This scope
supersedes the old branch-only/no-SDK/stage-one prohibition below **only for**
`unloading_sim.workbench.controlled` and its explicit entry. Default
`eco65-workbench` remains read-only: preserve RobotObserver's three-call
whitelist, DisabledExecution, replay source isolation and passive shutdown.
Legacy enable_hardware and imported configuration never enable motion.

User-confirmed premises: devices connected; coordinates/calibration checked;
camera on link_1; world=robot base; ECO65-B rated payload 5 kg; suction tool
mass 1.5 kg. Preserve historical calibration statuses as evidence; missing old
acceptance reports are not a development gate. CAD-derived COM/inertia are
explicit estimates, never measured evidence. Keep full geometry and inertials.

The November 11 explicit user request sets the controller payload to 3 kg for
empty tests. This is controller_payload_kg, distinct from the 1.5 kg physical
tool model; do not relabel 3 kg as a measured tool mass. The authorized one-time
configuration created/selected Empty3kg after Arm_Tip modification was rejected,
preserving its pose and COM. Ordinary startup/connect/import/preview still never
write tool configuration. Submit checks the explicit controller setting again.

Only an explicit operator click may submit one newly generated, source-bound,
collision-checked, time-scaled native MoveIt empty trajectory from fresh real
joints. No carton grasp, vacuum/valve/conveyor action, online scheduler or
unplanned catch-up movement. No simulation flexible-contact, ideal-attachment,
robot/mast or robot/tool exemptions. Retain only exact fixed mating/assembly
interfaces and adjacent official links. Do not restore J1 direction or top-grasp
height constraints; keep the 150 x 100 x 100 mm cartons and layout.

Use rm_movej_canfd pure high-follow passthrough with SI internally, owned
connection/UDP feedback, independent software-stop channel and one active task.
Late sends, stale feedback, alarms, persistent errors or SDK errors stop sending.
Never infer arrival/stop from a successful API return or preview time. Keep
STOP_UNCONFIRMED latched without reconnect/resume. Constructors, imports,
planning, development checks and fake tests never move physical equipment.
User performs real low-speed arrival/stop trials; until then record NOT_RUN.
See docs/eco65_controlled_execution.md for the executable entry and thresholds.

# Active ECO65 native migration (2026-10-13)
The current user request supersedes branch-specific FANUC instructions below.
Work only on feat/v0.6-eco65-moveit2-native-single-carton, rooted at 3a84888.
Use ECO65-B assets and scene definitions pinned at c07fb73; no source branch writes.
Preserve resident native MoveIt/MTC/Pilz/OMPL generation and FANUC regressions.
Preserve all 12 physical cups, stable IDs and verified CAD contours. Current small-carton
tasks use SIMULATED_INDEPENDENT_CUPS: a nonempty selected subset must fully seal on
one target face at actual FK; unselected cups retain all collision geometry. Hardware
independent_control_verified remains evidence, never inferred from simulation authorization.
No FANUC wrist/neighbor exemptions for ECO65. The 2026-10-19 user authorizes 150x100x100 mm
cartons, narrower conveyors and finite robot/stack layout changes; regenerate all identities.
Keep private assets and generated snapshots/USD/images/videos ignored.
Use one combined compact/warehouse scene and a newly generated cold single-carton plan.
No hardware or SDK; offline replay stays PLANNING_ONLY_NOT_EXECUTABLE / KINEMATIC_REPLAY.
Run directed checks only. Reuse existing isolated remote environments, no upgrades.

# Historical FANUC instructions (apply only to retained FANUC entries)

# Codex development instructions

## Goal
Build a production-oriented first-layer geometric simulator for trailer unloading by a six-axis industrial robot. Keep it deterministic, testable, and independent from any heavyweight simulator.

For the current FANUC M-710iD/70 branch, the immediate goal is to close one physically executed, layout-bound pick-and-place cycle using the complete official FANUC model at `FANUC-CORPORATION/fanuc_description@fb40c9803a826ba68c7c8e28ba904a25efa7fcd2`, the supplied Wantai tool geometry, fail-closed collision acceptance, and Isaac rigid-body dynamics.  The confirmed layout and its frozen scene snapshot remain the single source for CPU planning, collision geometry, replay, and evidence.  The official public link inertials, joint limits, velocities, and effort limits are accepted engineering simulation inputs for this work; machine certification remains a separate evidence field and must not gate simulation.  The old V3 104-task and 129-carton populations remain historical algorithm regressions and are not engineering acceptance denominators for this new layout.

The active user-approved simulation policy exempts the official J5_link/J6_link versus owned tool colliders, consistently in CPU planning and Isaac, plus the persistent flexible-cup/non-target-stack acceptance exception specified below.  During attached stack separation, target/stack contacts may use planner_relaxed_physics_checked: real carton collision, gravity, friction, progress and disturbance monitoring remain active in Isaac.  Free transit restores normal object-pair rules.  These explicit assumptions permit engineering execution and are not machine certification.  Resolve tool representation coverage from the existing CAD, rather than waiting for a user certificate.  Historical strict initial-clearance failures remain evidence of the previous policy, not blockers for the active one.

This round uses `ideal_independent_cups`: all 72 cups have stable independent IDs and commands, every commanded cup must have a geometrically valid full seal ring on the selected target, and at least one valid cup is required.  No minimum load-bearing cup count, vacuum-force, shear, peel, leakage, or break-envelope check may reject a grasp in this explicit mode.  This holding-capacity assumption never permits remote attachment, wrong-carton attachment, rigid-tool penetration, collision bypass, payload mass reduction, infinite joint effort, or pose teleportation.

The September 17 step-one update selects the explicit `proof_of_concept`
profile for the ordinary planning and continuation entries. It uses
`ideal_independent_cups`, bounded ideal reception after actual attachment and
constraint removal on the same carton in a checked receiving region, and ideal
outfeed via -Y transverse / -X longitudinal routing until the entire envelope
crosses X=-3.2 m. Record `RECEPTION_ASSUMED` separately from measured physical
reception; never synthesize top-contact observations. Other colliders and all
pre-handoff physics retain the existing rules. Explicit historical configurations
retain physical-reception/strict-physics semantics. This is not machine or
physical-downstream qualification.

Planning in this profile has no business wall-clock deadline. Finite solver
iterations and the existing finite candidate definitions remain, with fair seeded
retries and visible unsearched counts. Preserve input resource limits and all
physical failure monitors. Deliver a checked complete baseline and execution
bundle before optional optimization. This round runs one representative new-world
single-carton cycle only, retaining any failure; no full row or repeated physical
trials without further instruction.

The user-selected default recording profile is 640x360 at 5 fps, normal time.
Keep the existing live world and its recording profile until that run finishes.
Lower rendering cadence must not lower physics or receiver-monitor cadence.

September 20 persistent video preference: place runtime parameter panels at the
bottom left and keep only target, phase/simulation time, attachment/cup state,
and reception/outfeed counts. Clearly distinguish ideal reception from physical
reception. Omit verbose planner, collision-policy, belt and waiting diagnostics
from video panels; retain them in evidence. Apply this to all future recordings.
Historical burned-in overlays remain part of original evidence. The requested
16x 720P montage is a presentation derivative, not a new recording default.

## November 9 ECO65-B stage-one integration scope

The explicit current user request supersedes earlier source-branch and no-SDK restrictions for
`feat/v0.6-eco65-ubuntu-real-integration`, based on `269ab67f8932771b6f1ad1f43ed73beaf6f90602`.
Target Ubuntu 22.04 with existing Humble/MoveIt. Keep all physical execution unavailable:
no robot motion/stop, valve/threshold/conveyor commands or automatic connection, including
legacy enable_hardware configuration, alarms and shutdown. Keep observation adapters isolated
from the old GUI/executor. Preserve original calibration status, missing-session evidence,
70 mm probe versus 140 mm tool, explicit world/base transforms and original observation clocks.
Do not change grasp candidates, IK search or placement internals. The prototype cartons remain
150 x 100 x 100 mm with all placements on the transverse conveyor and retained trailer/layout;
do not restore forced 40-box counts, the 100 mm top-suction threshold or J1 direction constraints.
Never describe replay/fake-device acceptance as hardware validation. See docs/eco65_ubuntu_workbench.md.

## Architecture constraints
The November 10 explicit asset-publication request overrides the older local-only asset
ignore rules: publish the current project's local/GPU assets and available model weights
on `feat/v0.6-eco65-ubuntu-real-integration`, using Git LFS for large files and an exact
SHA-256 inventory. Preserve distinct versions and original bytes; do not rewrite Git
history. Keep credentials, runtime installations, incomplete downloads, transfer caches
and run logs excluded. Asset publication does not authorize hardware control, new
simulation runs, model-weight execution or changes to calibration validation status.

- September 15 persistent user update, overriding the earlier flexible-cup neighbor rules: this round and future rounds do not reject flexible-cup contacts with named non-target stack cartons (`compliant_cup_neighbor_contact_mode=ignore`), in CPU and Isaac contact acceptance. Retain physical collider ownership, target identity, full target seal-ring and target compression checks. This does not exempt rigid inserts, the rigid tool, robot, floor, walls, conveyors, or unknown objects. Physical response is retained; this acceptance assumption does not claim neighbor-contact qualification.
- Keep `geometry.py`, `robot.py`, `scene.py`, `ik.py`, `planner.py`, and `grasp.py` independently testable.
- Do not introduce Isaac Sim, ROS 2, or GPU dependencies into the core package.
- Add heavyweight backends behind adapters and optional dependencies.
- Preserve the world convention: +X into trailer, +Y left, +Z up.
- SI units only: metres, radians, seconds, kilograms.
- Never silently accept an invalid home configuration or colliding goal.
- Every new planner or robot backend must expose deterministic RNG seeding.
- September 17 POC collision step 2: the explicit POC pair policy uses total uninflated surface gaps of 5 mm for robot/tool, robot/environment, tool/environment and free payload/environment; robot self pairs retain intersection/contact checks with no extra engineering gap. Legacy explicit configs retain their prior margins. POC side walls use the finite frozen scene geometry. Preserve all checks and existing owned J5/J6, named flexible-cup neighbor, assembly and stage-scoped target/stack permissions. PhysX offsets, response, dynamics and control rates remain unchanged; proxy overlap and unknown evidence fail closed and must not be called proven original-CAD penetration.
- Verify tool solid sources, units, transforms and outward coverage automatically from existing CAD assets; preserve uncertain rigid parts conservatively and distinguish flexible cup lips from rigid inserts.  Compute readiness from these checks and the effective policy, never from permanent false flags.
- Apply wrist/tool exemptions by physical link and collider ownership, not broad path substrings or whole-body filtering that could hide environment contacts.
- Do not let payload qualification failures short-circuit geometric search, and do not modify FANUC load curves to manufacture a pass.
- Keep official-model simulation readiness independent from machine certification; record both without combining their booleans.
- Preserve all official per-link inertials including non-diagonal tensor terms, the independent J3 joint, `flange`/`fanuc_flange` transforms, and official finite velocity/effort limits.
- In `ideal_independent_cups`, retain three distinct 72-bit masks: geometrically eligible, commanded active, and actual contact.  Recompute actual contact from actual robot and carton poses before attachment.
- Preserve the original 104-task grid denominator and the 40/27/32/30-carton continuous scenes.
- Do not reinterpret those legacy denominators as acceptance evidence for `m710id70_unloading_layout_v1`.

## Preferred next milestones
1. Load and hash-verify the fixed official FANUC xacro, visual meshes, collision meshes, license, joint/frame semantics, and exact per-link inertials as one model; retain the supplied raw CAD only as historical assembly evidence.
2. Recompute the fixed mounting transform from the official base mesh so its front extent remains at world X=-1.1 m without changing the confirmed assembly envelope.
3. Unify the user-approved wrist/tool and stage-scoped depalletizing contact policy, verify actual tool coverage, and derive a legal initial state without moving the fixed assembly.
4. Execute one complete dynamic pick, then continue in the same physical world using highest-row-first, stable row-center expansion, height-dependent soft face preferences and adaptive placement on either conveyor.  Derive task counts, rows and occupancy from actual remaining states; do not parse carton IDs or hard-code five candidates.
5. Execute through the optional Isaac adapter with official inertials and finite limits, a 20 kg tool and the unchanged 42.5 kg carton. Attach only after actual contact. SUPPORTED_RELEASE requires actual support; SHORT_DROP_RELEASE requires a bounded qualified release region and available predicted landing region, followed by separately measured actual reception. Preserve the same body's velocity, mass, inertia and collision on release.
6. Optimize bounded offline approach, SE(3) extraction, release and departure with one-step next-carton lookahead in the existing same-world executor. Pregrasp, support lift, normal withdrawal and vertical residence are optional motions, never mandatory 100/300 mm stations. Keep base scans, lift/extension changes, general online control and ROS/vision out of scope.
7. Placement working normals point into the carton: TOP_DOWN=[0,0,-1], RIGHT_WALL_FACING=[0,-1,0], TRANSVERSE_SIDE=[1,0,0]. Preserve historical plans separately and invalidate stale motion semantics.
8. The October 1 integration request supersedes the source-branch restriction: integrate only the reviewed feasibility core `4ceb9487e8e650a82243fa10b2c4e91ff3ec48cd` and MoveIt backend `c7e4b486b3bf50fc607cf1c826c441fc688dbdfe` in `feat/v0.5-moveit2-native-single-carton`. Run planning, checks and Isaac execution on the authorized GPU server in the existing isolated environments. Never modify or push the source branches, merge unrelated branches, reset, or force-push. Native-cold forbids historical solution input and legacy motion generation. Every nonzero edge needs current-run native provenance; Isaac may run once only after every planning/export/execution gate passes. Preserve any failure and report its exact scope.
9. The September 17 proof-of-concept step stops after the directed CPU checks and one representative single-carton Isaac cycle. Retain failures. Do not default to another full row, fifth-carton search, or the historical populations. Use 640x360 at 5 fps and 1x physical time, preserving physics/control/contact-monitor rates. The previous physical world ended; new-world trials must be identified separately without cross-world completion counts.

The detailed contracts, failure taxonomy, metrics, and acceptance gates are in `docs/development_priorities_m710id70_v3_recovery.md`.

## Testing
- Add unit tests for every geometry primitive.
- Add regression fixtures for known reachable and unreachable grasps.
- Add focused regressions for allowed initial payload proximity, motion toward/away from a neighbor, and restoration of normal collision margins in free space.
- Keep strict final FK, joint-limit, official robot mesh collision, qualified rigid-tool clearance, and full-ring suction-coverage checks on every task-set IK candidate.
- Keep the default demo under five seconds on a laptop CPU.
- Run focused regressions for this round's changed policy, row ordering, support-region placement and physical execution.  Do not default to the old 104/129 populations or all historical backends.
- Add literal numeric tests for every confirmed layout dimension; do not prove a constructor with formulas copied from that same constructor.
- Verify snapshot and replay fingerprints, all 40 carton identities, legal assembly contacts, illegal penetration, and deterministic initial-state evidence.
- During focused Isaac development rounds, do not make full `pytest`, the 104/129 task populations, a 40-carton clear, repeated qualification audits, or performance sweeps delivery prerequisites.  Run only changed-module import/numeric checks and the requested physical cycle unless a concrete failure needs a direct regression; all runtime collision, joint-limit, attachment, release, and state-feedback gates remain mandatory.
