"""Code defaults of the optimisation switches (user decision 2026-11-25).

User: "所有的优化在代码里都把开关打开，而不是做到现场配置里". Every planning,
candidate-search, collision-criterion and vision switch that was added default
off since 2026-11-16 now defaults ON in the PYTHON planning flow. ``apply``
fills only keys a configuration does not set: an explicit value in a file,
including an explicit ``mode: DISABLED``, still wins. ``planning_module=NATIVE``
keeps the previous defaults, because these switches are PYTHON-flow only and
NATIVE fails closed on them.

Not optimisations, so not defaulted here (they stay explicit per configuration):
debug_near_target_obstacles, dry_run_no_vacuum, holding_capacity.check_mode,
start_joint_check, pre_execute_visual_recheck, execution_lock, cycle_structure,
confirmed_stack_support, wrist_branch_limits, tool_robot_clearance,
planning_deadline_s, detector thresholds and site parameters such as
geometry.max_carton_extent_m or holding_capacity.cup_suction_force_n.

audit_chunking=WORK_QUEUE was measured as no gain on 2026-11-23; the 2026-11-25
prewarmed A/B on 38ab81b1 (single contact) gave 2.41/2.41 s against SUBSETS
2.43/2.51/2.65 s, so it is on like the rest.
"""
from copy import deepcopy

BASIS = 'CODE_DEFAULT_USER_DECISION_2026_11_25: "所有的优化在代码里都把开关打开，而不是做到现场配置里"'

# Scheduling / identical-decision speed mechanisms (2026-11-16 .. 11-23).
PLANNING = {
    'resident_workers': True, 'scene_handles': True, 'async_evidence': True,
    'path_endpoint_reuse': True, 'binding_hash_cache': True,
    'native_check_workers': 12, 'parallel_candidate_lanes': 4,
    'collision_check_mode': 'TWO_LEVEL', 'sent_path_audit': 'ADAPTIVE_CONTACT',
    'parallel_screening': True, 'lane_clients': 3, 'concurrent_audits': True,
    'sent_path_probe': 'GEOMETRIC', 'solution_path_check': 'CLEARANCE_PREDICATE',
    'native_ik_batch': True, 'compact_requests': True, 'binary_transport': True,
    'early_scene_upload': True, 'process_geometry_ref': True, 'native_lin_ladder': True,
    'structured_plan_digest': True, 'binary_plan_record': True, 'prepare_processes': 4,
    'early_holding_postcheck': True, 'adaptive_constraints': 'PER_BODY',
    'workspace_pair_cache': True, 'python_switch_interval_s': 0.0005,
    'defer_pilz_solution_check': True, 'deadline_ompl_fallback': 'NOT_STARTED_WHEN_SHORT',
    'digest_memo': True, 'analytic_send_slowdown': True,
    'adaptive_rule_transforms': 'LINK_TRANSFORMS_ONLY', 'audit_chunking': 'WORK_QUEUE',
    'lin_time_parametrization': {'mode': 'PATH_TOPP', 'joint_limit_fraction': 0.95,
                                 'basis': BASIS+' (user decision D 2026-11-23)'},
    # Same functions and thresholds, mask-independent part computed beside
    # detection/SAM (switch of 2026-11-25; defaulted 2026-11-26 with the
    # request "构建当前帧同构仿真环境那里要提速").
    'scene_build': 'SPLIT_PARALLEL',
    'native_ompl_budget_s': 5.0,
    'native_ompl_budget_basis': BASIS+' (user decision 2026-11-21 "降到 5 s")',
    # 2026-11-30 latency fixes (user "其余按你的意见来改"; same functions, same
    # decisions, same records): field a0339bbf/fa6a4af8/c409f612 perception
    # 10.8-14 s and planning 13.6-19.6 s against 3-4 s / 5-6 s on 2026-11-26.
    # The rejected detections' diagnostic contact candidates (0.9-2.5 s per
    # large face) run in resident child processes beside the scene build;
    # loaded-return via options are screened concurrently and the first in
    # the unchanged order is taken. (Starting the record-only mast / target-cup
    # audits early was measured as no gain on a0339bbf - the workers are CPU
    # bound - and is not kept.)
    'rejected_contact_check_processes': 4,
    'ordered_parallel_via_screen': True,
}

# Candidate search (user decisions 2026-11-25).
CANDIDATES = {
    'candidate_family_order': {'mode': 'INTERLEAVE_LIFT_SIBLINGS', 'basis': BASIS},
    'ik_winding_twins': {'mode': 'AFTER_DISTINCT_CONFIGURATIONS', 'basis': BASIS},
    'screen_approach_path': {'mode': 'APPROACH_JOINT_LINE', 'basis': BASIS},
    'cross_cycle_inheritance': {'mode': 'IK_SEEDS_AND_FAMILY_FIRST', 'basis': BASIS, 'max_entries': 3,
                                'family_tolerance_rad': 0.5, 'max_q_start_deviation_deg': 1.0,
                                'store': 'cross-cycle-inheritance.json'},
    'pilz_sent_path_ompl_fallback': True,
    'pilz_sent_path_ompl_fallback_basis': BASIS+' ("加 OMPL 回退")',
    'contact_failure_next_branch': {'mode': 'NEXT_IK_BRANCH', 'basis': BASIS+' ("加上换分支")'},
    'front_branch_first': {'mode': 'PLAN_BLOCKED_FRONT_BRANCH_FIRST', 'basis': BASIS+' (2026-11-26 "先规划朝前分支")'},
    # User decision 2026-12-02: "接近段和携箱返回段搞成两段式也不可取，要着力解决这两段里的直连失败问题"
    # (was J1_AND_WRIST_FIRST, 2026-11-26 "加入流程"): no two-leg approach; a blocked
    # direct approach moves on to the next IK branch / the OMPL fallback as before.
    'approach_via_point': {'mode': 'DISABLED',
                           'basis': 'CODE_DEFAULT_USER_DECISION_2026_12_02: "接近段和携箱返回段搞成两段式也不可取"; the direct '
                                    'approach failures are removed at their cause (observation start separate from the release, '
                                    'docs/evidence/20261202_direct_segments_root_cause)'},
    'target_cup_approach_contact': {'mode': 'CUPS_MAY_TOUCH_TARGET_DURING_APPROACH_RECORD_ONLY',
                                    'basis': BASIS+' ("吸盘是柔性的，所以只记录，不拒绝")'},
    'mast_contact': {'mode': 'ROBOT_MAST_CONTACT_RECORD_ONLY',
                     'basis': BASIS+' ("所有与视觉桅杆的碰撞都只记录，不否决"; depth bound declined: "全部只记录，不设上限")'},
    'passive_cup_neighbour': {'mode': 'PREFER_PASSIVE_CUPS_OFF_NEIGHBOURS', 'basis': BASIS,
                              'toward_tool_m': 0.02, 'into_face_m': 0.005},
    # Implementer's fix 2026-11-28 (user review of the face-unloading paths: L11_C2 wrist
    # flip, L11_C3 carried carton spun a full turn): IK solutions use the J6 winding
    # nearest the reference before ranking.
    'ik_winding': {'mode': 'NEAREST_TO_REFERENCE',
                   'basis': 'CODE_DEFAULT_IMPLEMENTER_2026_11_28: whole-turn J6 windings of an IK solution are moved to the '
                            'one nearest the reference inside the official limits (same pose and configuration)'},
    # loaded_return_retry (implementer's extension 2026-11-28 of "加 OMPL 回退" and
    # approach_via_point "加入流程"), order changed by the user decision 2026-12-01
    # "按建议改" on the field records of 11-30 / 12-01 (27 loaded returns): the
    # direct Pilz return failed 25 of 25 times (1.49-1.50 mm to the carton below
    # against 1.5 mm), the mirrored vias solved all 13 returns of 12-01, and the
    # above-release, lane-centre and lift options never solved one (d4e03cad: 132
    # lift options, 41 s, none passed). Mirrored vias (then the point above the
    # release) first, then the direct Pilz return, then OMPL with the same goal;
    # lane-centre and lift off.
    'loaded_return_retry': {'mode': 'VIA_THEN_DIRECT_THEN_OMPL',
                            'basis': 'CODE_DEFAULT_USER_DECISION_2026_12_01: "按建议改" - loaded return: mirrored approach via '
                                     'points first (screened joint lines, Pilz chain, full sent-path audit), then the direct Pilz '
                                     'return, then OMPL with the same goal and budget; field 11-30/12-01: direct 0/25, mirrored 13/13'},
    'loaded_return_centre_via': {'mode': 'DISABLED',
                                 'basis': 'CODE_DEFAULT_USER_DECISION_2026_12_01: "按建议改" - the lane-centre option (2026-11-29) never '
                                          'found a lane in a field record'},
    # Kept ON (2026-12-01 evening): with release_pose.j1=SAME_AS_START (another
    # 2026-12-01 decision, "释放时 J1 与起点相同") the offline replays of 16729295,
    # 351f1175 and 8e3bee4a found no mirrored via; each was solved only by the
    # above-release option (10 cm above, arm back 60 deg). It runs right after
    # the mirrored vias, before the direct return.
    'loaded_return_above_release': {'mode': 'ABOVE_RELEASE_THEN_DOWN',
                                    'basis': 'CODE_DEFAULT_USER_DECISION_2026_11_30: "加上方落箱并重放"; order 2026-12-01 "按建议改": '
                                             'after the mirrored vias and before the direct return; kept because with the release at '
                                             'the start J1 (2026-12-01) three of six offline field replays were solved only by it'},
    # User decision 2026-11-30 ("只记录不拒绝"): at the measured contact pose the
    # permitted-lip penetration is recorded only; seal checks and pressure decide.
    'actual_contact_lip_penetration': {'mode': 'RECORD_ONLY',
                                       'basis': 'CODE_DEFAULT_USER_DECISION_2026_11_30: "只记录不拒绝" - field c409f612 stopped at '
                                                'the measured contact pose because an edge lip was 0.48 mm past the face plane '
                                                '(0.4 mm guard) after a 0.3 mm / 0.1 deg static arrival offset; the measured '
                                                'lip penetration is recorded, the sealing-cup coverage/gap/normal and the '
                                                'pressure gate still decide; planning keeps the 0.4 mm guard'},
    # User decision 2026-11-28 ("按A、B、C三条建议执行"): the no-flip branch is tried
    # first; when its detach chain fails the next branch is planned (L10_C4).
    'detach_failure_next_branch': {'mode': 'NEXT_IK_BRANCH',
                                   'basis': 'CODE_DEFAULT_USER_DECISION_2026_11_28: "只要有不翻腕又通过门限的解就先用它"; when every '
                                            'detach profile of that branch fails (straight detach LIN or its loaded return) the '
                                            'next endpoint-clear branch is planned, as after approach and contact failures'},
    # Implementer's choice 2026-11-28 pending user review: the tool-down release
    # IK branch nearest the target's grasp branch (no wrist flip on the loaded return).
    'release_branch': {'mode': 'NEAREST_GRASP_BRANCH',
                       'basis': 'CODE_DEFAULT_IMPLEMENTER_2026_11_28_PENDING_USER_REVIEW: with the standing array the posture-first '
                                'release branch flipped the wrist (J5 -90 / J6 +91 against the grasp J5 +79 / J6 -90) and every '
                                'layer-12 loaded return folded the tool into link_3; same release pose, least raw joint travel'},
    # User decision 2026-12-02 "同意脱垛直线多拉出 6–10 cm": two straight profiles,
    # 6 cm first, then 10 cm (planner.detach_outward_clearances).
    'detach_outward_clearance_m': [0.06, 0.10],
    'detach_outward_clearance_basis': 'CODE_DEFAULT_USER_DECISION_2026_12_02: "同意脱垛直线多拉出 6–10 cm" - straight pull = largest '
                                      'extent + 6 cm, then + 10 cm when that chain fails (offline 2026-12-02: with 1 cm the carton '
                                      'tail stayed over the lower carton; with the release region 6 cm first planned every valid '
                                      'field record and each cycle 1-4 s shorter than 10 cm first)',
    # User decision 2026-11-28: "正吸的脱离方案只能是走直线".
    'detach_profile_policy': {'mode': 'FRONT_FACE_STRAIGHT_OUTWARD_ONLY', 'max_normal_from_horizontal_deg': 45.0,
                              'basis': 'CODE_DEFAULT_USER_DECISION_2026_11_28: "正吸的脱离方案只能是走直线" (front-face grips: '
                                       'only the OUTWARD straight LIN along the face normal; top-face grips unchanged)'},
}

# User decision 2026-11-28 (face-unloading review): "吸具没有对吸盘进行分区，而吸具横着
# 的面积会大于单个箱子的正面 ... 要么一次吸两箱，要么把吸具竖起来吸一箱（即吸具的长边平行
# 于z轴）" - one carton, so the array stands up (two 2 kg cartons + 1.5 kg tool would
# exceed the 5 kg rating); "在吸某一箱时 ... 会尝试很多个吸取点，我觉得这样很耗时" and
# "吸取点太靠右，可以适当往左挪一点" - one sideways placement toward the robot instead
# of the 2026-11-26 cup-grid shifts. Supersedes the 2026-11-25 "吸盘长边平行于Y轴"
# and the 2026-11-26 CUP_GRID default; both stay selectable in a configuration.
BASIS_1128 = 'CODE_DEFAULT_USER_DECISION_2026_11_28'
SINGLE_CONTACT = {
    'mode': 'FACE_CENTER_LONG_SIDE_ALONG_BASE_Z', 'long_side_toward': '+Z', 'max_normal_from_x_deg': 45.0,
    'basis': BASIS_1128+': "把吸具竖起来吸一箱（即吸具的长边平行于z轴）" (the array is wider than one carton front and the '
                        'common valve has no zones: "要么一次吸两箱"); one contact, no lift or search variants (2026-11-25 '
                        '"吸盘就只要一种选项", "不用再搜32个点了")',
    # User decision 2026-12-01 supersedes the 2026-11-25 lower-two-rows default
    # (still selectable as LOWER_TWO_ROWS_ON_FACE in a configuration).
    'vertical_placement': 'MOST_CUPS_ON_FACE',
    'vertical_placement_basis': 'CODE_DEFAULT_USER_DECISION_2026_12_01: "把摆放规则从\'只用下两排\'改成\'让尽量多的吸盘完整'
                                '落在箱面上\'" (carton 177 x 134 x 113 mm on its 177 x 134 face): the window of cup rows centred on '
                                'the face that seals the most cups, the higher array among equals (was 2026-11-25 "用下两排吸盘来吸，'
                                '最上面一排吸盘空着")',
    'in_face_shift': 'LATERAL_TOWARD_ROBOT_MAX',
    'in_face_shift_basis': BASIS_1128+': "在吸某一箱时 ... 会尝试很多个吸取点，我觉得这样很耗时"; "吸取点太靠右，可以适当往左挪一点" '
                                      '(one sideways placement: most anticipated seals, then the TCP nearest the J1 axis, checked '
                                      'every 1 mm; the cup-column grid alone left C5 22.5 mm over and link_3 hit the side panel)',
}
CONTACT_SEARCH = {'reference_face_roll_deg': 90, 'j6_rotation_deg': 180, 'lift_offsets_m': [0.0],
                  'max_candidates': 1, 'precontact_m': 0.06, 'basis': BASIS, 'single_contact': SINGLE_CONTACT}

POSTURE = {'wrist_down_weight': 2.0, 'tolerance_deg': {'upper_up': 20.0, 'forearm_horizontal': 20.0, 'wrist_down': 20.0},
           # User decision 2026-11-25 ("降为次要"): the J4->J5 term only orders
           # branches whose arm scores are within the band (implementer's 0.05).
           'wrist_down_priority': 'SECONDARY', 'wrist_down_secondary_band': 0.05,
           # User decision 2026-11-25 ("加上朝向偏好"): reach-over branches last;
           # 2026-11-26 ("取消掉朝后分支"): reach-over branches are not tried.
           'arm_facing': 'FRONT_ONLY',
           # User decision 2026-11-25 ("不好的逆解为什么要尝试"; "偏竖直 >45° 不尝试").
           'upper_arm_max_from_vertical_deg': 45.0,
           # User decision 2026-11-28 ("按A、B、C三条建议执行": "只要有不翻腕又通过门限的解就
           # 先用它"), superseding 2026-11-25 item 6 "取消'不翻腕优先'" for the order only.
           'wrist_flip': 'NO_FLIP_FIRST'}

# Collision criteria for the flexible cups (user decisions 2026-11-24/25).
NEIGHBOR_LIP_CONTACT = {
    'mode': 'CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS', 'basis': BASIS+' (2026-11-24 flexible lips may touch neighbours)',
    'observed_support_basis': BASIS+' ("允许唇边碰下方箱")',
    'cup_body_basis': BASIS+' ("吸盘从唇边到最后到吸具的连接器，都是柔性对，刚性芯是不对的")',
}

# Vision policies (user decisions 2026-11-19 .. 11-24); site parameters stay in the configuration.
GEOMETRY = {
    'coplanar_seam_policy': {'mode': 'MASK_RGB_EDGE_COINCIDENT', 'uncertainty_m': 0.005, 'basis': BASIS},
    'stereo_shadow_boundary_policy': {'mode': 'INVALID_BAND_BEFORE_FARTHER_RETURN_IS_BACKGROUND', 'basis': BASIS},
    'rgb_color_boundary_policy': {'mode': 'CARTON_COLOUR_DIFFERS_FROM_SURROUNDINGS', 'uncertainty_m': 0.005, 'basis': BASIS},
    'single_face_depth_policy': {'mode': 'BOUND_BY_MAX_CARTON_EXTENT', 'basis': BASIS,
                                 'thin_second_plane': 'AS_SINGLE_FACE',
                                 'thin_second_plane_basis': BASIS+' ("改成按单面处理", field 1b7de01d)'},
    'coplanar_continuation_policy': {'mode': 'EXTEND_ENVELOPE_TO_NEXT_BOUNDARY', 'basis': BASIS},
    'non_interpenetration_policy': {'mode': 'OTHER_INSTANCE_SURFACES_CUT_ENVELOPE', 'basis': BASIS},
    'resting_contact_policy': {'mode': 'GENERAL_RESTING_CONTACT', 'basis': BASIS,
                               'lower_top_beside': 'SUPPORT_SURFACE', 'lower_top_beside_basis': BASIS},
    'own_mask_claim_policy': {'mode': 'OWN_MASK_FIRST_BRIDGE_NO_RETURN', 'basis': BASIS},
    'adjacent_contact_policy': {'mode': 'LATERAL_CONTACT_PLANES', 'max_gap_m': 0.01, 'basis': BASIS},
    'edge_mixed_pixel_policy': {'mode': 'REMOVE_INTERPOLATED_SILHOUETTE_RETURNS', 'basis': BASIS},
    # User decision 2026-11-26 ("只要...能看到完整的一个面...都让该箱能进入运动规划流程";
    # overlap option "重叠部分都忽略"): see rest_overlap.py.
    'unresolved_rest_overlap_policy': {'mode': 'IGNORE_OVERLAP_PAYLOAD_DETACH',
                                       'basis': 'CODE_DEFAULT_USER_DECISION_2026_11_26: "重叠部分都忽略" (unresolved volumes at '
                                                'the target rest pose: overlap ignored, rest bound as payload-only detach contacts)'},
}


def apply(c):
    """Fill the absent optimisation keys of a loaded configuration in place.

    Returns the list of dotted keys that came from these code defaults; the
    list is also stored as ``c['code_defaults']`` for the evidence records.
    """
    applied = []
    if c.get('planning_module', 'PYTHON') == 'NATIVE':
        c['code_defaults'] = dict(basis=BASIS, applied=[], skipped='PLANNING_MODULE_NATIVE_KEEPS_PREVIOUS_DEFAULTS')
        return applied

    def put(target, key, value, prefix=''):
        if key not in target:
            target[key] = deepcopy(value); applied.append(prefix+key)

    # A default never contradicts an explicit setting it depends on.
    requires = {
        'early_scene_upload': lambda: c.get('scene_handles'),
        'digest_memo': lambda: c.get('structured_plan_digest'),
        'adaptive_constraints': lambda: c.get('sent_path_audit') in ('ADAPTIVE', 'ADAPTIVE_CONTACT'),
        'adaptive_rule_transforms': lambda: c.get('sent_path_audit') in ('ADAPTIVE', 'ADAPTIVE_CONTACT'),
        'prepare_processes': lambda: c.get('prepare_implementation', 'PYTHON') != 'NATIVE_LIBRARY',
        'pilz_sent_path_ompl_fallback': lambda: c.get('defer_pilz_solution_check'),
        'pilz_sent_path_ompl_fallback_basis': lambda: c.get('pilz_sent_path_ompl_fallback'),
        'native_ompl_budget_basis': lambda: 'native_ompl_budget_s' in c,
        'audit_chunking': lambda: c.get('concurrent_audits'),
    }
    for table in (PLANNING, CANDIDATES):
        for key, value in table.items():
            if key in requires and not requires[key]():
                continue
            put(c, key, value)
    # Reserved audit workers: all but three of the pool (planning lane of the
    # single candidate), as in the field variant (13 processes, 10 reserved).
    pool = int(c.get('native_check_workers', 0)) + 1
    if 'pipelined_audits' not in c and pool >= 4:
        put(c, 'pipelined_audits', True); put(c, 'pipelined_audit_mode', 'RESERVED_WORKERS')
        put(c, 'pipelined_audit_workers', pool - 3)
    if c.get('contact_search') is None:
        c.pop('contact_search', None); put(c, 'contact_search', CONTACT_SEARCH)
    elif isinstance(c['contact_search'], dict):
        put(c['contact_search'], 'single_contact', SINGLE_CONTACT, 'contact_search.')
    posture = c.get('posture_preference')
    if isinstance(posture, dict) and posture.get('mode') == 'SOFT_LINK_DIRECTIONS':
        for key, value in POSTURE.items():
            put(posture, key, value, 'posture_preference.')
    lip = c.get('neighbor_lip_contact')
    if lip is None:
        put(c, 'neighbor_lip_contact', NEIGHBOR_LIP_CONTACT)
    elif isinstance(lip, dict) and lip.get('mode') == 'CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS':
        for key in ('observed_support_basis', 'cup_body_basis'):
            put(lip, key, NEIGHBOR_LIP_CONTACT[key], 'neighbor_lip_contact.')
    geometry = c.setdefault('geometry', {})
    for key, value in GEOMETRY.items():
        put(geometry, key, value, 'geometry.')
    c['code_defaults'] = dict(basis=BASIS, applied=list(applied))
    return applied
