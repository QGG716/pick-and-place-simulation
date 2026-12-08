#!/usr/bin/env python3
"""Field variant single_carton.field_obsR_20261208_multi_type.json (user decisions 2026-12-08 after the field jobs
18:12-18:23 of tree 20261208-a86f6eb: "一是要做多箱型，大箱子的尺寸是长213mm*宽140mm*高113mm，二是'任何物体只要顶面贴着
箱底（0.4 mm 以内）就算支撑'，这个条件是不合理的").

Base: single_carton.field_obsR_20261208_field_merge.json (field tree 20261208-a86f6eb). Changed:
  geometry.max_carton_extent_m            0.20 -> 0.23 (the larger type's 213 mm + the thickness check tolerance 12 mm,
                                          rounded up; implementer's value - every larger carton face measured 204-217 mm)
  geometry.missing_boundary_policy.carton_types  SMALL_175 [0.175, 0.133, 0.113] (= size_m) and LARGE_213 [0.213, 0.140, 0.113]
  own_support_binding                     BOUND_SUPPORTS_ONLY
  carton_types.face_match                 SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION (user 2026-12-08 "按测得的面匹配")
  geometry.face_common_edge_policy        SAMPLES_BEYOND_ADJACENT_FACE_NOT_THIS_CARTON (user 2026-12-08 "正面和顶面被分割成了一块，
                                          这是明显的错误，要去解决")
  geometry.image_border_policy            CLIPPED_EDGE_AT_CARTON_TYPE (user 2026-12-08 "截断边按箱型补全")
  geometry.adjacent_contact_policy        the code default + lone_face_depth FRONT_FACE_BAND (a lone face's neighbour returns are
                                          counted in its front face plane band, not +/-0.5 mm of its placeholder thickness)
Unchanged: everything else, including loaded_payload_layout_clearance.carton_size_m 177x134x113 (the small type's measured real
size, user decision 2026-12-01); a carton matched to LARGE_213 is judged with 213x140x113 there.
Usage: make_variant.py BASE OUT [--extrinsics PATH]
"""
import argparse, json, pathlib

p = argparse.ArgumentParser()
p.add_argument('base', type=pathlib.Path)
p.add_argument('out', type=pathlib.Path)
p.add_argument('--extrinsics')
a = p.parse_args()
v = json.loads(a.base.read_text(encoding='utf-8'))
g = v['geometry']; mb = g['missing_boundary_policy']
assert 'variant_basis_20261208_field_merge' in v, 'base is not field_merge'
assert g['max_carton_extent_m'] == 0.2 and mb['size_m'] == [0.175, 0.133, 0.113] and 'thickness_check' in mb
assert 'carton_types' not in mb and 'own_support_binding' not in v

DECISION = ('User decisions 2026-12-08 after the field jobs 18:12-18:23 (tree 20261208-a86f6eb): "一是要做多箱型，大箱子的尺寸是'
            '长213mm*宽140mm*高113mm"; every larger carton (measured face 204-217 mm) was refused '
            'MEASURED_BOX_EXCEEDS_CONFIGURED_MAXIMUM_EXTENT at 0.20 m')
g['max_carton_extent_m'] = 0.23
g['max_carton_extent_basis'] = (DECISION + '; 0.23 m = the larger type 213 mm + the thickness check tolerance 12 mm, rounded up '
                                '(implementer\'s value; was USER_DECISION_2026_11_23_SITE_CARTON_EXTENT_UPPER_BOUND_0_20_M_REPLACES_0_40)')
mb['carton_types'] = dict(types=[dict(name='SMALL_175', size_m=[0.175, 0.133, 0.113]),
                                 dict(name='LARGE_213', size_m=[0.213, 0.140, 0.113])],
                          basis=DECISION + '; same facing as size_m (length x width toward the robot, thickness = height 113 mm); the '
                          'thickness check matches the measured face to each type: closest evidenced face edges win, types within '
                          '5 mm of the closest take the largest type (an unevidenced span is a lower bound), none fitting = '
                          'CARTON_SIZE_MISMATCH as before',
                          face_match='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION')
mb['carton_types']['basis'] += ('. face_match: user decision 2026-12-08 "按测得的面匹配" (no face edge of any carton had a direct depth '
    'boundary on the field frames and the lower row showed its 113 mm high face): a face span within 12 mm of a type edge counts as '
    'that edge in any orientation; most matched spans, then the smallest error; within 5 mm the larger type and thickness; an '
    'unmatched span stays a lower bound; a measured side depth above the type does not overrule two matched face spans (the '
    'envelope still covers every own return)')
g['face_common_edge_policy'] = dict(mode='SAMPLES_BEYOND_ADJACENT_FACE_NOT_THIS_CARTON', basis=(
    'User decision 2026-12-08 on field frame d3568bd4 det 3 (a lying large carton recovered as one 221 x 209 mm face: its mask had '
    'leaked onto the upper carton\'s front, coplanar with it): "正面和顶面被分割成了一块，这是明显的错误，要去解决". A cuboid\'s face '
    'ends at its common edge with an accepted adjacent face; face-plane samples beyond it (more than max(4 mm, 3 x residual)) are '
    'not this carton: they leave the measured face, the envelope samples and the own-surface extension, and stay scene returns'))
assert 'adjacent_contact_policy' not in g, 'the code default of adjacent_contact_policy is expected (optimization_defaults)'
import sys as _sys; _sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3]/'src'))
from unloading_sim.workbench.single_carton.optimization_defaults import GEOMETRY as _GEOMETRY_DEFAULTS
g['adjacent_contact_policy'] = dict(_GEOMETRY_DEFAULTS['adjacent_contact_policy'],
    lone_face_depth='FRONT_FACE_BAND', lone_face_basis=(
    '2026-12-08 multi-layer preparation (user: "每一层的每个箱子都要识别和规划出来"): on frame 75149a21 two large cartons stood '
    '7.5 mm apart; the lone-face one had a 1 mm placeholder thickness, so the neighbour\'s aligned front gave 0 returns in its '
    '+/-0.5 mm depth window and its default-size side overlapped the neighbour by 8-17 mm at rest. For a lone face the depth '
    'window is the front face plane band (4 mm, TARGET_PLANE_BAND_M); measured sides unchanged'))
g['image_border_policy'] = dict(mode='CLIPPED_EDGE_AT_CARTON_TYPE', basis=(
    'User decision 2026-12-08 on the bottom row cut by the image border (the camera on link_1 only turns with J1): "截断边按箱型补全". '
    'The clipped edges carry no boundary evidence and are completed as missing edges at the matched carton type; the space beyond '
    'the image is unobserved space the user confirmed clear (USER_CONFIRMED_CLEAR)'))
g['side_beyond_type_thickness_policy'] = dict(mode='CARTON_BEHIND_BEYOND_THE_TYPE_THICKNESS', basis=(
    'User 2026-12-08 on the 3D viewer, frame d3568bd4: "3号箱子，其实是两个同尺寸的箱子沿x轴并排放，把两个箱子识别为了一个。'
    '旁边的7号箱也是同样的情况" - the top of the front carton continues into the coplanar top of the carton behind (det 3 '
    'measured 130 mm deep on the 113 mm large type). With both face spans matched to one type, the side samples deeper than '
    'that type thickness + 5 mm are the carton behind (they stay scene returns); the measured box and the envelope stop there'))
v['own_support_binding'] = dict(mode='BOUND_SUPPORTS_ONLY', basis=(
    'User decision 2026-12-08 "\'任何物体只要顶面贴着箱底（0.4 mm 以内）就算支撑\'，这个条件是不合理的" (field jobs 78431916 / '
    '7fddb62b: observed returns 14-21 cm beside the target, capped to a neighbour\'s stack plane, became its supports and the '
    'record-only list was refused SINGLE_CARTON_PAYLOAD_SUPPORT_OBJECT_INVALID): own supports are the bound ones (stack '
    'support body, rest-overlap pieces, adjacent contacts) and a measured support surface (observed_support) that is the '
    'target\'s own or lies within 0.06 m of its footprint, its top at the bottom (0.4 mm unchanged)'))
v['variant_basis_20261208_multi_type'] = ('single_carton.field_obsR_20261208_field_merge.json + geometry.max_carton_extent_m 0.23 + '
                                          'missing_boundary_policy.carton_types SMALL_175 / LARGE_213 + own_support_binding '
                                          'BOUND_SUPPORTS_ONLY + face_match SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION + '
                                          'face_common_edge_policy + image_border_policy + adjacent_contact_policy.lone_face_depth + '
                                          'side_beyond_type_thickness_policy '
                                          '(docs/evidence/20261208_multi_type/make_variant.py)')
if a.extrinsics:
    v['camera_extrinsics'] = a.extrinsics
a.out.write_text(json.dumps(v, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
print(a.out)
