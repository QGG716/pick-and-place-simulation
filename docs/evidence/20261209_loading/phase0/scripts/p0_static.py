"""Phase 0, STEP-only facts (task 2026-12-09 装箱程序, items 3.2-1 geometry, 3.2-5 cover, 3.2-6 zone definition).

Pure geometry on the STEP manifest + roles (no planner, no worker, no device). Every number is STEP design geometry at the
lift state where BEZ01 is horizontal (task L1: pending a new STEP or field measurement).

Usage: python p0_static.py --output static.json
"""
import argparse
import json

import numpy as np

import lib

H_FIELD = -0.046            # active field configuration h_m (overall height 300 mm, user 2026-11-27)
TOP_PLATE_TOP_CAD_Y0 = 0.3768   # STEP top plate upper surface at h = 0 above CAD Y 0 (12-07 transverse phase 0)
PARTS = dict(belt_surface='layout_part_404', belt_frame='layout_part_191', top_plate='layout_part_499',
             transverse_belt='layout_part_356', transverse_frame='layout_part_155', turning_belt='layout_part_387',
             turning_frame='layout_part_187', cover='layout_part_125', panel_minus_y='layout_part_072',
             panel_plus_y='layout_part_341', robot_mount='layout_part_006')


def boxes_at(mech, T, h):
    out = {}
    for b in mech.boxes(h):
        P = T @ np.asarray(b['pose'], float)
        lo, hi = lib.aabb(P, b['size'])
        out[b['id']] = dict(id=b['id'], role=b['role'], name=b['name'], pose=P, size=np.asarray(b['size'], float), lo=lo, hi=hi,
                            kind=b.get('box_kind'))
    return out


def row(b):
    return dict(part_id=b['id'], role=b['role'], name=b['name'][:80], box_kind=b['kind'],
                aabb_base_m=[np.round(b['lo'], 4).tolist(), np.round(b['hi'], 4).tolist()])


def static_facts():
    manifest, roles, cls, T, mech = lib.step()
    h = lib.h_horizontal(mech)
    at = boxes_at(mech, T, h)
    now = boxes_at(mech, T, H_FIELD)
    belt = at[PARTS['belt_surface']]
    P = belt['pose']
    axis = int(np.argmax(belt['size']))
    direction = P[:3, axis] * np.sign(P[0, axis] or 1.)
    lift_top = [b for b in at.values() if b['role'] in ('LIFT_TOP',)]
    lift_lo = np.min([b['lo'] for b in lift_top], 0)
    lift_hi = np.max([b['hi'] for b in lift_top], 0)
    state = mech.state(h)
    facts = dict(
        premise=('STEP 20261127 design geometry with the CAD design transform (user 2026-11-27); lift at the chain state where '
                 'BEZ01 is horizontal; not field data (task L1)'),
        lift=dict(h_horizontal_m=h, overall_height_mm=round((mech.overall_height_cad_m + h) * 1000, 1),
                  top_plate_top_above_ground_mm=round((TOP_PLATE_TOP_CAD_Y0 + h) * 1000, 1),
                  roles_machine_range_overall_mm=[160, 300], roles_machine_range_h_m=[round(-0.186, 3), round(-0.046, 3)],
                  inside_roles_machine_range=False,
                  belt_angle_deg=state['belt_angle_deg'], slider_shift_m=float(state['slider_shift_m']),
                  slider_overhang_past_hg30_rail_end_mm=round(float(state['slider_overhang_past_rail_end_m']) * 1000, 1),
                  field_h_m=H_FIELD, field_state=dict(belt_angle_deg=mech.state(H_FIELD)['belt_angle_deg'],
                                                      slider_overhang_mm=round(float(mech.state(H_FIELD)['slider_overhang_past_rail_end_m']) * 1000, 1))),
        belt=dict(part=row(belt), frame=row(at[PARTS['belt_frame']]),
                  surface_z_m=float(belt['hi'][2]), frame_top_z_m=float(at[PARTS['belt_frame']]['hi'][2]),
                  x_range_m=[float(belt['lo'][0]), float(belt['hi'][0])], y_range_m=[float(belt['lo'][1]), float(belt['hi'][1])],
                  width_m=float(belt['hi'][1] - belt['lo'][1]), centre_y_m=float((belt['lo'][1] + belt['hi'][1]) / 2),
                  long_axis_base=np.round(direction, 6).tolist(),
                  conveying_direction_loading=[-1, 0, 0],
                  conveying_basis='Loading feeds the trailer: from the +X end (outside, behind the robot) towards -X; implementer reading, L1',
                  side_guides='STEP has no part above the BEZ01 belt surface along its sides (no guide / stop modelled); L1 / L3',
                  at_field_h=row(now[PARTS['belt_surface']])),
        lift_top_at_h=dict(aabb_base_m=[np.round(lift_lo, 4).tolist(), np.round(lift_hi, 4).tolist()],
                           top_plate=row(at[PARTS['top_plate']]), transverse_belt=row(at[PARTS['transverse_belt']]),
                           turning_belt=row(at[PARTS['turning_belt']]), turning_frame=row(at[PARTS['turning_frame']]),
                           transverse_frame=row(at[PARTS['transverse_frame']]),
                           minus_x_edge_m=float(lift_lo[0])),
        cover=dict(part=row(at[PARTS['cover']]), underside_z_m=float(at[PARTS['cover']]['lo'][2])),
        panels=dict(minus_y=row(at[PARTS['panel_minus_y']]), plus_y=row(at[PARTS['panel_plus_y']]),
                    inner_y_m=[float(at[PARTS['panel_minus_y']]['hi'][1]), float(at[PARTS['panel_plus_y']]['lo'][1])],
                    x_range_m=[float(at[PARTS['panel_minus_y']]['lo'][0]), float(at[PARTS['panel_minus_y']]['hi'][0])],
                    note='part_072 / part_341 are the outer panel FRAMES (外部挡板框架); STEP has no panel beyond x %.3f' %
                         float(at[PARTS['panel_minus_y']]['lo'][0])),
        ground_z_m=lib.GROUND_Z,
        robot_mount=row(at[PARTS['robot_mount']]),
    )
    return facts, at


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', required=True)
    a = ap.parse_args()
    facts, _ = static_facts()
    lib.dump(a.output, facts)
    print(json.dumps(facts, ensure_ascii=False, indent=1, default=str)[:4000])


if __name__ == '__main__':
    main()
