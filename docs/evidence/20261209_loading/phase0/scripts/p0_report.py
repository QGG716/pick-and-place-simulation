"""Phase 0 summary (task 2026-12-09 装箱程序): static.json + native.json -> report.json.

Usage: python p0_report.py --phase0 docs/evidence/20261209_loading/phase0
"""
import argparse
import json
from pathlib import Path

import p0_tables as T


def slot_summary(block):
    rows = block['rows']
    out = dict(region=block['region'], long_edge_along=block['long_edge_along'], near_face_x_m=block['near_face_x_m'],
               columns_y_m=block['columns_y_m'], slots=len(rows))
    out['placeable_with_posture_gates'] = [dict(index=r['index'], wall_from_near=r['wall_from_near'], layer=r['layer'] + 1,
                                                column=r['column'] + 1, vertical=r['vertical_ok'], push=r['push_ok'])
                                           for r in rows if r['placeable']]
    out['placeable_without_posture_gates'] = [dict(index=r['index'], wall_from_near=r['wall_from_near'], layer=r['layer'] + 1,
                                                   column=r['column'] + 1, **r['without_posture_gates'])
                                              for r in rows if (r.get('without_posture_gates') or {}).get('vertical_ok')
                                              or (r.get('without_posture_gates') or {}).get('push_ok')]
    first_fail = next((r for r in rows if not r['placeable']), None)
    out['program_stops_at'] = None if first_fail is None else dict(index=first_fail['index'], layer=first_fail['layer'] + 1,
                                                                    column=first_fail['column'] + 1, reason=first_fail['reason'])
    reasons = {}
    for r in rows:
        reasons[r['reason'] or 'PLACEABLE'] = reasons.get(r['reason'] or 'PLACEABLE', 0) + 1
    out['reason_counts'] = reasons
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--phase0', required=True)
    a = ap.parse_args()
    d = Path(a.phase0)
    static = json.loads((d / 'static.json').read_text(encoding='utf-8'))
    native = json.loads((d / 'native.json').read_text(encoding='utf-8'))
    zs, ys, grid = T.grid_summary(native)
    reach = dict(ray_minus_x=[dict(z_m=r['z_m'], task_table_31_r_m=T.TABLE_31.get(round(r['z_m'], 2)), ik_r_max_m=r['ik_r_max_m'],
                                   posture_gated_r_max_m=r['gated_r_max_m'], gated_and_collision_free_r_max_m=r['clear_r_max_m'])
                              for r in native['reach']['ray']],
                 grid={f'z{z:+.2f}_{c}': dict(r_range_m=v['r_range'], farthest_x_by_y={f'{y:+.2f}': (col[0] if col else None)
                                                                                       for y, col in sorted(v['columns'].items())},
                                              top_collisions=v['top_collisions'])
                       for (z, c), v in grid.items()},
                 grid_steps=native['reach']['steps'])
    pick = native['pick']
    report = dict(
        schema='eco65_loading_phase0_v1', task='docs/evidence/20261209_loading/任务书_装箱程序_20261209.md', date='2026-12-09',
        branch='feat/eco65-loading-20261209', base_commit='3659fdb14e0ca4b3170567f90646258ac0a8eb55',
        hardware_execution='NOT_RUN', physical_acceptance='NOT_RUN', device_connection='NONE',
        premises=dict(step=static['premise'], lift=static['lift'], planning_config='single_carton.field_obsR_20261208_field_merge.json '
                      '(pair clearance 1.5 mm, tool/robot 5 mm, posture gates, workspace bounds of real_site.field_xmin1p0_20261126.json); '
                      'payload_support_contact removed (unloading-only)', clearance=native['clearance'], values=native['values'],
                      pick_values=pick['values'], workspace_bounds_m=native['workspace_bounds_m'],
                      checks='native IK + posture gates + native state validation at endpoints and 1 cm samples of straight lines; '
                             'no Pilz / OMPL path, no sent-path audit'),
        static=static,
        tool_on_top_face=native['tool'],
        pick_station=dict(zone_top_z_m=pick['zone_top_z_m'],
                          stops=[dict(x_lead_m=r['x_lead_m'], r_m=r['r_from_j1_m'],
                                      all_ok=all(o['W']['status'] == 'OK' and (o.get('contact') or {}).get('status') == 'OK'
                                                 and (o.get('lift') or {}).get('status') == 'OK' for o in r['options']),
                                      W_q_deg={o['orientation']: o['W'].get('q_deg') for o in r['options']},
                                      in_pick_zone={o['orientation']: o.get('in_pick_zone') for o in r['options']},
                                      contact_with_queue_2mm_behind=(r.get('contact_with_queue_2mm_behind') or {}).get('status'))
                                 for r in pick['rows']]),
        reach=reach,
        slots={k: slot_summary(b) for k, b in native['slots'].items()},
        timing=native.get('timing'))
    (d / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding='utf-8')
    for k, v in report['slots'].items():
        print(k, 'with gates', [(s['layer'], s['column']) for s in v['placeable_with_posture_gates']],
              'without', [(s['layer'], s['column']) for s in v['placeable_without_posture_gates']], 'stops at', v['program_stops_at'])


if __name__ == '__main__':
    main()
