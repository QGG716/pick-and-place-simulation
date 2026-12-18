"""Field variants of 2026-12-16 (user "剪叉升降的嵌入式程序已经写好，烧到了电路板中（真空控制程序也在其中），你根据我发给你的控制命令
word文档，把剪叉升降集成到现场树中"):

each 2026-12-15 variant (…_eight_far.json for the D435i, …_eight_far_gemini335l.json for the Gemini 335L) +
- ``lift_control``: the scissor lift on the vacuum board's serial link (single_carton/lift.py);
- ``site_layout.lift``: the STEP layer stands at the height the board reports (DRAW_WIRE_SENSOR) instead of the fixed
  overall 300 mm, which stays as the reference height for everything that runs before an observation;
- ``site_layout.roles``: eco65_site_layout_roles_20261216.yaml (lift travel 160-858 mm overall, was 160-300 mm).
Nothing else differs (checked below). Usage: python make_variant.py [SOURCE_DIR [OUTPUT_DIR]] (default outputs/workbench).
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
W = ROOT / 'outputs' / 'workbench'
PAIRS = {'single_carton.field_obsR_20261215_eight_far.json': 'single_carton.field_obsR_20261216_eight_lift.json',
         'single_carton.field_obsR_20261215_eight_far_gemini335l.json': 'single_carton.field_obsR_20261216_eight_lift_gemini335l.json'}
ROLES = 'configs/workcells/eco65_site_layout_roles_20261216.yaml'
CALIBRATION = 'outputs/workbench/lift_calibration.local.json'
USER = ('用户 2026-12-16 "剪叉升降的嵌入式程序已经写好，烧到了电路板中（真空控制程序也在其中），你根据我发给你的控制命令word文档，'
        '把剪叉升降集成到现场树中"')
DOCUMENT = 'res/电动执行器软件方案1215.docx section 七 (剪叉平台控制消息)'


def lift(c):
    c = json.loads(json.dumps(c))
    c['lift_control'] = dict(
        mode='VACUUM_BOARD_SERIAL',   # single_carton.lift.MODE (test)
        basis=USER,
        target_range_mm=[30, 835],
        range_basis=f'{DOCUMENT}: "范围30mm~835mm" (the board clamps beyond it; here such a target is refused)',
        poll_idle_s=1.0, poll_moving_s=0.25, status_max_age_s=2.0, progress_timeout_s=10.0, motion_timeout_s=240.0,
        reset_timeout_s=60.0, arrival_tolerance_mm=5.0,
        timing_basis="Implementer's values, not given in the document except the arrival tolerance (result 8: not within 5 mm "
                     'after three corrections): query once a second while standing, every 0.25 s while moving, away from the '
                     'pressure heartbeats; a motion without any state for 2 s, without 2 mm of progress for 10 s or longer than '
                     '240 s (a fault reset: 60 s) is stopped with 0x82. The lift speed was not known: correct after the first moves.')
    site = c['site_layout']
    fixed = site['lift']
    site['roles'] = ROLES
    site['lift'] = dict(
        source='DRAW_WIRE_SENSOR',   # single_carton.lift_sensor.SOURCE (test)
        basis=f'{USER}: the height comes from the board\'s 0x83 state at standstill, frozen with each observation',
        reference_h_m=fixed['h_m'],
        reference_basis='The fixed height of the field variants before 2026-12-16: ' + fixed['h_basis'],
        sensor=dict(
            calibration_file=CALIBRATION,
            calibration_file_basis='The document does not say what the board\'s millimetres are measured from: the operator measures '
                                   'the overall height once (window 剪叉升降…); without the file nothing is planned',
            max_age_s=3.0, max_age_s_basis="Implementer's value: the board is queried once a second while standing",
            stationary_window_s=1.0, stationary_window_s_basis="Implementer's value: two states a second apart",
            stationary_tolerance_m=0.003, stationary_tolerance_m_basis="Implementer's value: the board reports whole millimetres",
            uncertainty_m=0.005, uncertainty_m_basis=f"Implementer's value = the board's own arrival tolerance ({DOCUMENT} result 8: ±5 mm)"))
    c['field_variant_basis'] = f'{USER}: scissor lift on the vacuum board + measured lift height. Source: ' + str(c.get('field_variant_basis', ''))
    return c


def build(source=W, out=W):
    source, out = Path(source), Path(out)
    out.mkdir(parents=True, exist_ok=True)
    written = {}
    for old, new in PAIRS.items():
        if not (source / old).is_file():
            continue
        before = json.loads((source / old).read_text(encoding='utf-8'))
        after = lift(before)
        changed = {k for k in set(before) | set(after) if before.get(k) != after.get(k)}
        assert changed == {'lift_control', 'site_layout', 'field_variant_basis'}, changed
        sub = {k for k in set(before['site_layout']) | set(after['site_layout']) if before['site_layout'].get(k) != after['site_layout'].get(k)}
        assert sub == {'lift', 'roles'}, sub
        path = out / new
        if path.is_symlink():
            path.unlink()
        path.write_text(json.dumps(after, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        written[new] = path
    return written


if __name__ == '__main__':
    for p in build(*sys.argv[1:3]).values():
        print(p)
