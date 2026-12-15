"""Dated variants for one Orbbec Gemini 335L replacing the D435i (user 2026-12-14).

From a field tree's variant SOURCE (first 20261213_eight_single of tree 20261214-8901493; the field tree of
2026-12-14 evening uses 20261214_eight_nostop of tree 20261214-fbe072a), named after SOURCE's stem:

- <stem>_gemini335l.json (field): camera.model GEMINI_335L, 848x480@30, SOFTWARE alignment, PINHOLE_REMAP;
  the serial and the extrinsics left empty (the calibration panel's solved file fills both: the user
  2026-12-14 "标定要重新做"; --check-config lists both until then, planning refuses, the UI and the panel
  run); the D435i's temporary extrinsics field correction (15 mm along the heading, 42 mm up) is not
  carried over; the collision snapshot with the Gemini 335L body
  (configs/workbench/controlled.gemini335l_body_20261214.json, user "相机碰撞盒照旧").
- <stem>_gemini_body_analysis.json (offline only): SOURCE with only the collision snapshot changed, to
  replay the recorded eight-carton frames.
Usage: python make_variants.py SOURCE_VARIANT OUTPUT_DIR
"""
import json
import sys
from pathlib import Path

USER = ('USER_DECISIONS_2026_12_14: "把当前工程的相机由d435i换成奥比中光 gemini 335L"; "一台，直接替换"; '
        '"D435i 原位置"; "848×480@30"; then "相机碰撞盒照旧，标定要重新做，两台相机都没问题，改完后生成现场树，接入相机测试"')
BODY = 'configs/workbench/controlled.gemini335l_body_20261214.json'


def main(source, out):
    base = json.loads(Path(source).read_text(encoding='utf-8'))
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    analysis = json.loads(json.dumps(base))
    analysis['execution_config'] = BODY
    analysis['field_variant_basis'] = (f'{USER}. Offline analysis only: {Path(source).name} with only the collision snapshot '
                                       'changed (camera body = Gemini 335L box), to replay recorded frames.')
    field = json.loads(json.dumps(analysis))
    previous = dict(base.get('camera') or {})
    field['camera'] = dict(model='GEMINI_335L', serial='', width=848, height=480, fps=30, align='SOFTWARE',
                           undistort='PINHOLE_REMAP',
                           basis=f'{USER}; adapter workbench/orbbec.py verified on both real cameras 2026-12-07; '
                                 f'previous camera entry {json.dumps(previous, ensure_ascii=False)}')
    field['camera_extrinsics'] = ''
    field['camera_extrinsics_basis'] = ('CALIBRATE_THIS_GEMINI_335L_WITH_THE_CALIBRATION_PANEL_THE_D435I_FILE_IS_REFUSED '
                                        '(user 2026-12-14 "标定要重新做"; the panel\'s solved file also fills camera.serial)')
    dropped = field.pop('camera_extrinsics_field_correction', None)
    field['field_variant_basis'] = (f'{USER}. From {Path(source).name}: camera = one Gemini 335L (848x480@30, PINHOLE_REMAP); '
                                    'serial and extrinsics to be filled on site (the extrinsics must be solved from this camera); '
                                    'the D435i extrinsics field correction is not carried over (a new calibration, user "标定要重新做"; it was '
                                    f'{json.dumps(dropped, ensure_ascii=False)[:160]}); '
                                    'collision snapshot with the Gemini 335L camera body. Every threshold unchanged.')
    paths = {}
    stem = Path(source).stem
    for name, value in ((f'{stem}_gemini335l.json', field), (f'{stem}_gemini_body_analysis.json', analysis)):
        (out/name).write_text(json.dumps(value, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
        paths[name] = str(out/name)
    print(json.dumps(paths, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:3])
