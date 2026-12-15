"""tools/field_camera.py: the field tree picks the D435i or the Gemini 335L variant (user 2026-12-15 "相机做成d435和gemini可选")."""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import field_camera as fc  # noqa: E402
from unloading_sim.workbench.single_carton import tcp_calibration as tc  # noqa: E402


def usb(tmp_path, *ids):
    root = tmp_path / 'usb'
    for i, (v, p) in enumerate(ids):
        d = root / f'4-{i}'; d.mkdir(parents=True)
        (d / 'idVendor').write_text(v + '\n'); (d / 'idProduct').write_text(p + '\n')
    (root / 'usb4').mkdir(parents=True, exist_ok=True)   # a hub without ids
    return str(root)


def test_usb_detection_and_choice(tmp_path):
    assert fc.usb_cameras(usb(tmp_path / 'a', ('8086', '0b3a'), ('1d6b', '0003'))) == ['d435i']
    assert fc.usb_cameras(usb(tmp_path / 'b', ('2bc5', '0804'))) == ['gemini335l']
    both = fc.usb_cameras(usb(tmp_path / 'c', ('2bc5', '0804'), ('8086', '0b07')))
    assert both == ['d435i', 'gemini335l']
    assert fc.choose('auto', ['d435i'])[0] == 'd435i' and fc.choose('auto', ['gemini335l'])[0] == 'gemini335l'
    for found in ([], both):
        with pytest.raises(ValueError, match='--camera'):
            fc.choose('auto', found)
    assert fc.choose('gemini', both)[0] == 'gemini335l' and fc.choose('d435i', [])[0] == 'd435i'
    with pytest.raises(ValueError):
        fc.choose('zed', [])


def gemini_variant(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(dict(camera=dict(model='GEMINI_335L', serial=''), camera_extrinsics='', x=1)))
    return path


def solved(path, serial='CP2AA63000NG'):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(dict(status=tc.STATUS_PASS, schema=tc.SCHEMA, camera_serial=serial, method='m',
                                    observation_fingerprint='f' * 64, matrix=[[1, 0, 0, 0]] * 4)))
    return path


def test_calibration_of_another_tree_is_carried_over_and_own_one_wins(tmp_path):
    old, new = tmp_path / '20261214-a54b14b', tmp_path / '20261215-new'
    ext = solved(old / 'outputs/single_carton/calibration/s1/extrinsics.json')
    src = old / 'outputs/workbench/single_carton.field_obsR_20261214_eight_norecheck_gemini335l.calib-s1.json'
    tc.field_config_with(gemini_variant(old / 'outputs/workbench/single_carton.field_obsR_20261214_eight_norecheck_gemini335l.json'), ext, src)
    mine = gemini_variant(new / 'outputs/workbench/single_carton.field_obsR_20261215_eight_smooth_gemini335l.json')
    out = fc.gemini_config(new, mine)
    assert out.name == 'single_carton.field_obsR_20261215_eight_smooth_gemini335l.calib-s1.json' and out.parent == mine.parent
    c = json.loads(out.read_text())
    assert c['camera']['serial'] == 'CP2AA63000NG' and c['x'] == 1
    copy = Path(c['camera_extrinsics'])
    assert copy.parent == (new / 'outputs/single_carton/calibration/carried').resolve() and copy.read_bytes() == ext.read_bytes()
    assert str(src) in c['camera_extrinsics_basis']
    # The next start finds this tree's own calibration (a newer calibration done in this tree wins likewise).
    assert fc.gemini_config(new, mine) == out
    # Without any calibration the uncalibrated variant is used.
    lone = gemini_variant(tmp_path / 'other/x/outputs/workbench/v_gemini335l.json')
    assert fc.gemini_config(tmp_path / "other" / "x", lone) == lone


def test_main_prints_the_chosen_config(tmp_path, capsys):
    tree = tmp_path / 't'; d = tree / 'd435i.json'; d.parent.mkdir(parents=True); d.write_text('{}')
    g = gemini_variant(tree / 'g_gemini335l.json')
    assert fc.main(['--tree', str(tree), '--d435i-config', str(d), '--gemini-config', str(g),
                    '--usb-root', usb(tmp_path, ('8086', '0b3a'))]) == 0
    assert capsys.readouterr().out.splitlines() == ['CAMERA=d435i', f'CFG={d}']
    assert fc.main(['--tree', str(tree), '--d435i-config', str(d), '--gemini-config', str(g), '--camera', 'gemini',
                    '--usb-root', usb(tmp_path / 'n')]) == 0
    assert capsys.readouterr().out.splitlines()[-1] == f'CFG={g}'
    assert fc.main(['--tree', str(tree), '--d435i-config', str(d), '--gemini-config', str(g),
                    '--usb-root', usb(tmp_path / 'm')]) == 2
