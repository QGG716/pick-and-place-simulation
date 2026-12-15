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


def calibrated_tree(root, name, session, serial, mtime):
    import os
    tree = root / name
    ext = solved(tree / f'outputs/single_carton/calibration/{session}/extrinsics.json', serial)
    src = tree / f'outputs/workbench/v_gemini335l.calib-{session}.json'
    tc.field_config_with(gemini_variant(tree / 'outputs/workbench/v_gemini335l.json'), ext, src)
    os.utime(src, (mtime, mtime))
    return src


def test_serial_on_usb_newest_calibration_time_and_uncalibrated(tmp_path, capsys):
    """Session "相机切换为双 Gemini 335L" 2026-12-15: a calibration of another Gemini must not be taken for this one."""
    import os
    a = calibrated_tree(tmp_path, 'tA', 'sA', 'CP2AA63000NG', 1000)
    b = calibrated_tree(tmp_path, 'tB', 'sB', 'CP2AA630010R', 2000)
    mine = gemini_variant(tmp_path / 'new/outputs/workbench/mine_gemini335l.json')
    # USB serial matching the older calibration: that one, not the newest.
    out = fc.gemini_config(tmp_path / 'new', mine, ['CP2AA63000NG'])
    assert out.name == 'mine_gemini335l.calib-sA.json' and json.loads(out.read_text())['camera']['serial'] == 'CP2AA63000NG'
    assert out.stat().st_mtime == 1000   # carried with the calibration's time
    # A serial matching none: newest calibration, with a warning to start --uncalibrated.
    capsys.readouterr()
    out2 = fc.gemini_config(tmp_path / 'new', mine, ['OTHER'])
    assert out2.name == 'mine_gemini335l.calib-sB.json' and '--uncalibrated' in capsys.readouterr().err
    # No serial readable: the newest calibration time wins; a later calibration in another tree is carried over.
    os.utime(a, (3000, 3000))
    assert fc.gemini_config(tmp_path / 'new', mine).name == 'mine_gemini335l.calib-sA.json'
    # A calibration made in this tree afterwards wins.
    own = calibrated_tree(tmp_path, 'new', 'sN', 'CP2AA63000NG', 4000)
    own_mine = own.with_name('mine_gemini335l.calib-sN.json'); own.rename(own_mine)
    assert fc.gemini_config(tmp_path / 'new', mine) == own_mine
    assert fc.gemini_config(tmp_path / 'new', mine, uncalibrated=True) == mine
    # sysfs serial of the Orbbec device only.
    root = tmp_path / 'usb'
    for name, v, p, serial in (('4-1', '2bc5', '0804', 'CP2AA630010R'), ('4-3', '8086', '0b3a', '254343065914')):
        d = root / name; d.mkdir(parents=True)
        (d / 'idVendor').write_text(v); (d / 'idProduct').write_text(p); (d / 'serial').write_text(serial + '\n')
    assert fc.orbbec_serials(str(root)) == ['CP2AA630010R']
