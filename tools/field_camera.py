"""Pick the field configuration of a field tree by the camera in use (user 2026-12-15 "相机做成d435和gemini可选").

A field tree carries two variants that differ only in the camera (and the camera body of the collision model):
the D435i one and the Gemini 335L one. ``--camera`` d435i | gemini335l chooses; ``auto`` (default) takes the one
camera type found on USB (Intel RealSense D435/D435i 8086:0b07/0b3a, any Orbbec 2bc5:*) and refuses when it finds
none or both (then say ``--camera``).

Gemini 335L: the newest calibration is used, by its calibration time, among the "<gemini variant>.calib-<session>.json"
the calibration panel's "写入配置" wrote in this tree and the Gemini calibrations written in the other field trees beside
this one; when the USB serial of the connected Gemini 335L can be read (sysfs) and some calibrations are bound to that
serial, only those are considered (a calibration of another camera would keep the UI from connecting this one; whether
the USB iSerial equals the SDK serial is not verified yet, so a serial matching none only warns). A calibration of
another tree is carried over: its solved extrinsics file is copied into this tree
(outputs/single_carton/calibration/carried/) and this tree's Gemini variant gets it through the panel's own
``field_config_with`` (extrinsics status PASS, serial from the solved photos), written as
"<gemini variant>.calib-<session>.json" with the source's time. Nothing else of that tree is used. Without any
calibration, or with ``--uncalibrated`` (a camera not calibrated yet), the uncalibrated variant is used (the UI and the
panel run, planning is refused until calibrated). User 2026-12-15 via the session "相机切换为双 Gemini 335L".

Prints messages on stderr and ``CFG=<path>`` / ``CAMERA=<d435i|gemini335l>`` on stdout. Reads USB ids from sysfs only;
never opens a camera. Run before the UI starts (it may write the carried calibration into the tree).
"""
import argparse
import json
import shutil
import sys
from pathlib import Path

D435I_IDS = {('8086', '0b3a'), ('8086', '0b07')}
ORBBEC_VENDOR = '2bc5'
CAMERAS = ('d435i', 'gemini335l')
ALIASES = {'d435i': 'd435i', 'd435': 'd435i', 'realsense': 'd435i', 'gemini': 'gemini335l', 'gemini335l': 'gemini335l',
           'gemini_335l': 'gemini335l', 'orbbec': 'gemini335l'}


def say(text):
    print(text, file=sys.stderr)


def usb_cameras(root='/sys/bus/usb/devices'):
    """Sorted camera types found on USB (sysfs idVendor / idProduct)."""
    found = set()
    for dev in Path(root).glob('*'):
        try:
            vendor = (dev / 'idVendor').read_text().strip().lower(); product = (dev / 'idProduct').read_text().strip().lower()
        except OSError:
            continue
        if (vendor, product) in D435I_IDS:
            found.add('d435i')
        elif vendor == ORBBEC_VENDOR:
            found.add('gemini335l')
    return sorted(found)


def choose(camera, found):
    """(camera, reason) or raises ValueError with the operator message."""
    if camera != 'auto':
        if camera not in ALIASES:
            raise ValueError(f'不认识的相机 {camera!r}：用 --camera d435i 或 --camera gemini')
        return ALIASES[camera], '启动参数指定'
    if len(found) == 1:
        return found[0], 'USB 上只接了这一种相机'
    if not found:
        raise ValueError('USB 上没找到 D435i 或 Gemini 335L：接上相机再启动，或用 --camera d435i / --camera gemini 指定')
    raise ValueError('USB 上 D435i 和 Gemini 335L 都接着：用 --camera d435i 或 --camera gemini 指定用哪台')


def calib_session(name):
    """The panel's session id of '<stem>.calib-<session>.json' (the last one when the file was re-calibrated)."""
    return name[:-len('.json')].rsplit('.calib-', 1)[1]


def orbbec_serials(root='/sys/bus/usb/devices'):
    """USB serials (sysfs 'serial') of the Orbbec devices found, sorted; empty when none can be read."""
    out = set()
    for dev in Path(root).glob('*'):
        try:
            if (dev / 'idVendor').read_text().strip().lower() != ORBBEC_VENDOR:
                continue
            serial = (dev / 'serial').read_text().strip()
        except OSError:
            continue
        if serial:
            out.add(serial)
    return sorted(out)


def own_calibrations(gemini):
    gemini = Path(gemini)
    return list(gemini.parent.glob(f'{gemini.stem}.calib-*.json'))


def other_calibrations(tree):
    """Gemini calibrations written in the other field trees beside ``tree``."""
    tree = Path(tree).resolve(); out = []
    for p in tree.parent.glob('*/outputs/workbench/*gemini335l*.calib-*.json'):
        if tree in p.resolve().parents:
            continue
        out.append(p)
    return out


def config_serial(path):
    try:
        return str((json.loads(Path(path).read_text(encoding='utf-8-sig')).get('camera') or {}).get('serial') or '').strip()
    except (OSError, ValueError):
        return ''


def carry_over(tree, gemini, source):
    """Write this tree's '<gemini>.calib-<session>.json' from another tree's calibrated config ``source`` (with its time)."""
    import os
    from unloading_sim.workbench.single_carton import tcp_calibration as tc
    raw = json.loads(Path(source).read_text(encoding='utf-8-sig'))
    ext = Path(str(raw.get('camera_extrinsics') or ''))
    if not ext.is_file():
        raise ValueError(f'标定结果文件不在了：{ext}')
    carried = Path(tree) / 'outputs' / 'single_carton' / 'calibration' / 'carried'
    carried.mkdir(parents=True, exist_ok=True)
    copy = carried / ext.name
    if copy.exists() and copy.read_bytes() != ext.read_bytes():
        copy = carried / f'{ext.stem}.{calib_session(Path(source).name)}{ext.suffix}'
    if not copy.exists():
        shutil.copy2(ext, copy)
    gemini = Path(gemini)
    out = gemini.with_name(f'{gemini.stem}.calib-{calib_session(Path(source).name)}.json')
    tc.field_config_with(gemini, copy, out)
    raw_out = json.loads(out.read_text(encoding='utf-8'))
    raw_out['camera_extrinsics_basis'] += f'; carried over at field start from {source} (tools/field_camera.py, user 2026-12-15)'
    out.write_text(json.dumps(raw_out, ensure_ascii=False, indent=1))
    st = Path(source).stat(); os.utime(out, (st.st_atime, st.st_mtime))   # the calibration's time, not the carry's
    return out


def gemini_config(tree, gemini, usb_serials=(), uncalibrated=False):
    gemini = Path(gemini)
    if uncalibrated:
        say('Gemini 335L：按 --uncalibrated 用未标定的配置（界面、相机、机械臂能用，可以在"坐标与标定"页标定；标定前规划会被拦住）')
        return gemini
    own = own_calibrations(gemini); others = other_calibrations(tree)
    found = [(p, True) for p in own] + [(p, False) for p in others]
    if not found:
        say('Gemini 335L：还没有标定配置（本树和其它现场树都没有）：界面、相机、机械臂能用，可以在"坐标与标定"页标定；标定前规划会被拦住')
        return gemini
    if usb_serials:
        matching = [(p, o) for p, o in found if config_serial(p) in usb_serials]
        if matching:
            found = matching
        else:
            say(f'  注意：USB 上这台 Gemini 的序列号 {", ".join(usb_serials)} 和所有标定配置里的序列号 '
                f'{", ".join(sorted({config_serial(p) for p, _ in found} - {""})) or "（无）"} 都对不上。'
                '如果换了另一台 Gemini，界面会连不上它：请用 --uncalibrated 启动，给这台重新标定')
    found.sort(key=lambda t: (t[0].stat().st_mtime, t[1]), reverse=True)   # newest calibration; a tie: this tree's
    for path, mine in found:
        if mine:
            say(f'Gemini 335L：使用本树的标定配置 {path.name}（相机序列号 {config_serial(path) or "?"}）')
            return path
        try:
            out = carry_over(tree, gemini, path)
        except Exception as exc:
            say(f'Gemini 335L：{path} 的标定沿用不了（{exc}），试下一份')
            continue
        say(f'Gemini 335L：沿用 {path.parent.parent.parent.name} 树的标定 {path.name}（相机序列号 {config_serial(out) or "?"}），'
            f'写成本树的 {out.name}（外参文件拷进本树 outputs/single_carton/calibration/carried/）')
        return out
    say('Gemini 335L：找到的标定都用不了，用未标定的配置；标定前规划会被拦住')
    return gemini


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--tree', required=True)
    ap.add_argument('--camera', default='auto')
    ap.add_argument('--uncalibrated', action='store_true', help='Gemini 335L: use the uncalibrated variant (a camera not calibrated yet)')
    ap.add_argument('--d435i-config', required=True)
    ap.add_argument('--gemini-config', required=True)
    ap.add_argument('--usb-root', default='/sys/bus/usb/devices')
    a = ap.parse_args(argv)
    found = usb_cameras(a.usb_root)
    try:
        camera, reason = choose(a.camera.strip().lower(), found)
    except ValueError as exc:
        say(str(exc)); return 2
    say(f'相机：{"D435i" if camera == "d435i" else "Gemini 335L"}（{reason}；USB 上找到：{", ".join(found) or "无"}）')
    if camera not in found:
        say('  注意：USB 上没看到这台相机，界面会照常打开，相机连不上时请检查线缆')
    if camera == 'd435i':
        if a.uncalibrated:
            say('  --uncalibrated 只对 Gemini 335L 有效，D435i 用现场外参')
        cfg = Path(a.d435i_config)
    else:
        cfg = gemini_config(a.tree, a.gemini_config, orbbec_serials(a.usb_root), a.uncalibrated)
    print(f'CAMERA={camera}')
    print(f'CFG={cfg}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
