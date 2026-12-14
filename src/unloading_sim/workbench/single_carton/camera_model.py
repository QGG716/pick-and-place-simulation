"""Field camera model: the D435i (absent ``camera.model``, unchanged) or one Orbbec Gemini 335L.

User decisions 2026-12-14 "把当前工程的相机由d435i换成奥比中光 gemini 335L": one Gemini 335L
replaces the D435i ("一台，直接替换") at the D435i's place on the link_1 mast ("D435i 原位置"),
848x480@30 ("848×480@30"). The adapter is the one verified on both real cameras on 2026-12-07
(``workbench/orbbec.py``: same RGBDFrame contract as the D435i, colour-aligned depth, metres
from the SDK depth scale, device clocks, no fallback profile).

    "camera": {"model": "GEMINI_335L", "serial": "<camera serial>", "width": 848, "height": 480,
               "fps": 30, "align": "SOFTWARE", "undistort": "PINHOLE_REMAP", "basis": "..."}

- ``undistort`` is explicit: PINHOLE_REMAP maps colour (bilinear) and aligned depth (nearest,
  no blended depth) onto the same camera matrix without distortion, so every pinhole-only path
  (batch recheck projection, calibration residuals, coplanar seams) stays exact; the Gemini
  colour stream reports a non-zero Brown distortion (up to ~6 px at the corners, unlike the
  D435i). NONE keeps the SDK distortion.
- The extrinsics must have been solved from this very camera: the TCP calibration records the
  serial of the camera its photos came from (``camera_serial``), and a Gemini configuration
  refuses an extrinsics file recording another serial or none (the D435i calibration included).
- Thresholds derived on the D435i (depth noise, stereo shadow, pixel bands) are unchanged here.
"""
import json
from pathlib import Path

MODELS = ('D435I', 'GEMINI_335L')
ALIGN_MODES = ('SOFTWARE', 'HARDWARE')
UNDISTORT_MODES = ('PINHOLE_REMAP', 'NONE')
DISPLAY = {'D435I': 'D435i', 'GEMINI_335L': 'Gemini 335L'}


def model(c):
    return (c.get('camera') or {}).get('model', 'D435I')


def display_name(c):
    return DISPLAY.get(model(c), str(model(c)))


def issues(c):
    """Configuration errors of the camera model (empty for the unchanged D435i)."""
    cam = c.get('camera') or {}
    m = cam.get('model', 'D435I')
    if m not in MODELS:
        return ['camera.model：D435I（缺省）或 GEMINI_335L']
    if m == 'D435I':
        return []
    errors = []
    if not isinstance(cam.get('basis'), str) or not cam['basis'].strip():
        errors.append('camera.basis：填写换用 Gemini 335L 的依据（用户决定）')
    serial = cam.get('serial')
    if not isinstance(serial, str) or not serial.strip():
        errors.append('camera.serial：Gemini 335L 必须配置序列号（外参按相机序列号绑定）')
    for key in ('width', 'height', 'fps'):
        if type(cam.get(key)) is not int or cam[key] <= 0:
            errors.append(f'camera.{key}：正整数')
    if cam.get('align', 'SOFTWARE') not in ALIGN_MODES:
        errors.append('camera.align：SOFTWARE（主机对齐到彩色）或 HARDWARE（相机内 D2C）')
    if cam.get('undistort') not in UNDISTORT_MODES:
        errors.append('camera.undistort：PINHOLE_REMAP（采集时去畸变，下游针孔精确）或 NONE（保留 SDK 畸变）')
    path = c.get('camera_extrinsics')
    if isinstance(serial, str) and serial.strip() and path and Path(path).is_file():
        try:
            recorded = json.loads(Path(path).read_text()).get('camera_serial')
        except (OSError, ValueError):
            recorded = None
        if recorded != serial:
            errors.append(f'camera_extrinsics：{path} 不是这台 Gemini 335L 标定的（记录的序列号 {recorded or "缺失"}，'
                          f'配置 {serial}）；请用标定面板为这台相机重新标定')
    return errors


def make_observer(c):
    """The configured camera's observer (inert until connect)."""
    cam = c.get('camera') or {}
    if model(c) == 'D435I':
        from ..devices import D435iObserver
        return D435iObserver()
    if model(c) != 'GEMINI_335L':
        raise ValueError('UNKNOWN_CAMERA_MODEL:' + str(model(c)))
    from ..orbbec import Gemini335LObserver
    # SDK log under the record root (never ./Log in the working tree).
    log_dir = Path(c['record_root']) / 'orbbec_sdk_log' if c.get('record_root') else None
    return Gemini335LObserver(align=cam.get('align', 'SOFTWARE'), undistort=cam['undistort'], log_dir=log_dir)
