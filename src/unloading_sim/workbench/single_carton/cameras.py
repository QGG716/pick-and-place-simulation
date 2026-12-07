"""Camera rig configuration: the single D435i (absent ``cameras``) or two Gemini 335L.

User decisions 2026-12-06 ("将本工程的相机由一个d435i改为两个奥比中光gemini 335L"):
both cameras on the link_1 mast, one upper and one lower, jointly viewing the
stack; 848x480@30; each carton measured by one camera and only the overlap of
the two fields of view fused (targets and obstacles) - that fusion is step 2.
Step 1 (this module's ``perception: PRIMARY_ONLY``): both cameras are
connected, supervised, frozen in the same stationary window and recorded; the
perception chain runs on the primary camera exactly as on the D435i.

Configuration (absent = the unchanged single-camera path, bit-identical)::

    "cameras": {
      "mode": "DUAL_GEMINI_335L",
      "basis": "<user decision / field record>",
      "perception": "PRIMARY_ONLY",
      "primary": "upper",
      "devices": [
        {"id": "upper", "model": "GEMINI_335L", "position": "UPPER", "serial": "...",
         "width": 848, "height": 480, "fps": 30, "align": "SOFTWARE", "undistort": "PINHOLE_REMAP"},
        {"id": "lower", "model": "GEMINI_335L", "position": "LOWER", "serial": "...",
         "width": 848, "height": 480, "fps": 30, "align": "SOFTWARE", "undistort": "PINHOLE_REMAP",
         "camera_extrinsics": "<link_1 extrinsics of this camera>"}
      ]
    }

The primary camera's extrinsics stay the top-level ``camera_extrinsics`` (and its
field correction), so every existing consumer keeps reading one calibration; each
further camera names its own file. ``load`` derives the legacy ``camera`` entry
(serial and profile) from the primary device. The device file may override the
serials with ``camera_serials: {<id>: <serial>}``.
"""
from __future__ import annotations

import json
import re
from pathlib import Path

MODES = ("DUAL_GEMINI_335L",)
# PRIMARY_ONLY: step 1 (perception on the primary camera, the further camera frozen and
# recorded). PER_CAMERA_OVERLAP_FUSION (user 2026-12-07 "先只改视觉部分"): every camera is
# detected, segmented and recovered, fused in the overlap (dual_vision.py); the scene is not
# fused yet, so the observation ends at VISION_READY_SCENE_PENDING and planning refuses.
PERCEPTION_MODES = ("PRIMARY_ONLY", "PER_CAMERA_OVERLAP_FUSION")
MODELS = ("GEMINI_335L",)
POSITIONS = ("UPPER", "LOWER")
ALIGN_MODES = ("SOFTWARE", "HARDWARE")
UNDISTORT_MODES = ("PINHOLE_REMAP", "NONE")
ID_PATTERN = re.compile(r"^[a-z][a-z0-9_]{0,15}$")
POSITION_LABEL = {"UPPER": "上相机", "LOWER": "下相机"}


def rig(c):
    """The normalised camera rig, or None for the single legacy camera."""
    spec = c.get("cameras")
    if not spec:
        return None
    devices = [dict(d) for d in spec.get("devices", ())]
    for d in devices:
        d.setdefault("align", "SOFTWARE")
    return dict(mode=spec.get("mode"), basis=spec.get("basis"), perception=spec.get("perception"),
                primary=spec.get("primary"), devices=devices)


def secondary_devices(c):
    r = rig(c)
    return [] if r is None else [d for d in r["devices"] if d.get("id") != r["primary"]]


def primary_device(c):
    r = rig(c)
    return None if r is None else next((d for d in r["devices"] if d.get("id") == r["primary"]), None)


def fusion(c):
    """True when every camera of the rig is detected, segmented and recovered (dual_vision)."""
    r = rig(c)
    return r is not None and r["perception"] == "PER_CAMERA_OVERLAP_FUSION"


def camera_order(c):
    """Camera ids, primary first (the fusion's tie order); [] for the legacy camera."""
    r = rig(c)
    if r is None:
        return []
    return [r["primary"]] + [d["id"] for d in r["devices"] if d.get("id") != r["primary"]]


def camera_labels(c):
    """{camera id: operator label} of the rig."""
    r = rig(c)
    return {} if r is None else {d["id"]: label(d) for d in r["devices"]}


def worker_name(device):
    """Backend worker of a rig device: the primary stays "camera"."""
    return "camera:" + device["id"]


def label(device):
    return POSITION_LABEL.get(device.get("position"), device.get("id", ""))


def issues(c):
    """Configuration errors of the ``cameras`` section (empty for the legacy camera)."""
    spec = c.get("cameras")
    if not spec:
        return []
    errors = []
    if not isinstance(spec, dict):
        return ["cameras：相机组配置须为对象"]
    if spec.get("mode") not in MODES:
        errors.append("cameras.mode：DUAL_GEMINI_335L（用户 2026-12-06 双 Gemini 335L）")
    if not isinstance(spec.get("basis"), str) or not spec["basis"].strip():
        errors.append("cameras.basis：填写双相机配置依据（用户决定或现场记录）")
    if spec.get("perception") not in PERCEPTION_MODES:
        errors.append("cameras.perception：PRIMARY_ONLY（感知只用主相机，副相机冻结并记录）或 "
                      "PER_CAMERA_OVERLAP_FUSION（每台相机检测、分割、恢复箱体，重叠处融合；场景未融合，不能规划）")
    devices = spec.get("devices")
    if not isinstance(devices, list) or len(devices) != 2:
        return errors + ["cameras.devices：DUAL_GEMINI_335L 需要恰好两台相机"]
    ids, serials, positions = [], [], []
    for i, d in enumerate(devices):
        where = f"cameras.devices[{i}]"
        if not isinstance(d, dict):
            errors.append(where + "：须为对象");continue
        if not isinstance(d.get("id"), str) or not ID_PATTERN.match(d["id"]):
            errors.append(where + ".id：小写字母开头，字母数字下划线，至多 16 字符")
        ids.append(d.get("id"))
        if d.get("model") not in MODELS:
            errors.append(where + ".model：GEMINI_335L")
        if d.get("position") not in POSITIONS:
            errors.append(where + ".position：UPPER 或 LOWER")
        positions.append(d.get("position"))
        serial = d.get("serial")
        # Two identical cameras can only be told apart by serial: never "the unique one".
        if not isinstance(serial, str) or not serial.strip():
            errors.append(where + ".serial：两台同型号相机必须配置序列号")
        serials.append(serial)
        for key in ("width", "height", "fps"):
            if type(d.get(key)) is not int or d[key] <= 0:
                errors.append(f"{where}.{key}：正整数")
        if d.get("align", "SOFTWARE") not in ALIGN_MODES:
            errors.append(where + ".align：SOFTWARE（主机对齐到彩色）或 HARDWARE（相机内 D2C）")
        # Explicit: several workbench paths are pinhole-only (exact for the D435i,
        # whose colour stream reports zero distortion).
        if d.get("undistort") not in UNDISTORT_MODES:
            errors.append(where + ".undistort：PINHOLE_REMAP（采集时去畸变，下游针孔精确）或 NONE（保留 SDK 畸变）")
        if d.get("id") == spec.get("primary"):
            if d.get("camera_extrinsics"):
                errors.append(where + ".camera_extrinsics：主相机外参只用顶层 camera_extrinsics，不得重复配置")
        else:
            path = d.get("camera_extrinsics")
            if not path:
                errors.append(where + ".camera_extrinsics：副相机的 link_1 外参路径")
            elif not Path(path).is_file():
                errors.append(where + f".camera_extrinsics：文件不存在 {path}")
            elif "training_extrinsics.example" in str(path):
                errors.append(where + ".camera_extrinsics：训练外参示例不能用于实机任务")
    # Each camera's extrinsics must have been solved from that camera's own photos:
    # the file records the serial (TCP calibration since 2026-12-06), so the D435i's
    # calibration can never be taken for a Gemini 335L (or one Gemini for the other).
    for d in devices:
        if not isinstance(d, dict) or not isinstance(d.get("serial"), str) or not d["serial"].strip():
            continue
        path = c.get("camera_extrinsics") if d.get("id") == spec.get("primary") else d.get("camera_extrinsics")
        if not path or not Path(path).is_file():
            continue
        try:
            recorded = json.loads(Path(path).read_text()).get("camera_serial")
        except (OSError, ValueError):
            recorded = None
        if recorded != d["serial"]:
            errors.append(f"cameras.devices[{d.get('id')}]：外参 {path} 不是这台相机标定的"
                          f"（记录的序列号 {recorded or '缺失'}，配置 {d['serial']}）；请用标定面板为该相机重新标定")
    if len(set(ids)) != len(ids):
        errors.append("cameras.devices：id 不得重复")
    if spec.get("primary") not in ids:
        errors.append("cameras.primary：须为 devices 中某台相机的 id")
    if all(isinstance(s, str) and s.strip() for s in serials) and len(set(serials)) != len(serials):
        errors.append("cameras.devices：两台相机序列号不得相同")
    if sorted(p for p in positions if p) != sorted(POSITIONS):
        errors.append("cameras.devices：一台 UPPER、一台 LOWER")
    return errors


def apply_on_load(c, root, device_file=None):
    """Resolve further cameras' extrinsics paths, apply device-file serials and derive
    the legacy ``camera`` entry from the primary device. Returns the extra paths to bind."""
    spec = c.get("cameras")
    if not spec or not isinstance(spec.get("devices"), list):
        return []
    overrides = (device_file or {}).get("camera_serials") or {}
    paths = []
    for d in spec["devices"]:
        if not isinstance(d, dict):
            continue
        if d.get("id") in overrides:
            d["serial"] = overrides[d["id"]]
        if d.get("camera_extrinsics"):
            d["camera_extrinsics"] = str((Path(root) / d["camera_extrinsics"]).resolve())
            paths.append(d["camera_extrinsics"])
    primary = next((d for d in spec["devices"] if isinstance(d, dict) and d.get("id") == spec.get("primary")), None)
    if primary is not None:
        c["camera"] = {k: primary.get(k) for k in ("serial", "width", "height", "fps")}
    return paths


def make_observer(device, log_dir=None):
    """The observer of one rig device (inert until connect)."""
    if device.get("model") == "GEMINI_335L":
        from ..orbbec import Gemini335LObserver
        return Gemini335LObserver(align=device.get("align", "SOFTWARE"), undistort=device["undistort"], log_dir=log_dir)
    raise ValueError("UNKNOWN_CAMERA_MODEL:" + str(device.get("model")))


def load_secondary_calibrations(c, installation=None):
    """{camera id: Extrinsics} of the further cameras (link_1, checked like the primary)."""
    from ..coordinates import Extrinsics
    out = {}
    for d in secondary_devices(c):
        # Not calibrated yet (first field start, for the calibration panel): None, and the
        # observation gate refuses to freeze until every camera of the rig has extrinsics.
        if not d.get("camera_extrinsics") or not Path(d["camera_extrinsics"]).is_file():
            out[d["id"]] = None
            continue
        calibration = Extrinsics.load(d["camera_extrinsics"])
        if calibration.parent_frame != "link_1":
            raise ValueError(f"FIELD_LINK1_CAMERA_CALIBRATION_REQUIRED:{d['id']}")
        if installation is not None:
            installation.check_camera(calibration)
        out[d["id"]] = calibration
    return out


def backend_cameras(c, installation=None):
    """(primary observer, {id: further observer}, {worker: label}, {id: Extrinsics}).

    Without ``cameras`` this is the unchanged single D435i: (D435iObserver(), {}, {}, {}).
    """
    if rig(c) is None:
        from ..devices import D435iObserver
        return D435iObserver(), {}, {}, {}
    primary = primary_device(c)
    # SDK log under the record root (never ./Log in the working tree).
    log_dir = Path(c["record_root"]) / "orbbec_sdk_log" if c.get("record_root") else None
    extra = {d["id"]: make_observer(d, log_dir) for d in secondary_devices(c)}
    labels = {"camera": label(primary), **{worker_name(d): label(d) for d in secondary_devices(c)}}
    return make_observer(primary, log_dir), extra, labels, load_secondary_calibrations(c, installation)
