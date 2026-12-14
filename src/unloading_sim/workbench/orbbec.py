"""Orbbec Gemini 335L RGB-D observer (pyorbbecsdk v2, PyPI ``pyorbbecsdk2``).

User decision 2026-12-06: the one D435i is replaced by two Gemini 335L on the
link_1 mast (one upper, one lower). This adapter has the duck-typed interface of
``devices.D435iObserver`` (connect/start/read/stop/disconnect, ``connected``,
``streaming``, ``serial``, ``usb_type``, ``profiles``, ``profile``) and returns
the same ``RGBDFrame``:

* depth is aligned to the colour image on the host (``AlignFilter`` to the colour
  stream, the counterpart of ``rs.align(color)``), or in the camera when
  ``align='HARDWARE'`` is configured explicitly;
* intrinsics are the colour stream profile's; the distortion is passed on by
  coefficient NAME in OpenCV order (k1, k2, p1, p2, k3[, k4, k5, k6]), never
  assumed zero;
* ``undistort='PINHOLE_REMAP'`` (explicit choice) remaps the colour image and
  the aligned depth with one map onto the same camera matrix without distortion
  (colour bilinear, depth nearest so no depth values are blended), so every
  pinhole consumer (batch reprojection, calibration residuals, seam re-fit) is
  exact as with the D435i, whose colour stream reports zero distortion; the
  frame then reports model 'none' and keeps the SDK values as source_model /
  source_coeffs. ``undistort='NONE'`` passes the SDK distortion on;
* ``depth_scale_m`` is the SDK value scale (raw x scale = mm) divided by 1000;
* frame numbers and device clocks are read before alignment, the host receipt
  right after ``wait_for_frames``.

Construction is inert. ``connect`` enumerates and opens the selected device;
``start`` alone enables acquisition. Two identical cameras can only be told
apart by serial, so an empty serial is accepted only when exactly one Gemini
335L is connected. No emitter, preset, exposure or sync setting is written
(SDK defaults, as for the D435i).
"""
from __future__ import annotations

from dataclasses import replace
from time import monotonic_ns
import re
import threading
import uuid

import numpy as np

from .contracts import DeviceTime, Stamp, RGBDFrame
from .devices import StreamProfile

MODEL = "GEMINI_335L"
NAME_PATTERN = re.compile(r"gemini\s*335l(?![a-z0-9])", re.I)   # not 335Le / 335Lg
# Colour formats in order of preference: uncompressed first, MJPG last.
COLOR_FORMATS = ("RGB", "BGR", "YUYV", "MJPG")
DEPTH_FORMATS = ("Y16", "Z16")
ALIGN_MODES = ("SOFTWARE", "HARDWARE")
UNDISTORT_MODES = ("PINHOLE_REMAP", "NONE")
CLOCK_DOMAIN = "ORBBEC_DEVICE_TIMESTAMP_US"

# One SDK context per process (Orbbec recommends it); enumeration is serialised.
_context_lock = threading.Lock()
_context = None


def _shared_context(ob, log_dir=None):
    """The process SDK context. The SDK writes ./Log into the working directory when a
    context is created unless its file logger was redirected first (checked with
    pyorbbecsdk2 2.1.3 / SDK 2.10.6): ``log_dir`` (the record root's orbbec_sdk_log)
    keeps it out of the source tree."""
    global _context
    with _context_lock:
        if _context is None:
            setter = getattr(getattr(ob, "Context", None), "set_logger_to_file", None)
            if log_dir is not None and setter is not None:
                from pathlib import Path
                Path(log_dir).mkdir(parents=True, exist_ok=True)
                setter(ob.OBLogLevel.WARNING, str(log_dir))
            _context = ob.Context()
        return _context


def distortion_record(distortion):
    """(model, coefficients) in the workbench / OpenCV convention.

    BROWN_CONRADY / BROWN_CONRADY_K6 -> 'brown_conrady' with 5 coefficients
    (k1, k2, p1, p2, k3) when k4..k6 are all zero, else 8 (rational model).
    NONE -> 'none' with five zeros. Every other model keeps its own name, so
    ``opencv_brown_coefficients`` refuses it explicitly instead of a silent zero.
    """
    model = getattr(getattr(distortion, "model", None), "name", None) or str(getattr(distortion, "model", "UNKNOWN"))
    model = model.split(".")[-1].upper()
    names = ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")
    values = [float(getattr(distortion, n)) for n in names]
    if model in ("BROWN_CONRADY", "BROWN_CONRADY_K6"):
        return "brown_conrady", values if any(values[5:]) else values[:5]
    if model == "NONE":
        if any(values):
            return "orbbec_none_with_nonzero_coefficients", values
        return "none", [0.] * 5
    return "orbbec_" + model.lower(), values


def _video_profiles(profile_list):
    out = []
    for i in range(profile_list.get_count()):
        p = profile_list.get_stream_profile_by_index(i)
        if p.is_video_stream_profile():
            out.append(p.as_video_stream_profile())
    return out


def _format_name(fmt):
    return (getattr(fmt, "name", None) or str(fmt)).split(".")[-1].upper()


class Gemini335LObserver:
    MODEL = MODEL
    DISPLAY_NAME = "Gemini 335L"

    def __init__(self, ob=None, *, align="SOFTWARE", undistort="PINHOLE_REMAP", decode=None, log_dir=None):
        if align not in ALIGN_MODES:
            raise ValueError(f"Gemini 335L align must be one of {ALIGN_MODES}")
        if undistort not in UNDISTORT_MODES:
            raise ValueError(f"Gemini 335L undistort must be one of {UNDISTORT_MODES}")
        self._ob = ob
        self.align = align
        self.undistort = undistort
        self.log_dir = log_dir
        self._maps = None
        self._decode = decode           # MJPG decoder injection for tests; cv2.imdecode otherwise
        self.connected = False
        self.streaming = False
        self.serial = ""
        self.name = ""
        self.firmware = ""
        self.usb_type = "UNKNOWN"
        self.profiles = ()
        self.profile = None
        self._device = None
        self._pipeline = None
        self._pairs = {}

    # -- enumeration -------------------------------------------------------
    def connect(self, serial=""):
        if self.connected:
            raise RuntimeError("Disconnect camera first")
        if self._ob is None:
            import pyorbbecsdk as ob
            self._ob = ob
        ob = self._ob
        devices = _shared_context(ob, self.log_dir).query_devices()
        found = []
        for i in range(devices.get_count()):
            name = str(devices.get_device_name_by_index(i))
            if NAME_PATTERN.search(name):
                found.append((str(devices.get_device_serial_number_by_index(i)), name))
        matches = [f for f in found if not serial or f[0] == serial]
        if len(matches) != 1:
            available = ", ".join(s for s, _ in found)
            if not found:
                raise RuntimeError("未找到 Gemini 335L")
            raise RuntimeError(("多台 Gemini 335L，必须配置序列号：" if not serial else "Gemini 335L 序列号不匹配；已连接：")
                               + available)
        self.serial, self.name = matches[0]
        device = devices.get_device_by_serial_number(self.serial)
        info = device.get_device_info()
        # Read the negotiated link; never infer it from the profile or use it to
        # change the configured resolution/frame rate.
        try:
            self.usb_type = str(info.get_connection_type()) or "UNKNOWN"
        except (AttributeError, RuntimeError):
            self.usb_type = "UNKNOWN"
        try:
            self.firmware = str(info.get_firmware_version())
        except (AttributeError, RuntimeError):
            self.firmware = ""
        pipeline = ob.Pipeline(device)
        color = _video_profiles(pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR))
        depth = _video_profiles(pipeline.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR))

        def pick(profiles, formats):
            table = {}
            for p in profiles:
                key, fmt = StreamProfile(p.get_width(), p.get_height(), p.get_fps()), _format_name(p.get_format())
                if fmt in formats and (key not in table or formats.index(fmt) < formats.index(table[key][0])):
                    table[key] = (fmt, p)
            return table

        colors, depths = pick(color, COLOR_FORMATS), pick(depth, DEPTH_FORMATS)
        # Same-size colour/depth pairs, as for the D435i (no resolution fallback).
        self._pairs = {k: (colors[k][1], depths[k][1]) for k in colors.keys() & depths.keys()}
        self.profiles = tuple(sorted(self._pairs))
        if not self.profiles:
            raise RuntimeError("No same-size colour/Y16 stream pair on this Gemini 335L")
        self._device, self._pipeline = device, pipeline
        self.connected = True
        return self.profiles

    # -- acquisition -------------------------------------------------------
    def start(self, profile):
        if not self.connected or self.streaming:
            raise RuntimeError("Camera must be connected and stopped")
        if profile not in self.profiles:
            raise ValueError("Selected stream profile was not resolved for this Gemini 335L")
        ob = self._ob
        color, depth = self._pairs[profile]
        try:
            config = ob.Config()
            config.enable_stream(color)
            config.enable_stream(depth)
            if self.align == "HARDWARE":
                config.set_align_mode(ob.OBAlignMode.HW_MODE)
                self._align = None
            else:
                config.set_align_mode(ob.OBAlignMode.DISABLE)
                self._align = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
            config.set_frame_aggregate_output_mode(ob.OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
            self._pipeline.enable_frame_sync()
            self._pipeline.start(config)
            self.streaming = True
            self.profile = profile
            self._color_profile = color
            self._color_format = _format_name(color.get_format())
            self._depth_format = _format_name(depth.get_format())
            intrinsic, distortion = color.get_intrinsic(), color.get_distortion()
            model, coeffs = distortion_record(distortion)
            self._intrinsics = dict(width=int(intrinsic.width), height=int(intrinsic.height),
                                    fx=float(intrinsic.fx), fy=float(intrinsic.fy),
                                    ppx=float(intrinsic.cx), ppy=float(intrinsic.cy),
                                    model=model, coeffs=list(coeffs), color_model=model, color_coeffs=list(coeffs))
            if (self._intrinsics["width"], self._intrinsics["height"]) != (profile.width, profile.height):
                raise ValueError("Colour intrinsics resolution differs from the selected profile")
            self._maps = None
            if self.undistort == "PINHOLE_REMAP":
                self._maps = self._remap_tables(model, coeffs, profile)
        except Exception:
            self.stop()
            raise

    def _remap_tables(self, model, coeffs, profile):
        """cv2 maps onto the same camera matrix without distortion; None when the SDK
        reports none (identity). A model OpenCV Brown cannot represent is refused."""
        k = self._intrinsics
        self._intrinsics.update(source_model=model, source_coeffs=list(coeffs))
        if model == "none":
            self._intrinsics.update(rectification="SDK_REPORTS_NO_DISTORTION")
            return None
        if model != "brown_conrady":
            raise ValueError(f"Gemini 335L colour distortion model {model} cannot be undistorted with OpenCV Brown")
        import cv2
        K = np.array([[k["fx"], 0, k["ppx"]], [0, k["fy"], k["ppy"]], [0, 0, 1]], float)
        size = (profile.width, profile.height)
        maps = cv2.initUndistortRectifyMap(K, np.asarray(coeffs, float), None, K, size, cv2.CV_32FC1)
        self._intrinsics.update(model="none", coeffs=[0.] * 5, color_model="none", color_coeffs=[0.] * 5,
                                rectification="UNDISTORTED_TO_SAME_K_COLOR_BILINEAR_DEPTH_NEAREST")
        return maps

    def _rgb(self, frame, w, h):
        data = np.asarray(frame.get_data(), dtype=np.uint8).reshape(-1)
        fmt = _format_name(frame.get_format())
        if fmt in ("RGB", "BGR"):
            if data.size != w * h * 3:
                raise RuntimeError(f"Colour buffer {data.size} B != {w}x{h}x3")
            image = data.reshape(h, w, 3)
            return image.copy() if fmt == "RGB" else image[:, :, ::-1].copy()
        import cv2
        if fmt == "YUYV":
            if data.size != w * h * 2:
                raise RuntimeError(f"YUYV buffer {data.size} B != {w}x{h}x2")
            return cv2.cvtColor(data.reshape(h, w, 2), cv2.COLOR_YUV2RGB_YUYV)
        if fmt == "MJPG":
            bgr = (self._decode or cv2.imdecode)(data, cv2.IMREAD_COLOR)
            if bgr is None or bgr.shape != (h, w, 3):
                raise RuntimeError("MJPG colour frame could not be decoded to the selected size")
            return bgr[:, :, ::-1].copy()
        raise RuntimeError(f"Unsupported colour format {fmt}")

    def read(self):
        if not self.streaming:
            raise RuntimeError("Camera acquisition is stopped")
        try:
            raw = self._pipeline.wait_for_frames(1000)
            receipt = Stamp.receive()
            if raw is None:
                raise RuntimeError("No RGB-D frameset within 1000 ms")
            color_raw, depth_raw = raw.get_color_frame(), raw.get_depth_frame()
            if color_raw is None or depth_raw is None:
                raise RuntimeError("Incomplete RGB-D frameset")
            color_time = DeviceTime(float(color_raw.get_timestamp_us()) / 1000., CLOCK_DOMAIN)
            depth_time = DeviceTime(float(depth_raw.get_timestamp_us()) / 1000., CLOCK_DOMAIN)
            numbers = (int(color_raw.get_index()), int(depth_raw.get_index()))
            aligned = raw if self._align is None else self._align.process(raw)
            if aligned is None:
                raise RuntimeError("Alignment returned no frameset")
            color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
            if color is None or depth is None:
                raise RuntimeError("Alignment returned incomplete RGB-D")
            p = self.profile
            rgb = self._rgb(color, p.width, p.height)
            dw, dh = int(depth.get_width()), int(depth.get_height())
            if (dw, dh) != (p.width, p.height):
                raise RuntimeError(f"Aligned depth {dw}x{dh} != colour {p.width}x{p.height}")
            raw_depth = np.asarray(depth.get_data(), dtype=np.uint8).reshape(-1)
            if raw_depth.size != dw * dh * 2:
                raise RuntimeError(f"Depth buffer {raw_depth.size} B != {dw}x{dh}x2")
            depth_data = raw_depth.view("<u2").reshape(dh, dw).copy()
            if self._maps is not None:
                import cv2
                rgb = cv2.remap(rgb, *self._maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
                depth_data = cv2.remap(depth_data, *self._maps, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
            scale_mm = float(depth.get_depth_scale())
            if not np.isfinite(scale_mm) or scale_mm <= 0:
                raise ValueError("Invalid SDK depth scale")
            stamp = replace(receipt, device=color_time, processed_monotonic_ns=monotonic_ns())
            stream = {**vars(p), "camera_model": MODEL, "firmware": self.firmware,
                      "color_capture_format": self._color_format, "color_output_format": "RGB8",
                      "depth_format": self._depth_format, "alignment_target": "color",
                      "alignment": "SDK_ALIGN_FILTER_TO_COLOR" if self._align is not None else "CAMERA_HW_D2C",
                      "depth_scale_basis": "SDK_VALUE_SCALE_MM_PER_UNIT_DIV_1000", "usb_type": self.usb_type,
                      "undistort": self.undistort}
            return RGBDFrame(str(uuid.uuid4()), self.serial, stream, *numbers, color_time, depth_time, stamp,
                             dict(self._intrinsics), scale_mm / 1000., rgb, depth_data)
        except Exception as exc:
            self.disconnect()
            p = self.profile
            raise RuntimeError(f"GEMINI335L_CAPTURE_FAILED: {self.serial} · {self.usb_type} · "
                               f"{p.width}×{p.height}@{p.fps}fps；{type(exc).__name__}: {exc}") from exc

    def stop(self):
        if self.streaming:
            self.streaming = False
            self._pipeline.stop()

    def disconnect(self):
        try:
            self.stop()
        finally:
            self.connected = False
            self._pipeline = None
            self._device = None
            self._pairs = {}
