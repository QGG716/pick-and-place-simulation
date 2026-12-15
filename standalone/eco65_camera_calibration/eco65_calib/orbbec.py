"""Orbbec Gemini 335L for the calibration tool (optional camera).

pyorbbecsdk v2 (PyPI ``pyorbbecsdk2``); the stream setup of the main project's
``workbench/orbbec.py`` (branch feat/eco65-gemini335l-single-20261214):

* a same-size colour / Y16 stream pair (uncompressed colour preferred, MJPG last);
* depth aligned to the colour image on the host (SDK ``AlignFilter``), or in the
  camera with ``align='HARDWARE'``;
* colour-stream intrinsics; with ``undistort='PINHOLE_REMAP'`` (default) the colour
  image and the aligned depth are remapped onto the same camera matrix without
  distortion (colour bilinear, depth nearest), so the calibration's pinhole model is
  exact as with the D435i; the SDK values stay as ``source_model`` / ``source_coeffs``;
* ``depth_scale_m`` = SDK value scale (mm per unit) / 1000.

No emitter, preset, exposure or sync setting is written (SDK defaults). Two
identical cameras can only be told apart by serial: an empty serial is accepted
only when exactly one Gemini 335L is connected.
"""
from __future__ import annotations

import re
import threading
import uuid
from pathlib import Path

import numpy as np

from .devices import Frame, Stamp, StreamProfile

MODEL = 'GEMINI_335L'
NAME_PATTERN = re.compile(r'gemini\s*335l(?![a-z0-9])', re.I)     # not 335Le / 335Lg
COLOR_FORMATS = ('RGB', 'BGR', 'YUYV', 'MJPG')
DEPTH_FORMATS = ('Y16', 'Z16')

_context_lock = threading.Lock()
_context = None


def shared_context(ob, log_dir=None):
    """One SDK context per process; its file log goes to ``log_dir`` instead of ./Log."""
    global _context
    with _context_lock:
        if _context is None:
            setter = getattr(getattr(ob, 'Context', None), 'set_logger_to_file', None)
            if log_dir is not None and setter is not None:
                Path(log_dir).mkdir(parents=True, exist_ok=True)
                setter(ob.OBLogLevel.WARNING, str(log_dir))
            _context = ob.Context()
        return _context


def distortion_record(distortion):
    """(model, coefficients) in the OpenCV order k1 k2 p1 p2 k3 [k4 k5 k6]."""
    model = getattr(getattr(distortion, 'model', None), 'name', None) or str(getattr(distortion, 'model', 'UNKNOWN'))
    model = model.split('.')[-1].upper()
    values = [float(getattr(distortion, n)) for n in ('k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6')]
    if model in ('BROWN_CONRADY', 'BROWN_CONRADY_K6'):
        return 'brown_conrady', values if any(values[5:]) else values[:5]
    if model == 'NONE':
        return ('orbbec_none_with_nonzero_coefficients', values) if any(values) else ('none', [0.]*5)
    return 'orbbec_'+model.lower(), values


def _fmt(f):
    return (getattr(f, 'name', None) or str(f)).split('.')[-1].upper()


class Gemini335LCamera:
    MODEL = MODEL
    DISPLAY_NAME = 'Gemini 335L'

    def __init__(self, align='SOFTWARE', undistort='PINHOLE_REMAP', log_dir=None):
        if align not in ('SOFTWARE', 'HARDWARE'):
            raise ValueError('gemini.align must be SOFTWARE or HARDWARE')
        if undistort not in ('PINHOLE_REMAP', 'NONE'):
            raise ValueError('gemini.undistort must be PINHOLE_REMAP or NONE')
        self.align_mode, self.undistort, self.log_dir = align, undistort, log_dir
        self.pipeline = None; self.serial = ''; self.profile = None
        self._align = None; self._maps = None; self.intrinsics = None

    def start(self, serial='', profile=StreamProfile(848, 480, 30)):
        import pyorbbecsdk as ob
        devices = shared_context(ob, self.log_dir).query_devices()
        found = [(str(devices.get_device_serial_number_by_index(i)), str(devices.get_device_name_by_index(i)))
                 for i in range(devices.get_count())]
        found = [f for f in found if NAME_PATTERN.search(f[1])]
        matches = [f for f in found if not serial or f[0] == serial]
        if len(matches) != 1:
            if not found:
                raise RuntimeError('未找到 Gemini 335L')
            raise RuntimeError(('多台 Gemini 335L，请填序列号：' if not serial else 'Gemini 335L 序列号不匹配；已连接：')
                               + ', '.join(s for s, _ in found))
        self.serial = matches[0][0]
        pipeline = ob.Pipeline(devices.get_device_by_serial_number(self.serial))

        def pick(sensor, formats):
            table = {}
            plist = pipeline.get_stream_profile_list(sensor)
            for i in range(plist.get_count()):
                p = plist.get_stream_profile_by_index(i)
                if not p.is_video_stream_profile():
                    continue
                p = p.as_video_stream_profile()
                key, f = StreamProfile(p.get_width(), p.get_height(), p.get_fps()), _fmt(p.get_format())
                if f in formats and (key not in table or formats.index(f) < formats.index(table[key][0])):
                    table[key] = (f, p)
            return table
        colors = pick(ob.OBSensorType.COLOR_SENSOR, COLOR_FORMATS)
        depths = pick(ob.OBSensorType.DEPTH_SENSOR, DEPTH_FORMATS)
        if profile not in colors or profile not in depths:
            pairs = sorted(colors.keys() & depths.keys())
            raise RuntimeError(f'Gemini 335L 没有 {profile.width}×{profile.height}@{profile.fps} 的同尺寸彩色/深度流；可用：'
                               + ', '.join(f'{p.width}×{p.height}@{p.fps}' for p in pairs))
        color, depth = colors[profile][1], depths[profile][1]
        config = ob.Config(); config.enable_stream(color); config.enable_stream(depth)
        if self.align_mode == 'HARDWARE':
            config.set_align_mode(ob.OBAlignMode.HW_MODE); self._align = None
        else:
            config.set_align_mode(ob.OBAlignMode.DISABLE)
            self._align = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
        config.set_frame_aggregate_output_mode(ob.OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
        pipeline.enable_frame_sync()
        pipeline.start(config)
        self.pipeline, self.profile = pipeline, profile
        try:
            k = color.get_intrinsic(); model, coeffs = distortion_record(color.get_distortion())
            self.intrinsics = dict(width=int(k.width), height=int(k.height), fx=float(k.fx), fy=float(k.fy),
                                   ppx=float(k.cx), ppy=float(k.cy), model=model, coeffs=list(coeffs),
                                   color_model=model, color_coeffs=list(coeffs))
            if (self.intrinsics['width'], self.intrinsics['height']) != (profile.width, profile.height):
                raise ValueError('彩色内参分辨率与所选流不一致')
            self._maps = self.remap_tables(model, coeffs) if self.undistort == 'PINHOLE_REMAP' else None
        except Exception:
            self.stop(); raise

    def remap_tables(self, model, coeffs):
        """cv2 maps onto the same camera matrix without distortion; None when the SDK
        reports none. A model OpenCV Brown cannot represent is refused."""
        k = self.intrinsics
        k.update(source_model=model, source_coeffs=list(coeffs))
        if model == 'none':
            k.update(rectification='SDK_REPORTS_NO_DISTORTION'); return None
        if model != 'brown_conrady':
            raise ValueError(f'Gemini 335L 彩色畸变模型 {model} 不能用 OpenCV Brown 去畸变')
        import cv2
        K = np.array([[k['fx'], 0, k['ppx']], [0, k['fy'], k['ppy']], [0, 0, 1]], float)
        maps = cv2.initUndistortRectifyMap(K, np.asarray(coeffs, float), None, K,
                                           (self.profile.width, self.profile.height), cv2.CV_32FC1)
        k.update(model='none', coeffs=[0.]*5, color_model='none', color_coeffs=[0.]*5,
                 rectification='UNDISTORTED_TO_SAME_K_COLOR_BILINEAR_DEPTH_NEAREST')
        return maps

    @staticmethod
    def rgb_image(frame, w, h):
        import cv2
        data = np.asarray(frame.get_data(), dtype=np.uint8).reshape(-1)
        f = _fmt(frame.get_format())
        if f in ('RGB', 'BGR'):
            if data.size != w*h*3:
                raise RuntimeError(f'彩色数据 {data.size} B != {w}x{h}x3')
            img = data.reshape(h, w, 3)
            return img.copy() if f == 'RGB' else img[:, :, ::-1].copy()
        if f == 'YUYV':
            if data.size != w*h*2:
                raise RuntimeError(f'YUYV 数据 {data.size} B != {w}x{h}x2')
            return cv2.cvtColor(data.reshape(h, w, 2), cv2.COLOR_YUV2RGB_YUYV)
        if f == 'MJPG':
            bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
            if bgr is None or bgr.shape != (h, w, 3):
                raise RuntimeError('MJPG 彩色帧解码失败')
            return bgr[:, :, ::-1].copy()
        raise RuntimeError(f'不支持的彩色格式 {f}')

    def read(self):
        raw = self.pipeline.wait_for_frames(1000)
        stamp = Stamp()
        if raw is None:
            raise RuntimeError('1000 ms 内没有 RGB-D 帧')
        aligned = raw if self._align is None else self._align.process(raw)
        if aligned is None:
            raise RuntimeError('对齐没有返回帧')
        color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
        if color is None or depth is None:
            raise RuntimeError('RGB-D 帧不完整')
        p = self.profile
        rgb = self.rgb_image(color, p.width, p.height)
        dw, dh = int(depth.get_width()), int(depth.get_height())
        if (dw, dh) != (p.width, p.height):
            raise RuntimeError(f'对齐后深度 {dw}x{dh} != 彩色 {p.width}x{p.height}')
        d = np.asarray(depth.get_data(), dtype=np.uint8).reshape(-1)
        if d.size != dw*dh*2:
            raise RuntimeError(f'深度数据 {d.size} B != {dw}x{dh}x2')
        d = d.view('<u2').reshape(dh, dw).copy()
        if self._maps is not None:
            import cv2
            rgb = cv2.remap(rgb, *self._maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
            d = cv2.remap(d, *self._maps, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        scale_mm = float(depth.get_depth_scale())
        if not np.isfinite(scale_mm) or scale_mm <= 0:
            raise ValueError('Invalid SDK depth scale')
        return Frame(str(uuid.uuid4()), self.serial, stamp, dict(self.intrinsics), scale_mm/1000., rgb, d, MODEL)

    def stop(self):
        p, self.pipeline = self.pipeline, None
        if p is not None:
            try:
                p.stop()
            except Exception:
                pass
