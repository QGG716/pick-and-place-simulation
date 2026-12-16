"""Gemini 335L option (fake SDK), camera model selection, non-ASCII paths, camera serial binding."""
import enum
import json
import sys
import types
from types import SimpleNamespace as NS

import numpy as np
import pytest

from eco65_calib import app, devices, orbbec
from eco65_calib import tcp_calibration as tc

W, H = 64, 48


def fake_sdk(names=(('CP0001', 'Orbbec Gemini 335L'),), distortion='BROWN_CONRADY', color_format='RGB'):
    E = lambda name, *members: enum.Enum(name, members)
    ob = types.ModuleType('pyorbbecsdk')
    ob.OBLogLevel = E('OBLogLevel', 'WARNING')
    ob.OBSensorType = E('OBSensorType', 'COLOR_SENSOR', 'DEPTH_SENSOR')
    ob.OBStreamType = E('OBStreamType', 'COLOR_STREAM')
    ob.OBAlignMode = E('OBAlignMode', 'DISABLE', 'HW_MODE')
    ob.OBFrameAggregateOutputMode = E('OBFrameAggregateOutputMode', 'FULL_FRAME_REQUIRE')
    fmt = E('OBFormat', 'RGB', 'BGR', 'MJPG', 'Y16')
    model = E('OBCameraDistortionModel', 'BROWN_CONRADY', 'NONE')
    rgb = (np.arange(W*H*3) % 251).astype(np.uint8).reshape(H, W, 3)
    depth = np.full((H, W), 1000, np.uint16)
    state = dict(started=False, stopped=False, log=None, align=None)

    class Profile:
        def __init__(self, w, h, fps, f): self.w, self.h, self.fps, self.f = w, h, fps, f
        def is_video_stream_profile(self): return True
        def as_video_stream_profile(self): return self
        def get_width(self): return self.w
        def get_height(self): return self.h
        def get_fps(self): return self.fps
        def get_format(self): return self.f
        def get_intrinsic(self): return NS(width=self.w, height=self.h, fx=50., fy=50., cx=31.5, cy=23.5)
        def get_distortion(self):
            k = dict(k1=.05, k2=-.01, p1=0., p2=0., k3=0., k4=0., k5=0., k6=0.) if distortion == 'BROWN_CONRADY' else \
                dict(k1=0., k2=0., p1=0., p2=0., k3=0., k4=0., k5=0., k6=0.)
            return NS(model=model[distortion], **k)

    class PList(list):
        def get_count(self): return len(self)
        def get_stream_profile_by_index(self, i): return self[i]

    class VFrame:
        def __init__(self, data, f, scale=None): self.data, self.f, self.scale = data, f, scale
        def get_data(self): return self.data.reshape(-1).view(np.uint8)
        def get_format(self): return self.f
        def get_width(self): return W
        def get_height(self): return H
        def get_depth_scale(self): return self.scale

    class Frameset:
        def get_color_frame(self):
            return VFrame(rgb if color_format == 'RGB' else rgb[:, :, ::-1].copy(), fmt[color_format])
        def get_depth_frame(self): return VFrame(depth, fmt.Y16, 1.0)

    class Pipeline:
        def __init__(self, device): self.device = device
        def get_stream_profile_list(self, sensor):
            if sensor == ob.OBSensorType.COLOR_SENSOR:
                return PList([Profile(W, H, 30, fmt.MJPG), Profile(W, H, 30, fmt[color_format])])
            return PList([Profile(W, H, 30, fmt.Y16)])
        def enable_frame_sync(self): pass
        def start(self, config): state['started'] = True; state['align'] = config.align
        def stop(self): state['stopped'] = True
        def wait_for_frames(self, ms): return Frameset()

    class Config:
        align = None
        def enable_stream(self, p): pass
        def set_align_mode(self, m): self.align = m
        def set_frame_aggregate_output_mode(self, m): pass

    class DeviceList:
        def get_count(self): return len(names)
        def get_device_serial_number_by_index(self, i): return names[i][0]
        def get_device_name_by_index(self, i): return names[i][1]
        def get_device_by_serial_number(self, s): return s

    class Context:
        @staticmethod
        def set_logger_to_file(level, path): state['log'] = path
        def query_devices(self): return DeviceList()

    class AlignFilter:
        def __init__(self, align_to_stream): pass
        def process(self, fs): return fs

    ob.Pipeline, ob.Config, ob.Context, ob.AlignFilter = Pipeline, Config, Context, AlignFilter
    return ob, state, rgb


@pytest.fixture
def sdk(monkeypatch):
    def install(**kw):
        ob, state, rgb = fake_sdk(**kw)
        monkeypatch.setitem(sys.modules, 'pyorbbecsdk', ob)
        monkeypatch.setattr(orbbec, '_context', None)
        return ob, state, rgb
    return install


def test_gemini_frame_undistorted_to_pinhole(sdk, tmp_path):
    ob, state, rgb = sdk()
    cam = devices.camera_class('GEMINI_335L')(log_dir=str(tmp_path/'log'))
    cam.start('', devices.StreamProfile(W, H, 30))
    f = cam.read()
    assert state['started'] and state['log'] == str(tmp_path/'log') and state['align'] == ob.OBAlignMode.DISABLE
    assert f.camera_model == 'GEMINI_335L' and f.serial == 'CP0001' and f.depth_scale_m == pytest.approx(0.001)
    assert f.rgb.shape == (H, W, 3) and f.depth.dtype == np.uint16
    k = f.intrinsics
    assert k['model'] == 'none' and k['coeffs'] == [0.]*5 and k['source_model'] == 'brown_conrady'
    assert k['source_coeffs'][:2] == [.05, -.01] and k['rectification'].startswith('UNDISTORTED')
    assert not np.array_equal(f.rgb, rgb)          # remapped (distortion was not zero)
    cam.stop(); assert state['stopped']


def test_gemini_without_distortion_keeps_image_and_bgr_is_converted(sdk):
    ob, state, rgb = sdk(distortion='NONE', color_format='BGR')
    cam = orbbec.Gemini335LCamera(align='HARDWARE')
    cam.start('CP0001', devices.StreamProfile(W, H, 30))
    f = cam.read()
    assert state['align'] == ob.OBAlignMode.HW_MODE
    assert np.array_equal(f.rgb, rgb) and f.intrinsics['rectification'] == 'SDK_REPORTS_NO_DISTORTION'


def test_gemini_selection_errors(sdk):
    sdk(names=(('A1', 'Orbbec Gemini 335L'), ('B2', 'Orbbec Gemini 335L')))
    with pytest.raises(RuntimeError, match='多台'):
        orbbec.Gemini335LCamera().start('', devices.StreamProfile(W, H, 30))
    sdk(names=(('C3', 'Orbbec Gemini 335Le'),))
    with pytest.raises(RuntimeError, match='未找到'):
        orbbec.Gemini335LCamera().start('', devices.StreamProfile(W, H, 30))
    sdk()
    with pytest.raises(RuntimeError, match='同尺寸'):
        orbbec.Gemini335LCamera().start('', devices.StreamProfile(848, 480, 30))
    with pytest.raises(ValueError):
        devices.camera_class('KINECT')


def test_config_profiles(tmp_path):
    assert app.camera_profiles({})['GEMINI_335L'] == devices.StreamProfile(848, 480, 30)
    old = app.camera_profiles(dict(width=1280, height=720, fps=15))      # the earlier config keys
    assert old['D435I'] == devices.StreamProfile(1280, 720, 15)
    new = app.camera_profiles(dict(profiles={'GEMINI_335L': [1280, 800, 10]}))
    assert new['GEMINI_335L'] == devices.StreamProfile(1280, 800, 10) and new['D435I'] == devices.StreamProfile(640, 480, 30)
    cfg = app.load_config(app.DEFAULT_CONFIG)
    assert cfg['camera']['model'] in devices.CAMERA_MODELS


def test_image_io_non_ascii_path(tmp_path):
    img = (np.arange(30*40*3) % 255).astype(np.uint8).reshape(30, 40, 3)
    path = tmp_path/'标定 会话'/'样本.png'; path.parent.mkdir()
    tc.imwrite(path, img)
    assert np.array_equal(tc.imread(path), img) and tc.imread(tmp_path/'无.png') is None


def test_session_refuses_photos_of_two_cameras(tmp_path):
    board = tc.Board.grid(3, 3, 0.04, 0.01, name='t')
    s = tc.Session.create(tmp_path, 'BOARD_ON_TOOL', board, np.eye(4), 'x'*64, None, basis='test')
    rgb = np.zeros((8, 8, 3), np.uint8); intr = dict(width=8, height=8, fx=5., fy=5., ppx=4., ppy=4.)
    s.add_photo(rgb, None, None, intr, np.zeros(6), dict(camera_serial='A'))
    s.add_photo(rgb, None, None, intr, np.zeros(6), dict(camera_serial='B'))
    with pytest.raises(ValueError, match='CALIBRATION_SESSION_MIXES_CAMERAS:A,B'):
        tc.solve_session(s, lambda q: dict(link_1=np.eye(4), link_6=np.eye(4)))
    data = json.loads((s.folder/'session.json').read_text(encoding='utf-8'))
    assert len(data['photos']) == 2
