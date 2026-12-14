"""One Orbbec Gemini 335L replaces the D435i (user 2026-12-14): the adapter verified on both real cameras
on 2026-12-07 (fake pyorbbecsdk, no device), the camera model selection, the extrinsics bound to the
camera serial and the calibration recording it."""
from dataclasses import replace
from enum import Enum
import json
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.contracts import DeviceTime, Stamp, Source
from unloading_sim.workbench.devices import StreamProfile
from unloading_sim.workbench.orbbec import Gemini335LObserver, distortion_record
from unloading_sim.workbench.reference.camera_geometry import ProjectionInfo, opencv_brown_coefficients
from unloading_sim.workbench.single_carton import camera_model
from test_single_carton_observation import frame


# ------------------------------------------------------------------ fake pyorbbecsdk
class OBFormat(Enum):
    RGB = 1; BGR = 2; YUYV = 3; MJPG = 4; Y16 = 5; Z16 = 6; NV12 = 7


class OBSensorType(Enum):
    COLOR_SENSOR = 1; DEPTH_SENSOR = 2


class OBAlignMode(Enum):
    DISABLE = 0; HW_MODE = 1; SW_MODE = 2


class OBStreamType(Enum):
    COLOR_STREAM = 2; DEPTH_STREAM = 3


class OBFrameAggregateOutputMode(Enum):
    FULL_FRAME_REQUIRE = 0


class OBCameraDistortionModel(Enum):
    NONE = 0; MODIFIED_BROWN_CONRADY = 1; INVERSE_BROWN_CONRADY = 2; BROWN_CONRADY = 3; BROWN_CONRADY_K6 = 4; KANNALA_BRANDT4 = 5


def distortion(model='BROWN_CONRADY', **values):
    d = dict(k1=0., k2=0., k3=0., k4=0., k5=0., k6=0., p1=0., p2=0.)
    d.update(values)
    return SimpleNamespace(model=OBCameraDistortionModel[model], **d)


class Profile:
    def __init__(self, w, h, fmt, fps=30, dist=None):
        self.w, self.h, self.fmt, self.fps = w, h, fmt, fps
        self.dist = dist or distortion()
    def is_video_stream_profile(self): return True
    def as_video_stream_profile(self): return self
    def get_width(self): return self.w
    def get_height(self): return self.h
    def get_fps(self): return self.fps
    def get_format(self): return self.fmt
    def get_intrinsic(self):
        return SimpleNamespace(fx=600., fy=601., cx=self.w / 2 - .5, cy=self.h / 2 + .25, width=self.w, height=self.h)
    def get_distortion(self): return self.dist


class ProfileList:
    def __init__(self, items): self.items = items
    def get_count(self): return len(self.items)
    def get_stream_profile_by_index(self, i): return self.items[i]


class VideoFrame:
    def __init__(self, data, w, h, fmt, index=0, ts_us=0, scale=1.):
        self.data, self.w, self.h, self.fmt = np.asarray(data, np.uint8).reshape(-1), w, h, fmt
        self.index, self.ts_us, self.scale = index, ts_us, scale
    def get_data(self): return self.data.copy()
    def get_width(self): return self.w
    def get_height(self): return self.h
    def get_format(self): return self.fmt
    def get_index(self): return self.index
    def get_timestamp_us(self): return self.ts_us
    def get_depth_scale(self): return self.scale


class FrameSet:
    def __init__(self, color, depth): self.color, self.depth = color, depth
    def get_color_frame(self): return self.color
    def get_depth_frame(self): return self.depth


class Pipeline:
    def __init__(self, device):
        self.device = device; self.started = None; self.sync = False; self.stopped = 0
    def get_stream_profile_list(self, sensor):
        return ProfileList(self.device.color if sensor is OBSensorType.COLOR_SENSOR else self.device.depth)
    def enable_frame_sync(self): self.sync = True
    def start(self, config): self.started = config
    def stop(self): self.stopped += 1
    def wait_for_frames(self, timeout):
        return self.device.next_frames()


class Config:
    def __init__(self): self.streams = []; self.align = None; self.aggregate = None
    def enable_stream(self, p): self.streams.append(p)
    def set_align_mode(self, m): self.align = m
    def set_frame_aggregate_output_mode(self, m): self.aggregate = m


class AlignFilter:
    def __init__(self, align_to_stream): self.target = align_to_stream; self.calls = 0
    def process(self, frames):
        self.calls += 1
        return frames            # the fake depth is already at colour size


class FakeDevice:
    def __init__(self, serial, name='Orbbec Gemini 335L', color=None, depth=None, frames=None):
        self.serial, self.name = serial, name
        self.color = color if color is not None else [Profile(848, 480, OBFormat.MJPG), Profile(848, 480, OBFormat.RGB),
                                                       Profile(1280, 800, OBFormat.RGB)]
        self.depth = depth if depth is not None else [Profile(848, 480, OBFormat.Y16), Profile(640, 400, OBFormat.Y16)]
        self.frames = list(frames or [])
    def get_device_info(self):
        return SimpleNamespace(get_connection_type=lambda: 'USB3.2', get_firmware_version=lambda: '1.6.00')
    def next_frames(self):
        return self.frames.pop(0) if self.frames else None


class DeviceList:
    def __init__(self, devices): self.devices = devices
    def get_count(self): return len(self.devices)
    def get_device_name_by_index(self, i): return self.devices[i].name
    def get_device_serial_number_by_index(self, i): return self.devices[i].serial
    def get_device_by_serial_number(self, serial): return next(d for d in self.devices if d.serial == serial)


class OBLogLevel(Enum):
    WARNING = 2


def fake_sdk(devices, log_calls=None):
    context = SimpleNamespace(query_devices=lambda: DeviceList(devices))
    class Context:
        def __new__(cls): return context
        @staticmethod
        def set_logger_to_file(level, path):
            if log_calls is not None: log_calls.append((level, path))
    return SimpleNamespace(Context=Context, OBLogLevel=OBLogLevel, Pipeline=Pipeline, Config=Config, AlignFilter=AlignFilter,
                           OBSensorType=OBSensorType, OBAlignMode=OBAlignMode, OBStreamType=OBStreamType,
                           OBFrameAggregateOutputMode=OBFrameAggregateOutputMode)


@pytest.fixture(autouse=True)
def fresh_context(monkeypatch):
    from unloading_sim.workbench import orbbec
    monkeypatch.setattr(orbbec, '_context', None)


def rgbd_frames(w=848, h=480, color_format=OBFormat.RGB, index=(5, 6), ts=(1_000_000, 1_000_400), scale=1.):
    rgb = np.zeros((h, w, 3), np.uint8); rgb[..., 0] = 200; rgb[..., 1] = 10; rgb[..., 2] = 50
    data = rgb if color_format is OBFormat.RGB else rgb[..., ::-1]
    depth = (np.arange(w * h, dtype=np.uint32) % 3000 + 400).astype('<u2').reshape(h, w)
    return FrameSet(VideoFrame(data, w, h, color_format, index[0], ts[0]),
                    VideoFrame(depth.view(np.uint8), w, h, OBFormat.Y16, index[1], ts[1], scale)), rgb, depth


# ------------------------------------------------------------------ adapter
def test_two_identical_cameras_need_a_serial_and_variants_are_not_matched():
    devices = [FakeDevice('CP0001'), FakeDevice('CP0002'), FakeDevice('CP0003', 'Orbbec Gemini 335Le'),
               FakeDevice('CP0004', 'Orbbec Gemini 335Lg')]
    cam = Gemini335LObserver(fake_sdk(devices))
    with pytest.raises(RuntimeError, match='必须配置序列号：CP0001, CP0002$'):
        cam.connect('')
    with pytest.raises(RuntimeError, match='序列号不匹配'):
        cam.connect('CP0003')
    assert not cam.connected
    profiles = cam.connect('CP0002')
    assert cam.connected and cam.serial == 'CP0002' and cam.usb_type == 'USB3.2' and cam.firmware == '1.6.00'
    # Same-size colour/depth pairs only: 1280x800 colour has no depth partner, 640x400 depth no colour.
    assert profiles == (StreamProfile(848, 480, 30),)
    with pytest.raises(ValueError):
        cam.start(StreamProfile(640, 480, 30))


def test_sdk_log_goes_to_the_given_directory_before_the_context_exists(tmp_path):
    calls = []
    cam = Gemini335LObserver(fake_sdk([FakeDevice('CP0001')], calls), log_dir=tmp_path / 'orbbec_sdk_log')
    cam.connect('CP0001')
    assert calls == [(OBLogLevel.WARNING, str(tmp_path / 'orbbec_sdk_log'))] and (tmp_path / 'orbbec_sdk_log').is_dir()
    cam.disconnect(); cam.connect('CP0001')
    assert len(calls) == 1                     # one process context


def test_read_returns_rgb_aligned_depth_in_metres_with_colour_intrinsics_and_raw_clocks():
    frames, rgb, depth = rgbd_frames()
    dev = FakeDevice('CP0001', frames=[frames])
    cam = Gemini335LObserver(fake_sdk([dev]), undistort='NONE')
    cam.connect('CP0001'); cam.start(StreamProfile(848, 480, 30))
    config = cam._pipeline.started
    assert [p.fmt for p in config.streams] == [OBFormat.RGB, OBFormat.Y16]   # uncompressed colour preferred over MJPG
    assert config.align is OBAlignMode.DISABLE and cam._align.target is OBStreamType.COLOR_STREAM
    assert config.aggregate is OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE and cam._pipeline.sync
    f = cam.read()
    assert np.array_equal(f.rgb, rgb) and np.array_equal(f.depth, depth) and f.depth.dtype == np.uint16
    assert f.depth_scale_m == pytest.approx(.001)
    assert (f.rgb_number, f.depth_number) == (5, 6)
    assert f.rgb_device_time == DeviceTime(1000., 'ORBBEC_DEVICE_TIMESTAMP_US')
    assert f.depth_device_time == DeviceTime(1000.4, 'ORBBEC_DEVICE_TIMESTAMP_US')
    assert f.device_id == 'CP0001' and f.frame_id == 'camera_optical' and f.aligned_to == 'color'
    k = f.intrinsics
    assert (k['width'], k['height'], k['fx'], k['fy'], k['ppx'], k['ppy']) == (848, 480, 600., 601., 423.5, 240.25)
    assert k['model'] == 'brown_conrady' and k['coeffs'] == [0.] * 5
    assert f.stream['camera_model'] == 'GEMINI_335L' and f.stream['alignment'] == 'SDK_ALIGN_FILTER_TO_COLOR'
    assert f.stream['color_capture_format'] == 'RGB' and f.stream['depth_format'] == 'Y16' and f.stream['undistort'] == 'NONE'


@pytest.mark.parametrize('fmt', [OBFormat.BGR, OBFormat.YUYV])
def test_bgr_and_yuyv_colour_become_rgb(fmt):
    w, h = 8, 4
    rgb = np.zeros((h, w, 3), np.uint8); rgb[..., 0] = 180; rgb[..., 1] = 60; rgb[..., 2] = 20
    if fmt is OBFormat.BGR:
        data = rgb[..., ::-1]
    else:
        import cv2
        data = cv2.cvtColor(rgb, cv2.COLOR_RGB2YUV_YUYV) if hasattr(cv2, 'COLOR_RGB2YUV_YUYV') else None
        if data is None:
            yuv = cv2.cvtColor(rgb, cv2.COLOR_RGB2YUV)
            data = np.zeros((h, w, 2), np.uint8); data[..., 0] = yuv[..., 0]
            data[:, 0::2, 1] = yuv[:, 0::2, 1]; data[:, 1::2, 1] = yuv[:, 1::2, 2]
    depth = np.full((h, w), 1000, '<u2')
    frames = FrameSet(VideoFrame(data, w, h, fmt, 1, 10), VideoFrame(depth.view(np.uint8), w, h, OBFormat.Y16, 1, 10))
    dev = FakeDevice('CP0001', color=[Profile(w, h, fmt)], depth=[Profile(w, h, OBFormat.Y16)], frames=[frames])
    cam = Gemini335LObserver(fake_sdk([dev]), undistort='NONE'); cam.connect(''); cam.start(StreamProfile(w, h, 30))
    out = cam.read().rgb.astype(int)
    assert np.abs(out - rgb.astype(int)).max() <= 3


def test_capture_failure_disconnects_with_original_reason():
    dev = FakeDevice('CP0001', frames=[])
    cam = Gemini335LObserver(fake_sdk([dev]), undistort='NONE'); cam.connect('CP0001'); cam.start(StreamProfile(848, 480, 30))
    with pytest.raises(RuntimeError, match=r'GEMINI335L_CAPTURE_FAILED: CP0001 · USB3.2 · 848×480@30fps；RuntimeError: No RGB-D frameset'):
        cam.read()
    assert not cam.connected and not cam.streaming


def test_truncated_buffers_are_refused_not_resized():
    frames, _, _ = rgbd_frames()
    frames.color.data = frames.color.data[:-3]
    dev = FakeDevice('CP0001', frames=[frames])
    cam = Gemini335LObserver(fake_sdk([dev]), undistort='NONE'); cam.connect(''); cam.start(StreamProfile(848, 480, 30))
    with pytest.raises(RuntimeError, match='Colour buffer'):
        cam.read()


def test_distortion_is_passed_by_name_in_opencv_order():
    d = distortion(k1=.1, k2=-.2, k3=.03, p1=.001, p2=-.002)
    assert distortion_record(d) == ('brown_conrady', [.1, -.2, .001, -.002, .03])
    d = distortion('BROWN_CONRADY_K6', k1=.1, k2=-.2, k3=.03, k4=.4, k5=.5, k6=.6, p1=.001, p2=-.002)
    assert distortion_record(d) == ('brown_conrady', [.1, -.2, .001, -.002, .03, .4, .5, .6])
    assert distortion_record(distortion('NONE')) == ('none', [0.] * 5)
    model, coeffs = distortion_record(distortion('KANNALA_BRANDT4', k1=.1))
    with pytest.raises(ValueError):          # never a silent zero for a model Brown cannot represent
        opencv_brown_coefficients(ProjectionInfo('realsense', 8, 4, 1, 1, 1, 1, distortion=tuple(coeffs), distortion_model=model))


def test_pinhole_remap_makes_the_frame_distortion_free_without_blending_depth():
    frames, rgb, depth = rgbd_frames()
    dist = distortion(k1=.12, k2=-.05, p1=.001, p2=.0005, k3=.01)
    dev = FakeDevice('CP0001', color=[Profile(848, 480, OBFormat.RGB, dist=dist)], frames=[frames])
    cam = Gemini335LObserver(fake_sdk([dev]), undistort='PINHOLE_REMAP'); cam.connect(''); cam.start(StreamProfile(848, 480, 30))
    f = cam.read()
    k = f.intrinsics
    assert k['model'] == k['color_model'] == 'none' and k['coeffs'] == [0.] * 5
    assert k['source_model'] == 'brown_conrady' and k['source_coeffs'] == [.12, -.05, .001, .0005, .01]
    assert k['rectification'] == 'UNDISTORTED_TO_SAME_K_COLOR_BILINEAR_DEPTH_NEAREST'
    assert opencv_brown_coefficients(ProjectionInfo('realsense', 848, 480, 1, 1, 1, 1, distortion=tuple(k['coeffs']),
                                                    distortion_model=k['model'])) == (0.,) * 5
    # Nearest-neighbour depth: every output value is an input value (or 0 outside the image).
    assert set(np.unique(f.depth)) <= set(np.unique(depth)) | {0}
    assert not np.array_equal(f.depth, depth)
    # Identity when the SDK reports no distortion (a new fake SDK: drop the shared context).
    from unloading_sim.workbench import orbbec
    orbbec._context = None
    frames, rgb, depth = rgbd_frames()
    dev = FakeDevice('CP0002', color=[Profile(848, 480, OBFormat.RGB, dist=distortion('NONE'))], frames=[frames])
    cam = Gemini335LObserver(fake_sdk([dev]), undistort='PINHOLE_REMAP'); cam.connect(''); cam.start(StreamProfile(848, 480, 30))
    f = cam.read()
    assert np.array_equal(f.depth, depth) and np.array_equal(f.rgb, rgb)
    assert f.intrinsics['rectification'] == 'SDK_REPORTS_NO_DISTORTION'


def test_unrepresentable_distortion_refused_at_start_when_undistorting():
    dev = FakeDevice('CP0001', color=[Profile(848, 480, OBFormat.RGB, dist=distortion('KANNALA_BRANDT4', k1=.1))])
    cam = Gemini335LObserver(fake_sdk([dev]), undistort='PINHOLE_REMAP'); cam.connect('')
    with pytest.raises(ValueError, match='cannot be undistorted'):
        cam.start(StreamProfile(848, 480, 30))
    assert not cam.streaming


# ------------------------------------------------------------------ configuration

# --- camera model selection ------------------------------------------------------------

def gemini_config(tmp_path, **camera):
    ext = tmp_path / 'extrinsics.json'
    ext.write_text(json.dumps(dict(status='SOLVED', camera_serial='CP2AA630010R')))
    cam = dict(model='GEMINI_335L', serial='CP2AA630010R', width=848, height=480, fps=30, align='SOFTWARE',
               undistort='PINHOLE_REMAP', basis='user 2026-12-14')
    cam.update(camera)
    return dict(camera=cam, camera_extrinsics=str(ext), record_root=str(tmp_path / 'records'))


def test_absent_model_is_the_unchanged_d435i():
    from unloading_sim.workbench.devices import D435iObserver
    c = dict(camera=dict(serial='', width=640, height=480, fps=30), camera_extrinsics='x.json')
    assert camera_model.model(c) == 'D435I' and camera_model.issues(c) == [] and camera_model.display_name(c) == 'D435i'
    assert type(camera_model.make_observer(c)) is D435iObserver


def test_gemini_configuration_and_each_rejected_value(tmp_path):
    c = gemini_config(tmp_path)
    assert camera_model.issues(c) == [] and camera_model.display_name(c) == 'Gemini 335L'
    observer = camera_model.make_observer(c)
    assert type(observer) is Gemini335LObserver and observer.undistort == 'PINHOLE_REMAP' and observer.align == 'SOFTWARE'
    for change, key in ((dict(model='GEMINI'), 'camera.model'), (dict(serial=''), 'camera.serial'),
                        (dict(width=848.0), 'camera.width'), (dict(align='X'), 'camera.align'),
                        (dict(undistort=None), 'camera.undistort'), (dict(basis=' '), 'camera.basis')):
        assert any(e.startswith(key) for e in camera_model.issues(gemini_config(tmp_path, **change))), change


def test_extrinsics_must_be_solved_from_this_gemini(tmp_path):
    c = gemini_config(tmp_path)
    Path(c['camera_extrinsics']).write_text(json.dumps(dict(status='SOLVED')))        # e.g. the D435i calibration
    (error,) = camera_model.issues(c)
    assert error.startswith('camera_extrinsics') and '缺失' in error and 'CP2AA630010R' in error
    c = gemini_config(tmp_path, serial='CP2AA63000NG')
    assert any('记录的序列号 CP2AA630010R，配置 CP2AA63000NG' in e for e in camera_model.issues(c))


def test_field_config_check_includes_the_camera_model(tmp_path):
    from unloading_sim.workbench.single_carton import config as cfg
    import inspect
    assert 'camera_model_issues' in inspect.getsource(cfg.issues)


def test_entries_build_the_configured_camera():
    import inspect
    from unloading_sim.workbench.single_carton import ui as single_ui
    from unloading_sim.workbench.continuous import ui as continuous_ui
    for module in (single_ui, continuous_ui):
        source = inspect.getsource(module.main)
        assert 'camera_model.make_observer(config)' in source and 'D435iObserver()' not in source


def test_display_name_follows_the_device():
    from unloading_sim.workbench.single_carton.live import camera_display_name, connection_error
    assert camera_display_name(Gemini335LObserver(ob=fake_sdk([]))) == 'Gemini 335L'
    assert camera_display_name(object()) == 'D435i'
    assert connection_error('GEMINI335L_CAPTURE_FAILED: x').startswith('Gemini 335L 已识别')


def test_calibration_records_the_camera_serial_and_refuses_mixed_sessions(tmp_path):
    from unloading_sim.workbench.single_carton import tcp_calibration as tc
    from unloading_sim.workbench.ui import URDF_SHA
    from test_tcp_camera_calibration_20261127 import hand_eye_samples, K
    board = tc.Board.grid(4, 5, .06, .015)
    samples, A = hand_eye_samples(board, n=10, seed=2)
    tool = tc.rigid(tc.from_rotvec([0, 0, .3]), [0, 0, .14])
    intr = dict(width=640, height=480, fx=K[0, 0], fy=K[1, 1], ppx=K[0, 2], ppy=K[1, 2], coeffs=[0.] * 5)
    frames = lambda q: dict(link_1=np.eye(4), link_6=A[int(q[0])] @ tc.inv(tool))
    def session(folder, serials):
        folder.mkdir()
        s = tc.Session.create(folder, 'BOARD_ON_TOOL', board, tool, URDF_SHA, basis='SYNTHETIC')
        for sample, serial in zip(samples, serials):
            s.add_photo(sample['rgb'], None, .001, intr, sample['q'], dict(rule='SYNTHETIC', camera_serial=serial))
        return tc.Session.load(s.folder)
    path, report = tc.solve_session(session(tmp_path / 'one', ['CP0002'] * 10), frames)
    assert report['passed'] and json.loads(path.read_text())['camera_serial'] == 'CP0002'
    with pytest.raises(ValueError, match='CALIBRATION_SESSION_MIXES_CAMERAS:CP0001,CP0002'):
        tc.solve_session(session(tmp_path / 'mixed', ['CP0002'] * 9 + ['CP0001']), frames)




def test_written_config_takes_the_serial_of_the_solved_gemini(tmp_path):
    """User 2026-12-14 "标定要重新做": the panel's "写入配置" copy is complete for a Gemini (extrinsics and serial)."""
    from unloading_sim.workbench.single_carton import tcp_calibration as tc
    ext = tmp_path / 'extrinsics.json'
    ext.write_text(json.dumps(dict(schema=tc.SCHEMA, status=tc.STATUS_PASS, method='TIP_TOUCH',
                                   observation_fingerprint='f' * 64, camera_serial='CP2AA63000NG')))
    def run(camera, name):
        cfg = tmp_path / f'{name}.json'
        cfg.write_text(json.dumps(dict(camera=camera, camera_extrinsics='', other=1)))
        out = tc.field_config_with(cfg, ext, tmp_path / f'{name}.calib.json')
        return json.loads(Path(out).read_text())
    gem = dict(model='GEMINI_335L', serial='', width=848, height=480, fps=30)
    got = run(gem, 'empty')
    assert got['camera'] == dict(gem, serial='CP2AA63000NG') and got['camera_extrinsics'] == str(ext.resolve()) and got['other'] == 1
    assert run(dict(gem, serial='CP2AA63000NG'), 'same')['camera']['serial'] == 'CP2AA63000NG'
    with pytest.raises(ValueError, match='CALIBRATION_CAMERA_SERIAL_DIFFERS_FROM_CONFIG'):
        run(dict(gem, serial='CP2AA630010R'), 'other')
    d435 = dict(serial='', width=640, height=480, fps=30)
    assert run(d435, 'd435i')['camera'] == d435                     # D435i configuration unchanged
    ext.write_text(json.dumps(dict(schema=tc.SCHEMA, status=tc.STATUS_PASS, method='TIP_TOUCH', observation_fingerprint='f' * 64)))
    with pytest.raises(ValueError, match='CALIBRATION_RESULT_HAS_NO_CAMERA_SERIAL'):
        run(gem, 'noserial')
    assert run(d435, 'd435i_noserial')['camera'] == d435


def test_device_file_never_replaces_the_configured_gemini_serial(tmp_path):
    """stage1.local.json carries camera_serial '' in the field: it overrode the configured serial on load."""
    from unloading_sim.workbench.single_carton.config import load
    import shutil
    base = json.loads(Path('outputs/workbench/single_carton.field_obsR_20261214_eight_nostop_gemini335l.json').read_text()) \
        if Path('outputs/workbench/single_carton.field_obsR_20261214_eight_nostop_gemini335l.json').is_file() else None
    if base is None:
        pytest.skip('field variant not generated in this tree')
    def run(camera, device_serial):
        dev = tmp_path / 'device.json'; dev.write_text(json.dumps(dict(camera_serial=device_serial)))
        cfg = tmp_path / 'c.json'; cfg.write_text(json.dumps(dict(base, camera=camera, device_config=str(dev))))
        return load(cfg)['camera']['serial']
    gem = dict(base['camera'])
    assert run(dict(gem, serial='CP2AA63000NG'), '') == 'CP2AA63000NG'
    assert run(dict(gem, serial='CP2AA63000NG'), 'CP2AA630010R') == 'CP2AA63000NG'
    assert run(dict(gem, serial=''), 'CP2AA630010R') == 'CP2AA630010R'
    assert run(dict(width=640, height=480, fps=30, serial='X'), '') == ''          # D435i: unchanged (device file wins)


def test_saved_boards_are_listed_without_the_file_dialog(tmp_path):
    from unloading_sim.workbench.single_carton.calibration_panel import saved_boards
    from unloading_sim.workbench.single_carton import tcp_calibration as tc
    grid = tc.Board.grid(5, 5, .08, .024, border_bits=2, name='g')
    layout = [[t] for t in sorted(grid.corners)]
    field = dict(board_type='aprilgrid', dictionary='DICT_APRILTAG_36h11', marker_border_bits=2, marker_m=.08, marker_gap_m=.024,
                 marker_layout=layout, marker_corners_m=[np.asarray(grid.corners[t]).tolist() for t in sorted(grid.corners)],
                 name='现场 AprilGrid 5×5 · 36h11 · 80 mm · 间隙 24 mm')
    (tmp_path / '现场AprilGrid.json').write_text(json.dumps(field, ensure_ascii=False), encoding='utf-8')
    (tmp_path / 'broken.json').write_text('{')
    boards = saved_boards(tmp_path)
    assert list(boards) == ['现场 AprilGrid 5×5 · 36h11 · 80 mm · 间隙 24 mm'] and len(boards[field['name']].corners) == 25
    assert saved_boards(tmp_path, exclude={field['name']: None}) == {} and saved_boards(tmp_path / 'missing') == {}


# --- collision model: the camera body becomes the Gemini 335L box -----------------------

def test_camera_body_replace_box_rule_and_attachments(tmp_path, monkeypatch):
    from unloading_sim.eco65 import layout_installation as li
    T_mast_optical = np.eye(4)                       # optical frame = mast frame for the check
    T_mast_cad = np.eye(4); T_mast_cad[:3, 3] = [0.01, 0.0, 0.0]
    parts = [dict(id='camera_part_001', bounds_m=[[-0.06, -0.019, -0.0676], [0.023, 0.023, -0.01]]),
             dict(id='camera_part_002', bounds_m=[[-0.02, -0.01, -0.01], [0.0, 0.01, 0.0]])]
    rows = [dict(id='eco65_mast_mast_part_001', role='permanent_mast', parent_link='link_1'),
            dict(id='eco65_camera_camera_part_001', role='permanent_camera', parent_link='link_1'),
            dict(id='eco65_camera_camera_part_002', role='permanent_camera', parent_link='link_1'),
            dict(id='eco65_camera_pitch_saddle', role='permanent_camera_adapter', parent_link='link_1')]
    scene = dict(scene_fingerprint='x', mast=dict(T_link1_mast=np.eye(4).tolist()), moving_attachments=rows,
                 permanent_camera=dict(parts=parts, T_mast_CAD=T_mast_cad.tolist(), T_mast_optical=T_mast_optical.tolist(),
                                       pitch_adapter=[], mount={}, calibration={}))
    monkeypatch.setattr(li, 'installation_fingerprint', lambda camera: 'f')
    config = dict(schema=li.CAMERA_BODY_SCHEMA, model='GEMINI_335L', size_m=[0.124, 0.029, 0.027], margin_m=0.01,
                  basis='test', enable_hardware=False)
    out, assets = li.apply_camera_body_replace(scene, config, tmp_path / 'body', root=tmp_path)
    ids = [r['id'] for r in out['moving_attachments']]
    assert ids == ['eco65_mast_mast_part_001', 'eco65_camera_camera_body_gemini_335l', 'eco65_camera_pitch_saddle']
    body = out['permanent_camera']['body_replace']
    old = np.array(body['old_body_optical_bounds_m']); new = np.array(body['new_body_optical_bounds_m'])
    # old body in the optical frame: CAD shifted +0.01 along x
    assert np.allclose(old, [[-0.05, -0.019, -0.0676], [0.033, 0.023, 0.0]])
    centre = (old[0, 0] + old[1, 0]) / 2
    assert np.allclose(new[:, 0], [centre - 0.062 - 0.01, centre + 0.062 + 0.01])          # Gemini wider, old centre
    assert np.allclose(new[:, 1], [-0.019 - 0.01, 0.023 + 0.01])                           # old body taller: old range
    assert np.allclose(new[:, 2], [-0.0676 - 0.01, 0.0 + 0.01])                            # old body deeper: old range
    narrow = dict(config, size_m=[0.05, 0.06, 0.09])                                        # new camera bigger on y / z
    out2, _ = li.apply_camera_body_replace(scene, narrow, tmp_path / 'narrow', root=tmp_path)
    new2 = np.array(out2['permanent_camera']['body_replace']['new_body_optical_bounds_m'])
    assert np.allclose(new2, [[-0.05 - 0.01, 0.023 - 0.06 - 0.01, 0.0 - 0.09 - 0.01], [0.033 + 0.01, 0.023 + 0.01, 0.0 + 0.01]])
    import trimesh
    mesh = trimesh.load(tmp_path / out['moving_attachments'][1]['mesh'], force='mesh')
    to_optical = np.linalg.inv(T_mast_optical) @ T_mast_cad
    v = mesh.vertices @ to_optical[:3, :3].T + to_optical[:3, 3]
    assert np.allclose(v.min(0), new[0]) and np.allclose(v.max(0), new[1])
    part, = out['permanent_camera']['parts']
    assert part['collision'] == out['moving_attachments'][1]['mesh'] == list(assets)[0]
    with pytest.raises(ValueError, match='CAMERA_BODY_ALREADY_REPLACED'):
        li.apply_camera_body_replace(out, config, tmp_path / 'again', root=tmp_path)
    with pytest.raises(ValueError, match='CAMERA_BODY_CONFIG_INVALID'):
        li.apply_camera_body_replace(scene, dict(config, margin_m=0.05), tmp_path / 'bad', root=tmp_path)
