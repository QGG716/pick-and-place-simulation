"""Dual Gemini 335L, step 1 (user decisions 2026-12-06). Fake SDK / fake devices only:
no camera, robot, serial port or valve is ever opened."""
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
from unloading_sim.workbench.single_carton import cameras as rig
from test_single_carton_observation import frame
from test_single_carton_live import Device, until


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
def rig_config(tmp_path, **changes):
    ext = tmp_path / 'lower_extrinsics.json'; ext.write_text(json.dumps(dict(camera_serial='CP0002')))
    primary = tmp_path / 'upper_extrinsics.json'; primary.write_text(json.dumps(dict(camera_serial='CP0001')))
    devices = [dict(id='upper', model='GEMINI_335L', position='UPPER', serial='CP0001', width=848, height=480, fps=30,
                    align='SOFTWARE', undistort='PINHOLE_REMAP'),
               dict(id='lower', model='GEMINI_335L', position='LOWER', serial='CP0002', width=848, height=480, fps=30,
                    align='SOFTWARE', undistort='PINHOLE_REMAP', camera_extrinsics=str(ext))]
    spec = dict(mode='DUAL_GEMINI_335L', basis='user 2026-12-06', perception='PRIMARY_ONLY', primary='upper', devices=devices)
    spec.update(changes)
    return dict(cameras=spec, camera=dict(serial='', width=640, height=480, fps=30), camera_extrinsics=str(primary))


def test_legacy_single_camera_has_no_rig_and_no_issues():
    assert rig.issues({}) == [] and rig.rig({}) is None and rig.secondary_devices({}) == []
    c = dict(camera=dict(serial='x', width=640, height=480, fps=30))
    assert rig.apply_on_load(c, '.', None) == [] and c['camera']['serial'] == 'x'


def test_valid_rig_and_each_rejected_variant(tmp_path):
    assert rig.issues(rig_config(tmp_path)) == []
    def bad(mutate):
        c = rig_config(tmp_path); mutate(c['cameras']); return rig.issues(c)
    assert any('serial' in e for e in bad(lambda s: s['devices'][1].update(serial='')))
    assert any('序列号不得相同' in e for e in bad(lambda s: s['devices'][1].update(serial='CP0001')))
    assert any('UPPER、一台 LOWER' in e for e in bad(lambda s: s['devices'][1].update(position='UPPER')))
    assert any('顶层 camera_extrinsics' in e for e in bad(lambda s: s['devices'][0].update(camera_extrinsics='x.json')))
    assert any('副相机的 link_1 外参' in e for e in bad(lambda s: s['devices'][1].pop('camera_extrinsics')))
    assert any('文件不存在' in e for e in bad(lambda s: s['devices'][1].update(camera_extrinsics=str(tmp_path / 'none.json'))))
    assert any('PRIMARY_ONLY' in e for e in bad(lambda s: s.update(perception='OVERLAP_FUSION')))
    assert any('undistort' in e for e in bad(lambda s: s['devices'][0].pop('undistort')))
    assert any('恰好两台' in e for e in bad(lambda s: s['devices'].pop()))
    assert any('cameras.primary' in e for e in bad(lambda s: s.update(primary='middle')))
    assert any('basis' in e for e in bad(lambda s: s.update(basis=' ')))


def test_extrinsics_must_be_solved_from_that_cameras_photos(tmp_path):
    c = rig_config(tmp_path)
    Path(c['camera_extrinsics']).write_text(json.dumps(dict(status='SOLVED')))      # e.g. the old D435i file
    errors = rig.issues(c)
    assert len(errors) == 1 and '不是这台相机标定的' in errors[0] and '缺失' in errors[0] and 'CP0001' in errors[0]
    c = rig_config(tmp_path); c['cameras']['devices'][1]['serial'] = 'CP0009'
    assert any('记录的序列号 CP0002，配置 CP0009' in e for e in rig.issues(c))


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


def test_load_derives_primary_camera_and_applies_device_file_serials(tmp_path):
    c = rig_config(tmp_path)
    c['cameras']['devices'][1]['camera_extrinsics'] = 'lower_extrinsics.json'
    paths = rig.apply_on_load(c, tmp_path, dict(camera_serials=dict(upper='SN-U', lower='SN-L')))
    assert paths == [str((tmp_path / 'lower_extrinsics.json').resolve())]
    assert c['camera'] == dict(serial='SN-U', width=848, height=480, fps=30)
    assert [d['serial'] for d in c['cameras']['devices']] == ['SN-U', 'SN-L']
    assert rig.worker_name(rig.secondary_devices(c)[0]) == 'camera:lower'
    assert rig.label(rig.primary_device(c)) == '上相机'


def test_field_config_with_writes_only_the_named_further_camera(tmp_path):
    from unloading_sim.workbench.single_carton import tcp_calibration as tc
    cfg = tmp_path / 'field.json'; raw = rig_config(tmp_path); raw['camera_extrinsics'] = 'primary.json'
    cfg.write_text(json.dumps(raw))
    ext = tmp_path / 'new.json'
    ext.write_text(json.dumps(dict(status=tc.STATUS_PASS, schema=tc.SCHEMA, method='TIP_TOUCH', observation_fingerprint='ab' * 32)))
    out = tc.field_config_with(cfg, ext, tmp_path / 'out.json', camera_id='lower')
    new = json.loads(out.read_text())
    assert new['camera_extrinsics'] == 'primary.json'
    assert new['cameras']['devices'][1]['camera_extrinsics'] == str(ext.resolve())
    assert 'previous file' in new['cameras']['devices'][1]['camera_extrinsics_basis']
    with pytest.raises(ValueError, match='NOT_A_FURTHER_RIG_CAMERA'):
        tc.field_config_with(cfg, ext, tmp_path / 'out2.json', camera_id='upper')


# ------------------------------------------------------------------ backend supervision
class FakeCamera:
    connected = False; streaming = False; usb_type = 'USB3.2'; DISPLAY_NAME = 'Gemini 335L'
    def __init__(self, serial):
        self.serial = serial; self.calls = []; self.number = 0
    def connect(self, serial): self.calls.append(('connect', serial)); self.connected = True; return (StreamProfile(848, 480, 30),)
    def start(self, p): self.calls.append(('start', p)); self.streaming = True
    def stop(self): self.streaming = False
    def disconnect(self): self.connected = False; self.streaming = False
    def read(self):
        time.sleep(.02); self.number += 1
        return replace(frame(), observation_id=f'{self.serial}-{self.number}', device_id=self.serial,
                       rgb_number=self.number, depth_number=self.number, stamp=Stamp.receive())


def test_rig_backend_supervises_both_cameras_and_aggregates_state():
    from unloading_sim.workbench.single_carton.live import SingleBackend
    upper, lower = FakeCamera('CP0001'), FakeCamera('CP0002')
    b = SingleBackend(upper, Device(), Device(), None, extra_cameras=dict(lower=lower),
                      camera_labels={'camera': '上相机', 'camera:lower': '下相机'})
    b.auto_profiles['camera:lower'] = StreamProfile(848, 480, 30); b.auto_profile = StreamProfile(848, 480, 30)
    b.start_observation(SimpleNamespace(invalidate=lambda g: None, start=lambda: None, offer=lambda *a: None,
                                        close=lambda: None))
    try:
        assert b.camera_workers() == ('camera', 'camera:lower')
        b.command('camera', 'connect', 'CP0001')
        until(lambda: b.worker_state('camera') == '数据有效')
        assert b.device_state('camera') == '下相机：已断开'          # the rig is valid only with every camera
        b.command('camera:lower', 'connect', 'CP0002')
        until(lambda: b.device_state('camera') == '数据有效')
        assert lower.calls == [('connect', 'CP0002'), ('start', StreamProfile(848, 480, 30))]
        assert b.endpoints['camera:lower'] == 'Gemini 335L CP0002 · USB3.2'
        assert b.frames['lower'].device_id == 'CP0002' and b.frame.device_id == 'CP0001'
        generation = b.observation_generation
        b.invalidate_device('camera:lower')
        assert b.frames == {} and b.frame is None and b.observation_generation > generation
    finally:
        b.close()


# ------------------------------------------------------------------ freeze + records
def freeze_case(monkeypatch, frames):
    from unloading_sim.workbench.single_carton import perception
    class Clock:
        t = 10.
        def __call__(self): return self.t
        def sleep(self, s): self.t += s
    clock = Clock()
    def stamped(f):
        return replace(f, stamp=replace(Stamp.receive(), received_monotonic_ns=int((clock() - .007) * 1e9)))
    class Backend:
        observation_generation = 7
        camera_labels = {'camera:lower': '下相机'}
        secondary_calibrations = dict(lower=SimpleNamespace(parent_frame='link_1', name='lower'))
        def sample_state(self, *args): return 'LIVE_VALID'
        @property
        def frame(self): return stamped(frame())
        @property
        def frames(self): return {k: stamped(v) for k, v in frames().items()}
    class Service:
        def snapshot(self):
            clock.sleep(.002)
            return dict(source='LIVE', q=[(clock() - 10) * .0001] * 6, received_s=clock(), sequence=clock(), alarm=False, enabled=True)
    class Model:
        def camera(self, q, c):
            T = np.eye(4); T[0, 3] = 1. if getattr(c, 'name', '') == 'lower' else 0.
            return {'T_world_camera': T}
        def tcp(self, q): return np.eye(4)
    monkeypatch.setattr(perception, 'monotonic_ns', lambda: int(clock() * 1e9))
    return lambda: perception.freeze(Backend(), Service(), Model(), SimpleNamespace(parent_frame='link_1'), clock=clock, sleep=clock.sleep)


def test_freeze_waits_for_the_further_camera_and_records_it(monkeypatch, tmp_path):
    from unloading_sim.workbench.single_carton.perception import CaptureRejected
    with pytest.raises(CaptureRejected) as missing:
        freeze_case(monkeypatch, lambda: {})()
    assert missing.value.evidence['waiting'] == '等待下相机本会话新 RGB-D'
    lower = replace(frame(), observation_id='lower-1', device_id='CP0002')
    observed = freeze_case(monkeypatch, lambda: dict(lower=lower))()
    (view,) = observed.secondary
    assert view.camera_id == 'lower' and view.frame.device_id == 'CP0002' and view.world_camera[0][3] == 1.
    assert observed.world_camera[0][3] == 0. and abs(view.robot_sample['received_s'] - view.frame.stamp.received_monotonic_ns / 1e9) <= .03
    meta = observed.metadata()
    assert meta['secondary_cameras'] == [dict(camera_id='lower', observation_id='lower-1', serial='CP0002',
                                              record='observation.camera-lower')]
    # Records: the further camera next to the primary, same arrays and its own metadata.
    from unloading_sim.workbench.single_carton.runtime import TaskManager
    TaskManager.save_observation(SimpleNamespace(folder=tmp_path, evidence=None), observed, 'observation')
    assert json.loads((tmp_path / 'observation.camera-lower.json').read_text())['serial'] == 'CP0002'
    arrays = np.load(tmp_path / 'observation.camera-lower.npz')
    assert np.array_equal(arrays['depth'], lower.depth) and (tmp_path / 'observation.npz').is_file()


def test_single_camera_freeze_and_metadata_unchanged(monkeypatch):
    from unloading_sim.workbench.single_carton import perception
    class Backend:
        observation_generation = 1
        def sample_state(self, *args): return 'LIVE_VALID'
    gate = perception.FreezeGate(Backend(), None, None, SimpleNamespace(parent_frame='link_1'))
    assert gate.secondary_calibrations == {}
    from test_single_carton_observation import observation
    meta = observation().metadata()
    assert 'secondary_cameras' not in meta and observation().secondary == ()
