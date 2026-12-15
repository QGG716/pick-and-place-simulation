"""Read-only device access for the calibration tool.

* ``D435iCamera``: aligned RGB-D (same stream setup as the workbench's
  D435iObserver: BGR8 + Z16 of one size, depth aligned to colour, SDK depth scale).
* ``orbbec.Gemini335LCamera`` (optional): Orbbec Gemini 335L, same ``start/read/stop``.
* ``RobotJoints``: RealMan SDK connection limited to three calls
  (create / get_current_arm_state / delete). Nothing here can move the arm,
  enable it, set a frame or write a valve.
* ``Backend``: two background threads keeping the latest frame and the latest
  joint sample, read by the panel as ``backend.frame`` / ``backend.joint``.
"""
from __future__ import annotations

import sys
import threading
import time
import uuid
from dataclasses import dataclass, field
from time import monotonic_ns

import numpy as np


@dataclass(frozen=True)
class Stamp:
    received_monotonic_ns: int = field(default_factory=monotonic_ns)
    received_wall_ns: int = field(default_factory=time.time_ns)


@dataclass(frozen=True)
class JointSample:
    sample_id: str
    q_rad: tuple
    stamp: Stamp
    raw: dict
    mapping_id: str


@dataclass(frozen=True)
class Frame:
    observation_id: str
    serial: str
    stamp: Stamp
    intrinsics: dict
    depth_scale_m: float
    rgb: np.ndarray
    depth: np.ndarray
    camera_model: str = 'D435I'


@dataclass(frozen=True, order=True)
class StreamProfile:
    width: int
    height: int
    fps: int


class ReadOnlyViolation(RuntimeError):
    pass


class D435iCamera:
    MODEL = 'D435I'
    DISPLAY_NAME = 'D435i'

    def __init__(self):
        self.rs = None; self.pipeline = None; self.serial = ''; self.profile = None
        self.scale = None; self.align = None

    def start(self, serial='', profile=StreamProfile(640, 480, 30)):
        import pyrealsense2 as rs
        self.rs = rs
        devices = [d for d in rs.context().query_devices() if 'd435i' in d.get_info(rs.camera_info.name).casefold()]
        matches = [d for d in devices if not serial or d.get_info(rs.camera_info.serial_number) == serial]
        if len(matches) != 1:
            found = [d.get_info(rs.camera_info.serial_number) for d in devices]
            raise RuntimeError('未找到 D435i' if not found else '多台 D435i 或序列号不匹配，请在配置里填 serial：'+', '.join(found))
        self.serial = matches[0].get_info(rs.camera_info.serial_number)
        cfg = rs.config(); cfg.enable_device(self.serial)
        cfg.enable_stream(rs.stream.color, profile.width, profile.height, rs.format.bgr8, profile.fps)
        cfg.enable_stream(rs.stream.depth, profile.width, profile.height, rs.format.z16, profile.fps)
        self.pipeline = rs.pipeline()
        try:
            active = self.pipeline.start(cfg)
        except Exception:
            self.pipeline = None
            raise
        self.scale = float(active.get_device().first_depth_sensor().get_depth_scale())
        if not np.isfinite(self.scale) or self.scale <= 0:
            self.stop(); raise ValueError('Invalid SDK depth scale')
        self.align = rs.align(rs.stream.color); self.profile = profile

    def read(self):
        raw = self.pipeline.wait_for_frames(1000)
        stamp = Stamp()
        aligned = self.align.process(raw)
        color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
        if not color or not depth:
            raise RuntimeError('Incomplete aligned RGB-D frame')
        rgb = np.asanyarray(color.get_data())[:, :, ::-1].copy()
        d = np.asanyarray(depth.get_data()).copy()
        k = depth.profile.as_video_stream_profile().intrinsics
        ck = color.profile.as_video_stream_profile().intrinsics
        intr = {n: getattr(k, n) for n in ('width', 'height', 'fx', 'fy', 'ppx', 'ppy')}
        intr.update(model=str(k.model), coeffs=list(k.coeffs), color_model=str(ck.model), color_coeffs=list(ck.coeffs))
        return Frame(str(uuid.uuid4()), self.serial, stamp, intr, self.scale, rgb, d)

    def stop(self):
        p, self.pipeline = self.pipeline, None
        if p is not None:
            try:
                p.stop()
            except Exception:
                pass


CAMERA_MODELS = ('D435I', 'GEMINI_335L')
DEFAULT_PROFILES = {'D435I': StreamProfile(640, 480, 30), 'GEMINI_335L': StreamProfile(848, 480, 30)}


def camera_class(model):
    if model == 'D435I':
        return D435iCamera
    if model == 'GEMINI_335L':
        from .orbbec import Gemini335LCamera      # pyorbbecsdk2 only needed when chosen
        return Gemini335LCamera
    raise ValueError(f'camera model must be one of {CAMERA_MODELS}')


NETWORK_HINT = ('检查网线，以及本机网卡 IP 是否与机械臂在同一网段' if sys.platform == 'win32'
                else '网口未连通时先运行 nmcli connection up ECO65-robot-eno1')
_sdk_lock = threading.Lock()
_sdk_initialized = False


def realman_sdk():
    """SDK thread mode set once per process, as the workbench's realman_sdk()."""
    global _sdk_initialized
    with _sdk_lock:
        from Robotic_Arm.rm_robot_interface import RoboticArm, rm_thread_mode_e
        sdk = RoboticArm() if _sdk_initialized else RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
        _sdk_initialized = True
        return sdk


class RobotJoints:
    ALLOWED = frozenset({'rm_create_robot_arm', 'rm_get_current_arm_state', 'rm_delete_robot_arm'})

    def __init__(self, mapping):
        self.mapping = mapping; self._sdk = None

    def _call(self, op, *args):
        if op not in self.ALLOWED:
            raise ReadOnlyViolation(f'{op} is not a state query or connection call')
        return getattr(self._sdk, op)(*args)

    def connect(self, host, port):
        self._sdk = realman_sdk()
        handle = self._call('rm_create_robot_arm', host, int(port))
        if handle is None or handle.id <= 0:
            self.disconnect()
            raise RuntimeError(f'机械臂连接失败 {host}:{port}（{NETWORK_HINT}）')

    def read(self):
        code, state = self._call('rm_get_current_arm_state')
        stamp = Stamp()
        if code != 0:
            raise RuntimeError(f'关节读取失败，返回码 {code}')
        raw = [float(x) for x in state['joint'][:6]]
        q = self.mapping.apply(raw)
        return JointSample(str(uuid.uuid4()), tuple(float(x) for x in q), stamp,
                           dict(joint_deg=raw, arm_error=state.get('arm_err'), system_error=state.get('sys_err')),
                           self.mapping.mapping_id)

    def disconnect(self):
        sdk, self._sdk = self._sdk, None
        if sdk is not None:
            try:
                sdk.rm_delete_robot_arm()   # closes the transport only
            except Exception:
                pass


class Backend:
    """Latest frame / joint sample, refreshed by background threads."""
    JOINT_PERIOD_S = 0.05
    JOIN_TIMEOUT_S = 3.0

    def __init__(self, mapping, log=print):
        self.mapping, self.log = mapping, log
        self.frame = None; self.joint = None; self.camera_model = None
        self.camera_status = '相机未连接'; self.robot_status = '机械臂未连接'
        self._camera = None; self._robot = None
        self._cam_stop = threading.Event(); self._rob_stop = threading.Event()
        self._cam_thread = None; self._rob_thread = None

    # camera
    def start_camera(self, serial, profile, model='D435I', options=None):
        """``model`` D435I or GEMINI_335L; ``options`` go to the camera class (Gemini:
        align, undistort, log_dir)."""
        self.stop_camera()
        cam = camera_class(model)(**(options or {})); cam.start(serial, profile); self._camera = cam
        self.camera_model = model
        self._cam_stop = threading.Event(); stop = self._cam_stop
        self.camera_status = f'{cam.DISPLAY_NAME} {cam.serial} · {profile.width}×{profile.height}@{profile.fps}'

        def loop():
            while not stop.is_set():
                try:
                    self.frame = cam.read()
                except Exception as exc:
                    self.camera_status = f'相机读取失败：{exc}'; self.log(self.camera_status); break
            cam.stop()
        self._cam_thread = threading.Thread(target=loop, daemon=True, name='camera'); self._cam_thread.start()

    def _join(self, thread):
        # The SDK threads must end before the interpreter does, else libstdc++ aborts
        # ("terminate called without an active exception").
        if thread is not None and thread is not threading.current_thread():
            thread.join(self.JOIN_TIMEOUT_S)
            if thread.is_alive():
                self.log(f'{thread.name} 线程未在 {self.JOIN_TIMEOUT_S} s 内结束')

    def stop_camera(self):
        self._cam_stop.set(); self._join(self._cam_thread); self._cam_thread = None
        self._camera = None; self.frame = None; self.camera_model = None
        self.camera_status = '相机未连接'

    # robot
    def connect_robot(self, host, port):
        self.disconnect_robot()
        rob = RobotJoints(self.mapping); rob.connect(host, port); self._robot = rob
        self._rob_stop = threading.Event(); stop = self._rob_stop
        self.robot_status = f'机械臂 {host}:{port}（只读关节）'

        def loop():
            while not stop.is_set():
                try:
                    self.joint = rob.read()
                except Exception as exc:
                    self.robot_status = f'关节读取失败：{exc}'; self.log(self.robot_status); break
                stop.wait(self.JOINT_PERIOD_S)
            rob.disconnect(); self.joint = None
        self._rob_thread = threading.Thread(target=loop, daemon=True, name='robot-joints'); self._rob_thread.start()

    def disconnect_robot(self):
        self._rob_stop.set(); self._join(self._rob_thread); self._rob_thread = None; self._robot = None
        self.robot_status = '机械臂未连接'

    def close(self):
        self.stop_camera(); self.disconnect_robot()
