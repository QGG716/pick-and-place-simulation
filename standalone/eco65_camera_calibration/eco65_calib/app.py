"""ECO65 link_1 camera recalibration - standalone window.

    python -m eco65_calib [--config config/calibration.json] [--ui-smoke]

Reads only: RGB-D frames (D435i, or optionally Gemini 335L) and the robot's joint angles. The operator jogs
the robot with the teach pendant; this program never commands motion or valves.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

from .calibration_panel import CalibrationPanel
from .devices import CAMERA_MODELS, DEFAULT_PROFILES, Backend, StreamProfile
from .kinematics import PACKAGE_ROOT, JointMapping, Model, Reference

# Packaged exe (windows/build_exe.bat): the editable config folder sits next to the exe.
APP_ROOT = Path(sys.executable).resolve().parent if getattr(sys, 'frozen', False) else PACKAGE_ROOT
DEFAULT_CONFIG = APP_ROOT/'config'/'calibration.json'


def load_config(path):
    path = Path(path).resolve()
    cfg = json.loads(path.read_text(encoding='utf-8-sig'))
    base = path.parent

    def resolve(v):
        return None if not v else str((base/v).resolve()) if not Path(v).is_absolute() else v
    for k in ('installation', 'joint_mapping', 'camera_extrinsics', 'record_root', 'field_config'):
        cfg[k] = resolve(cfg.get(k))
    cfg['board_files'] = [resolve(b) for b in cfg.get('board_files') or ()]
    cfg['config_path'] = cfg.get('field_config')          # what the panel writes a copy of
    cfg['record_root'] = cfg['record_root'] or str(APP_ROOT/'outputs')
    cam = cfg.setdefault('camera', {})
    if cam.get('model', 'D435I') not in CAMERA_MODELS:
        raise ValueError(f'camera.model must be one of {CAMERA_MODELS}')
    return cfg


MODEL_LABELS = {'D435I': 'D435i', 'GEMINI_335L': 'Gemini 335L'}


def camera_profiles(cam):
    """{model: StreamProfile}: camera.profiles per model, else the defaults; the older
    camera.width/height/fps keys still set the D435i profile."""
    out = dict(DEFAULT_PROFILES)
    if all(k in cam for k in ('width', 'height', 'fps')):
        out['D435I'] = StreamProfile(int(cam['width']), int(cam['height']), int(cam['fps']))
    for model, v in (cam.get('profiles') or {}).items():
        if model not in CAMERA_MODELS:
            raise ValueError(f'camera.profiles: unknown model {model}')
        out[model] = StreamProfile(*(int(x) for x in v))
    return out


class App:
    def __init__(self, root, cfg):
        self.root, self.cfg = root, cfg
        root.title('ECO65 相机外参标定（独立工具 · 只读 · 示教器点动）')
        root.geometry('1320x820')
        self.model = Model.from_installation(cfg['installation'])
        self.reference = Reference.load(cfg['camera_extrinsics']) if cfg.get('camera_extrinsics') else None
        self.backend = Backend(JointMapping.load(cfg['joint_mapping']), log=self.log)

        bar = ttk.Frame(root, padding=(8, 6)); bar.pack(fill='x')
        rob = cfg.get('robot', {}); cam = cfg.get('camera', {})
        ttk.Label(bar, text='机械臂').pack(side='left')
        self.host = tk.StringVar(value=rob.get('host', '192.168.1.19')); self.port = tk.StringVar(value=str(rob.get('port', 8080)))
        ttk.Entry(bar, textvariable=self.host, width=14).pack(side='left', padx=2)
        ttk.Entry(bar, textvariable=self.port, width=6).pack(side='left', padx=2)
        ttk.Button(bar, text='连接（只读关节）', command=self.connect_robot).pack(side='left', padx=3)
        ttk.Button(bar, text='断开', command=self.backend.disconnect_robot).pack(side='left')
        self.profiles = camera_profiles(cam)
        self.gemini_options = dict(align=(cam.get('gemini') or {}).get('align', 'SOFTWARE'),
                                   undistort=(cam.get('gemini') or {}).get('undistort', 'PINHOLE_REMAP'),
                                   log_dir=str(Path(cfg['record_root'])/'orbbec_sdk_log'))
        ttk.Label(bar, text='   相机').pack(side='left')
        self.camera_model = tk.StringVar(value=MODEL_LABELS[cam.get('model', 'D435I')])
        combo = ttk.Combobox(bar, textvariable=self.camera_model, values=list(MODEL_LABELS.values()), state='readonly', width=11)
        combo.pack(side='left', padx=2); combo.bind('<<ComboboxSelected>>', lambda _e: self._profile_label())
        ttk.Label(bar, text='序列号').pack(side='left', padx=(4, 0))
        self.serial = tk.StringVar(value=cam.get('serial', ''))
        ttk.Entry(bar, textvariable=self.serial, width=14).pack(side='left', padx=2)
        self.open_button = ttk.Button(bar, command=self.start_camera); self.open_button.pack(side='left', padx=3)
        self._profile_label()
        ttk.Button(bar, text='关闭', command=self.backend.stop_camera).pack(side='left')
        self.status = tk.StringVar(); ttk.Label(root, textvariable=self.status, padding=(10, 0)).pack(fill='x')
        ref = (f'参考外参 {self.reference.path}（sha256 {self.reference.sha256[:12]}…，只用于对比）' if self.reference
               else '未配置参考外参（求解结果不做对比）')
        tool = self.model.tool
        ttk.Label(root, text=f'{ref}\n吸具 TCP：{tool.name if tool else "未配置"} · 会话目录 {cfg["record_root"]}/calibration',
                  padding=(10, 2), foreground='#405060').pack(fill='x')

        body = ttk.Frame(root, padding=6); body.pack(fill='both', expand=True)
        self.panel = CalibrationPanel(body, root, self.backend, self.model, cfg, self.reference, self.log)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(300, self.tick)

    def log(self, text):
        print(time.strftime('%H:%M:%S'), text, flush=True)

    def connect_robot(self):
        try:
            self.backend.connect_robot(self.host.get().strip(), int(self.port.get()))
        except Exception as exc:
            self.panel.show(f'机械臂连接失败：{exc}', append=True)

    def model_key(self):
        return next(k for k, v in MODEL_LABELS.items() if v == self.camera_model.get())

    def _profile_label(self):
        p = self.profiles[self.model_key()]
        self.open_button.configure(text=f'打开相机 {p.width}×{p.height}@{p.fps}')

    def start_camera(self):
        model = self.model_key()
        try:
            self.backend.start_camera(self.serial.get().strip(), self.profiles[model], model,
                                      self.gemini_options if model == 'GEMINI_335L' else None)
        except ModuleNotFoundError as exc:
            self.panel.show(f'相机打开失败：缺少 Python 包 {exc.name}（Gemini 335L 需要 pip install pyorbbecsdk2，'
                            f'D435i 需要 pyrealsense2）', append=True)
        except Exception as exc:
            self.panel.show(f'相机打开失败：{exc}（工作台界面开着时相机被它占用，请先关掉工作台）', append=True)

    def tick(self):
        if not self.root.winfo_exists():
            return
        self.status.set(f'{self.backend.robot_status}    {self.backend.camera_status}')
        try:
            self.panel.tick(True)
        except Exception as exc:
            self.panel.preview_text.set(f'预览错误：{exc}')
        self.root.after(300, self.tick)

    def close(self):
        self.backend.close(); self.root.destroy()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    p.add_argument('--ui-smoke', action='store_true', help='open the window without devices and close it after 1 s')
    args = p.parse_args(argv)
    cfg = load_config(args.config)
    root = tk.Tk(); app = App(root, cfg)
    if args.ui_smoke:
        root.after(1000, app.close)
    elif cfg.get('auto_connect'):
        root.after(200, app.start_camera); root.after(400, app.connect_robot)
    root.mainloop()


if __name__ == '__main__':
    main()
