"""Read-only check of the connected Gemini 335L with the field configuration's camera settings (2026-12-14,
user "改完后生成现场树，接入相机测试").

Opens the camera exactly as the workbench does (camera_model.make_observer, the configured serial or the only
connected Gemini, the configured width x height @ fps), reads FRAMES frames and writes to OUT:
  rgb.png, depth.png (16-bit, SDK units), depth_view.png (false colour), check.json
(serial, name, firmware, USB link, the offered profile, intrinsics and distortion record, depth scale, valid
depth fraction and its median in metres per image third, frame intervals and dropped frame numbers).
No robot, valve or network call; nothing is written to the camera. Run it only while no workbench window
holds the camera. Usage: python camera_check.py CONFIG OUT [FRAMES]
"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from unloading_sim.workbench.devices import StreamProfile
from unloading_sim.workbench.single_carton import camera_model


def main(config_path, out, frames=90):
    config = json.loads(Path(config_path).read_text(encoding='utf-8'))
    cam = config.get('camera') or {}
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    config = dict(config, record_root=str(out))          # the SDK log goes next to the check, not into the tree
    observer = camera_model.make_observer(config)
    report = dict(config=str(config_path), camera_model=camera_model.model(config), configured_serial=cam.get('serial', ''),
                  requested=dict(width=cam.get('width'), height=cam.get('height'), fps=cam.get('fps')))
    profile = StreamProfile(cam.get('width', 640), cam.get('height', 480), cam.get('fps', 30))
    profiles = observer.connect(cam.get('serial', ''))
    report.update(serial=observer.serial, name=getattr(observer, 'name', ''), firmware=getattr(observer, 'firmware', ''),
                  usb_type=getattr(observer, 'usb_type', ''), profile_offered=profile in profiles,
                  profiles=[f'{p.width}x{p.height}@{p.fps}' for p in profiles])
    if profile not in profiles:
        observer.disconnect()
        report['result'] = 'REQUESTED_PROFILE_NOT_OFFERED'
        (out / 'check.json').write_text(json.dumps(report, ensure_ascii=False, indent=1))
        print(json.dumps(report, ensure_ascii=False, indent=1)); return 1
    observer.start(profile)
    got, t0 = [], time.monotonic()
    try:
        while len(got) < frames and time.monotonic() - t0 < frames / profile.fps * 3 + 10:
            try:
                f = observer.read()
            except RuntimeError as exc:                   # the adapter disconnects with its own reason
                report['read_error'] = str(exc)
                break
            if f is not None:
                got.append((time.monotonic(), f))
    finally:
        observer.stop(); observer.disconnect()
    if not got:
        report['result'] = 'NO_FRAME'
        (out / 'check.json').write_text(json.dumps(report, ensure_ascii=False, indent=1))
        print(json.dumps(report, ensure_ascii=False, indent=1)); return 1
    last = got[-1][1]
    depth_m = last.depth.astype(np.float64) * last.depth_scale_m
    valid = last.depth > 0
    h = last.depth.shape[0]
    thirds = {}
    for name, rows in (('top', slice(0, h // 3)), ('middle', slice(h // 3, 2 * h // 3)), ('bottom', slice(2 * h // 3, h))):
        v = valid[rows]
        thirds[name] = dict(valid_fraction=round(float(v.mean()), 4),
                            median_m=round(float(np.median(depth_m[rows][v])), 4) if v.any() else None)
    times = np.array([t for t, _ in got])
    numbers = [f.rgb_number for _, f in got if f.rgb_number is not None]
    gaps = [b - a for a, b in zip(numbers, numbers[1:]) if b - a != 1]
    k = last.intrinsics
    report.update(result='FRAMES_READ', frames=len(got), rgb_shape=list(last.rgb.shape), depth_shape=list(last.depth.shape),
                  intrinsics={key: k.get(key) for key in ('width', 'height', 'fx', 'fy', 'ppx', 'ppy', 'model', 'coeffs')},
                  distortion={key: v for key, v in k.items() if key.startswith('source')},
                  depth_scale_m=last.depth_scale_m, valid_depth_fraction=round(float(valid.mean()), 4),
                  depth_by_image_third=thirds,
                  host_interval_ms=dict(median=round(float(np.median(np.diff(times)) * 1e3), 2) if len(times) > 1 else None,
                                        max=round(float(np.max(np.diff(times)) * 1e3), 2) if len(times) > 1 else None),
                  rgb_number_gaps=gaps[:20], stream=last.stream)
    cv2.imwrite(str(out / 'rgb.png'), cv2.cvtColor(last.rgb, cv2.COLOR_RGB2BGR))
    cv2.imwrite(str(out / 'depth.png'), last.depth)
    view = np.zeros(last.rgb.shape, np.uint8)
    if valid.any():
        lo, hi = np.percentile(depth_m[valid], [2, 98])
        scaled = np.clip((depth_m - lo) / max(hi - lo, 1e-6) * 255, 0, 255).astype(np.uint8)
        view = cv2.applyColorMap(scaled, cv2.COLORMAP_TURBO); view[~valid] = 0
    cv2.imwrite(str(out / 'depth_view.png'), view)
    (out / 'check.json').write_text(json.dumps(report, ensure_ascii=False, indent=1, default=str))
    print(json.dumps(report, ensure_ascii=False, indent=1, default=str))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], sys.argv[2], *(int(a) for a in sys.argv[3:4])))
