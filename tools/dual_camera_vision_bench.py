"""双 Gemini 335L 视觉试验台（临时架子，不接机械臂）。

User request 2026-12-07: "我自己搭了个架子，先用真实纸箱跑一次双相机视觉，然后再确认布局".

Nothing here connects the robot or the vacuum, and nothing sends a motion or valve command: only the
two cameras and the remote GPU detector are used.

World frame: a calibration board laid FLAT where both cameras see it (board face up). One image of it
per camera gives each camera's pose by planar PnP (both cameras with the same corner order), so the
world +Z (the box recovery's vertical) is the board normal and both cameras share one frame. Then
every "运行双相机视觉" takes the newest frame of each camera and runs exactly the production steps of
``cameras.perception: PER_CAMERA_OVERLAP_FUSION``: remote detection + segmentation per frame, the
unchanged ``recover_boxes`` per camera with the configuration's ``geometry``, and
``dual_vision.fuse`` (the higher camera is "upper" and first in the camera order).

Records: <record root>/<session>/calibration-NN.json and run-NNN/ (frames, detections, masks,
per-camera and fused geometry, overlays, summary.txt).
"""
import argparse
import json
import queue
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

from unloading_sim.workbench import orbbec  # noqa: E402
from unloading_sim.workbench.single_carton import dual_vision as DV  # noqa: E402
from unloading_sim.workbench.single_carton import tcp_calibration as tc  # noqa: E402

DEFAULT_CONFIG = ROOT / 'docs/evidence/20261207_dual_camera_vision/single_carton.field_dual_gemini335l_vision_20261207.json'
EXTRINSICS_SETTINGS = ROOT / 'configs/workbench/reference/active_extrinsics.json'
BOARD_FLAT_NOTE = 'BOARD_LAID_FLAT_FACE_UP_ASSUMED_HORIZONTAL_NOT_MEASURED'
LABELS = {'upper': '上相机', 'lower': '下相机'}
TAGS = {'upper': 'U', 'lower': 'L'}   # image labels (OpenCV fonts are ASCII only)
PNP_WARN_PX = 1.0
APPROX_NOTE = ('TRIPOD_APPROXIMATE_POSES_NOT_CALIBRATED: a camera that sees the floor takes height, pitch and roll from '
               'its floor plane; one that does not takes the operator height and pitch with roll 0; both on one vertical '
               'axis with one heading (assumed, not measured)')
FLOOR_MIN_FRACTION = .10   # a floor plane must hold at least this share of the valid depth points
FLOOR_MAX_TILT_DEG = 60.   # its normal within this angle of camera up (-y)


# ------------------------------------------------------------------ helpers
def boards():
    out = {}
    settings = json.loads(EXTRINSICS_SETTINGS.read_text()).get('settings') or {}
    if settings.get('board_type') == 'aprilgrid':
        out['field'] = tc.Board.from_extrinsics_settings(settings)
    out['a3'] = tc.Board.grid(3, 5, .06, .015, border_bits=1, name='A3 打印板 5×3 · AprilTag 36h11 · 60 mm')
    out['a4'] = tc.Board.grid(3, 4, .045, .01, border_bits=1, name='A4 打印板 4×3 · AprilTag 36h11 · 45 mm')
    return out


def connected_serials(log_dir):
    import pyorbbecsdk as ob
    devices = orbbec._shared_context(ob, log_dir).query_devices()
    return sorted(devices.get_device_serial_number_by_index(i) for i in range(devices.get_count())
                  if orbbec.NAME_PATTERN.search(devices.get_device_name_by_index(i)))


def load_config(path):
    """The configuration exactly as the field entries load it (config.load: the code-default vision
    switches of 2026-11-25 such as single_face_depth_policy, resolved paths, the remote file)."""
    from unloading_sim.workbench.single_carton.config import load
    return load(path)


def make_detector(config):
    from unloading_sim.workbench.single_carton.remote_detector import RemoteGroundingSAM
    d = config['detector']
    if d.get('backend') != 'remote_ssh':
        from unloading_sim.workbench.single_carton.perception import make_detector as local
        return local(**{**d, 'dino_directory': str(ROOT / d['dino_directory']), 'sam_directory': str(ROOT / d['sam_directory'])})
    remote = dict(d['remote'], **json.loads((ROOT / d['remote_config']).read_text()))
    return RemoteGroundingSAM(str(ROOT / d['dino_directory']), str(ROOT / d['sam_directory']), d['prompt'],
                              d['box_threshold'], d['text_threshold'], remote=remote,
                              reuse_encoded_frame=d.get('reuse_encoded_frame', False),
                              single_round_trip=d.get('single_round_trip', False), max_targets=d.get('max_targets'))


def jsonable(value):
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer, np.bool_)):
        return value.item()
    from enum import Enum
    if isinstance(value, Enum):
        return value.value
    if hasattr(value, '__dataclass_fields__'):
        from dataclasses import asdict
        return jsonable(asdict(value))
    return value


def write_json(path, value):
    path.write_text(json.dumps(jsonable(value), ensure_ascii=False, indent=1))


def frame_metadata(f):
    return dict(observation_id=f.observation_id, serial=f.device_id, rgb_number=f.rgb_number, depth_number=f.depth_number,
                rgb_device_time=f.rgb_device_time, depth_device_time=f.depth_device_time, stamp=f.stamp,
                intrinsics=f.intrinsics, depth_scale_m=f.depth_scale_m, stream=f.stream)


# ------------------------------------------------------------------ cameras
class Camera:
    """One Gemini 335L: connect, start, keep the newest frame (no motion, no valve)."""
    def __init__(self, serial, device, log_dir):
        self.serial = serial; self.device = device
        self.observer = orbbec.Gemini335LObserver(align=device.get('align', 'SOFTWARE'), undistort=device['undistort'], log_dir=log_dir)
        self.frame = None; self.error = ''; self.state = '连接中'; self.lock = threading.Lock(); self.stopped = threading.Event()

    def open(self):
        self.observer.connect(self.serial)
        want = (self.device['width'], self.device['height'], self.device['fps'])
        profile = next((p for p in self.observer.profiles if (p.width, p.height, p.fps) == want), None)
        if profile is None:
            raise RuntimeError(f'{self.serial} 没有 {want[0]}×{want[1]}@{want[2]} 的彩色/深度配对')
        self.observer.start(profile)
        self.state = f'{self.observer.usb_type} · 固件 {self.observer.firmware}'

    RETRIES = 5   # consecutive reopen attempts after a capture failure (e.g. first frame later than 1 s)

    def run(self):
        failures = 0
        while not self.stopped.is_set():
            try:
                frame = self.observer.read(); failures = 0; self.error = ''
            except Exception as error:   # the adapter disconnects on a capture failure: reopen it
                failures += 1; self.error = str(error)
                if failures > self.RETRIES:
                    self.state = '采集失败（已重试 %d 次）' % self.RETRIES; return
                self.state = f'采集失败，第 {failures} 次重开'
                self.stopped.wait(1.)
                try:
                    self.open()
                except Exception as reopen:
                    self.error = f'{error}；重开失败：{reopen}'
                continue
            with self.lock:
                self.frame = frame

    def latest(self):
        with self.lock:
            return self.frame

    def close(self):
        self.stopped.set()
        try: self.observer.disconnect()
        except Exception: pass


# ------------------------------------------------------------------ calibration
def calibrate(frames, board):
    """{serial: T_world_camera} from one image of a flat board per camera, plus the record."""
    samples = {}
    for serial, f in frames.items():
        found = tc.detect(f.rgb, board)
        if len(found) < 2:
            raise ValueError(f'相机 {serial} 只识别到 {len(found)} 个标签（至少 2 个）：让标定板完整出现在两台相机的画面里')
        samples[serial] = dict(found=found, K=tc.camera_matrix(f.intrinsics), dist=tc.distortion(f.intrinsics),
                               depth=f.depth, depth_scale_m=f.depth_scale_m)
    scores = []
    for order in tc.CORNER_ORDERS:
        rms = []
        for s in samples.values():
            obj, img, _ = tc.correspondences(s['found'], board, order)
            try: rms.append(tc.pnp(obj, img, s['K'], s['dist'])[1])
            except Exception: rms.append(1e9)
        scores.append((max(rms), order))
    scores.sort(key=lambda x: x[0])
    order = scores[0][1]
    record = dict(board=board.name, rule='ONE_FLAT_BOARD_IMAGE_PER_CAMERA_SAME_CORNER_ORDER_PLANAR_PNP',
                  premise=BOARD_FLAT_NOTE, corner_order=dict(shift=order[0], reversed=order[1]),
                  worst_camera_rms_px_best_order=scores[0][0], worst_camera_rms_px_second_order=scores[1][0], cameras={})
    poses = {}
    for serial, s in samples.items():
        obj, img, _ = tc.correspondences(s['found'], board, order)
        T_cam_board, rms, ratio = tc.pnp(obj, img, s['K'], s['dist'])
        poses[serial] = tc.inv(T_cam_board)
        record['cameras'][serial] = dict(tags=len(s['found']), pnp_rms_px=rms, ambiguity_ratio=ratio,
                                         depth_check=tc.depth_check(s, T_cam_board, board))
    # World +Z: the side of the board both cameras are on (board face up on the floor or a carton).
    sides = {serial: float(T[2, 3]) for serial, T in poses.items()}
    if len({np.sign(v) for v in sides.values()}) != 1:
        raise ValueError('两台相机在标定板两侧：标定板要平放、正面朝上，两台相机都从上方看它')
    if next(iter(sides.values())) < 0:
        flip = np.diag([1., -1., -1., 1.]); poses = {k: flip @ T for k, T in poses.items()}
        record['flipped_about_board_x'] = True
    for serial, T in poses.items():
        record['cameras'][serial].update(T_world_camera=T, height_m=float(T[2, 3]),
                                         optical_axis_down_deg=float(np.degrees(np.arcsin(np.clip(-T[2, 2], -1, 1)))))
    a, b = list(poses)
    record.update(camera_distance_m=float(np.linalg.norm(poses[a][:3, 3] - poses[b][:3, 3])),
                  optical_axes_angle_deg=float(np.degrees(np.arccos(np.clip(poses[a][:3, 2] @ poses[b][:3, 2], -1, 1)))))
    return poses, record


# ------------------------------------------------------------------ approximate poses (no board)
def pose_from_up(up_cam, height_m):
    """T_world_camera: world +Z = ``up_cam`` (camera frame), world +X = the optical axis projected on
    the horizontal plane, camera ``height_m`` above the floor on the world Z axis."""
    Z = np.asarray(up_cam, float); Z = Z / np.linalg.norm(Z)
    X = np.array([0, 0, 1.]) - Z[2] * Z; X /= np.linalg.norm(X); Y = np.cross(Z, X)
    T = np.eye(4); T[:3, :3] = np.vstack([X, Y, Z]); T[2, 3] = height_m
    return T


def level_pose(height_m, pitch_down_deg=0.):
    p = np.radians(pitch_down_deg)
    return pose_from_up([0., -np.cos(p), -np.sin(p)], height_m)


def floor_fit(frame, seed=0):
    """The floor plane in this camera's depth: dict(up_cam, height_m, pitch_down_deg, roll_deg, ...) or
    None when no plane facing camera-up holds FLOOR_MIN_FRACTION of the points (e.g. a level camera)."""
    from unloading_sim.workbench.detection import metric_points
    rng = np.random.default_rng(seed)
    p = metric_points(frame).reshape(-1, 3); p = p[np.isfinite(p).all(1) & (p[:, 2] > .15) & (p[:, 2] < 8.)]
    if len(p) < 1000:
        return None
    q = p[rng.choice(len(p), min(len(p), 120000), replace=False)]; best = None
    for _ in range(1500):
        a, b, c = q[rng.choice(len(q), 3, replace=False)]
        n = np.cross(b - a, c - a); m = np.linalg.norm(n)
        if m < 1e-9: continue
        n = n / m; n = -n if n[1] > 0 else n
        if np.degrees(np.arccos(np.clip(-n[1], -1, 1))) > FLOOR_MAX_TILT_DEG: continue
        count = int(np.count_nonzero(np.abs(q @ n - n @ a) < .01))
        if best is None or count > best[0]: best = (count, n, a)
    if best is None:
        return None
    inl = q[np.abs(q @ best[1] - best[1] @ best[2]) < .01]; c = inl.mean(0); n = np.linalg.svd(inl - c, full_matrices=False)[2][2]
    n = -n if n[1] > 0 else n; height = float(-n @ c)
    fit = dict(up_cam=n.tolist(), height_m=height, inlier_fraction=len(inl) / len(q),
               pitch_down_deg=float(np.degrees(np.arcsin(np.clip(-n[2], -1, 1)))), roll_deg=float(np.degrees(np.arcsin(np.clip(n[0], -1, 1)))),
               residual_mm_p50=float(np.median(np.abs(inl @ n - n @ c)) * 1000))
    return fit if fit['inlier_fraction'] >= FLOOR_MIN_FRACTION and .3 <= height <= 3. else None


def approximate_poses(frames, upper_height_m, upper_pitch_deg):
    """{serial: T_world_camera} on a tripod without a board (APPROX_NOTE), plus the record."""
    fits = {s: floor_fit(f) for s, f in frames.items()}
    seen = [s for s, fit in fits.items() if fit is not None]
    if not seen:
        raise ValueError('两台相机都没拟合到地面：至少下相机要能看到一片地面')
    poses = {s: pose_from_up(fits[s]['up_cam'], fits[s]['height_m']) for s in seen}
    for s in frames:
        if s not in poses:
            poses[s] = level_pose(upper_height_m, upper_pitch_deg)
    record = dict(premise=APPROX_NOTE, floor_fit={s: fits[s] for s in frames},
                  operator=dict(height_m=upper_height_m, pitch_down_deg=upper_pitch_deg,
                                used_for=[s for s in frames if s not in seen]),
                  cameras={s: dict(T_world_camera=T, height_m=float(T[2, 3]),
                                   optical_axis_down_deg=float(np.degrees(np.arcsin(np.clip(-T[2, 2], -1, 1)))),
                                   source='FLOOR_FIT' if s in seen else 'OPERATOR_HEIGHT_AND_PITCH') for s, T in poses.items()})
    return poses, record


# ------------------------------------------------------------------ vision run
def draw_box(pixels, box, T_world_camera, intrinsics, colour, text):
    T = np.linalg.inv(np.asarray(T_world_camera, float)); m = DV.measured(box)
    from unloading_sim.workbench.single_carton.geometry import corners
    p = corners(m['pose'], m['size_m']) @ T[:3, :3].T + T[:3, 3]
    if np.any(p[:, 2] <= .05):
        return
    K = tc.camera_matrix(intrinsics)
    uv = np.round(tc.project(K, np.eye(4), p)).astype(int)
    for i in range(8):
        for j in range(i + 1, 8):
            if (i ^ j) in (1, 2, 4):
                cv2.line(pixels, tuple(uv[i]), tuple(uv[j]), colour, 2)
    x, y = uv.min(0)
    cv2.putText(pixels, text, (int(x), int(max(14, y - 4))), cv2.FONT_HERSHEY_SIMPLEX, .55, colour, 2)


def recovery_pool(config):
    """The configuration's box_recovery_processes children (as the field entries), or None."""
    from unloading_sim.workbench.single_carton.box_recovery_pool import settings, transport, BoxRecoveryPool
    processes = settings(config)
    return BoxRecoveryPool(processes, transport=transport(config)) if processes > 0 else None


def run_vision(frames, results, poses, roles, geometry, pool=None, options=None):
    """frames/results keyed by camera id; returns (per_camera, fused, rejected, record)."""
    from unloading_sim.workbench.single_carton.perception import recover_boxes
    per_camera, timing = {}, {}
    for cid in roles:
        f, r = frames[cid], results[cid]
        started = time.monotonic()
        per_camera[cid] = recover_boxes(f, poses[cid], r.detections, r.masks, geometry, None, pool=pool, options=options)
        timing[cid] = time.monotonic() - started
    fused, rejected, record = DV.fuse(per_camera, roles)
    record['recovery_s'] = timing; record['cross_camera_offset'] = cross_camera_offsets(per_camera, roles)
    return per_camera, fused, rejected, record


OFFSET_PAIR_M = .12   # diagnostic only: cross-camera measured-box centres closer than this are candidate same cartons


def cross_camera_offsets(per_camera, order=('upper', 'lower')):
    """Diagnostic (never a decision): for every carton of the first camera, the nearest carton of the
    second within OFFSET_PAIR_M; the median offset (second - first, world x/y/z) and its spread show how
    far the two cameras' poses disagree (a consistent offset = a pose error, not measurement noise)."""
    a, b = (np.array([DV.centre(DV.measured(x)) for x in per_camera[c][0]]).reshape(-1, 3) for c in order)
    if not len(a) or not len(b):
        return dict(candidates=0)
    d = np.linalg.norm(a[:, None] - b[None], axis=2); j = d.argmin(1); near = d[np.arange(len(a)), j] < OFFSET_PAIR_M
    if not near.any():
        return dict(candidates=0)
    v = b[j[near]] - a[near]
    return dict(candidates=int(near.sum()), median_offset_m=np.median(v, 0).tolist(), std_m=v.std(0).tolist(),
                heights_m=[float(a[near, 2].min()), float(a[near, 2].max())], within_m=OFFSET_PAIR_M,
                rule='DIAGNOSTIC_NEAREST_CROSS_CAMERA_MEASURED_CENTRES_NOT_A_FUSION_DECISION')


REASON_LABELS = {
    'BOX_ENVELOPE_CLIPPED_BY_IMAGE': '被画面边缘截断', 'MASK_MIXED_NEIGHBOR_OR_NONCUBOID': '掩码混入邻箱或不是单个箱子',
    'RESTING_UNDER_RESOLVED_UPPER': '压在已测出的箱子下（作障碍）', 'NO_TRUSTWORTHY_DOMINANT_VISIBLE_PLANE': '找不到可信的主可见面',
    'BOX_THICKNESS_UNOBSERVED_SHOW_SIDE': '厚度看不到', 'MEASURED_BOX_EXCEEDS_CONFIGURED_MAXIMUM_EXTENT': '超过最大尺寸',
    'CROSS_CAMERA_MEASUREMENT_CONFLICT': '两台测量冲突', 'OUTSIDE_WORKSPACE_IGNORED': '在工作范围外',
    'DUPLICATE_OF_NESTED_INSTANCE_SAME_MEASURED_BOX': '与内部检测重复'}


def root_reason(item):
    """The measurement's own failure behind HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD, else the reason."""
    failure = (item.get('evidence') or {}).get('measurement_failure')
    return failure.split(':')[0] if item.get('reason') == 'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD' and failure else item.get('reason')


def camera_status(per_camera, fused, rejected, record, results=None):
    """{role: {detection index: 'MEASURED' | 'BY_OTHER' | 'NOT'}} of every detection of each camera."""
    out = {}
    for role in record['cameras']:
        status = {}
        count = len(results[role].detections) if results else None
        for b in per_camera[role][0]:
            status[b['detection_index']] = 'BY_OTHER'          # measured here, the other camera's box was taken
        for r in per_camera[role][1]:
            status[r['detection_index']] = 'NOT'
        for b in fused:
            if b['camera_id'] == role: status[b['detection_index']] = 'MEASURED'
        for item in record['superseded']:
            if item['camera_id'] == role: status[item['detection_index']] = 'BY_OTHER'
        for r in rejected:
            if r['camera_id'] == role and r.get('reason') == 'CROSS_CAMERA_MEASUREMENT_CONFLICT': status[r['detection_index']] = 'NOT'
        if count is not None:
            for i in range(count): status.setdefault(i, 'NOT')   # e.g. a nested duplicate dropped before recovery
        out[role] = status
    return out


def head_lines(per_camera, fused, rejected, record, inference_s, results=None):
    """The few lines that tell the result: per camera measured / by the other camera / not, grouped reasons."""
    from collections import Counter
    lines = ['融合：' + DV.summary(record, LABELS)]
    status = camera_status(per_camera, fused, rejected, record, results)
    for role in record['cameras']:
        st = status[role]; n = Counter(st.values())
        reasons = Counter(REASON_LABELS.get(root_reason(r), root_reason(r)) for r in rejected if r['camera_id'] == role)
        lines.append(f"{LABELS[role]}：检测 {len(st)} 个 → 本台测出 {n['MEASURED']}，另一台测出 {n['BY_OTHER']}，没测出 {n['NOT']}"
                     + ('（' + '，'.join(f'{k} {v}' for k, v in reasons.most_common()) + '）' if reasons else ''))
    lines.append('耗时：检测+分割 ' + '，'.join(f'{LABELS[c]} {inference_s[c]:.1f} s' for c in record['cameras'])
                 + '；箱体恢复 ' + '，'.join(f'{LABELS[c]} {record["recovery_s"][c]:.1f} s' for c in record['cameras']))
    offset = record.get('cross_camera_offset') or {}
    if offset.get('candidates', 0) >= 3:
        m, sd = np.asarray(offset['median_offset_m']) * 100, np.asarray(offset['std_m']) * 100
        lines.append(f"两台位置对照（诊断）：{offset['candidates']} 个可能同箱，下相机相对上相机中位偏差 前后 {m[0]:+.1f}、左右 {m[1]:+.1f}、"
                     f"上下 {m[2]:+.1f} cm（离散 {sd.max():.1f} cm）" + ('；偏差一致且超过 1.5 cm = 位姿误差，需标定' if np.linalg.norm(m) > 1.5 else ''))
    return lines


def summary_lines(per_camera, fused, rejected, record, inference_s):
    from unloading_sim.workbench.single_carton.measured_envelope import edge_summary
    lines = ['融合：' + DV.summary(record, LABELS)]
    offset = record.get('cross_camera_offset') or {}
    if offset.get('candidates', 0) >= 3:
        m, sd = np.asarray(offset['median_offset_m']) * 100, np.asarray(offset['std_m']) * 100
        lines.append(f"两台位置对照（诊断）：{offset['candidates']} 个可能同箱，下相机相对上相机中位偏差 前后 {m[0]:+.1f}、左右 {m[1]:+.1f}、"
                     f"上下 {m[2]:+.1f} cm（离散 {sd.max():.1f} cm）" + ('；偏差一致且超过 1.5 cm = 位姿误差，需标定' if np.linalg.norm(m) > 1.5 else ''))
    lines.append('推理（检测+分割）：' + '，'.join(f'{LABELS[c]} {inference_s[c]:.2f} s' for c in record['cameras'])
                 + '；箱体恢复：' + '，'.join(f'{LABELS[c]} {record["recovery_s"][c]:.2f} s' for c in record['cameras']))
    for b in fused:
        size = (np.asarray(DV.measured(b)['size_m']) * 1000).round(1).tolist()
        check = b.get('cross_camera')
        lines.append(f"  目标 {LABELS[b['camera_id']]} #{b['detection_index']}：实测 {size} mm，缺边 {DV.missing_edges(b)}"
                     + (f"；{LABELS[check['other_camera_id']]} #{check['other_detection_index']} 核对通过"
                        f"（中心差 {check['centre_distance_m']*1000:.1f} mm）" if check else '；只有这台测出'))
        text = edge_summary(b)
        if text: lines.append('     ' + text)
    for p in record['pairs']:
        if p['status'] != 'PASS':
            lines.append(f"  冲突：{LABELS[p['chosen']['camera_id']]} #{p['chosen']['detection_index']} 与 "
                         f"{LABELS[p['other']['camera_id']]} #{p['other']['detection_index']}，另一台实测超出 "
                         f"{p['other_measured_corner_outside_chosen_envelope_m']*1000:.1f} mm（容差 {p['tolerance_m']*1000:.0f} mm）")
    for s in record['superseded']:
        lines.append(f"  补测：{LABELS[s['camera_id']]} #{s['detection_index']}（{s['reason']}）由 "
                     f"{LABELS[s['measured_by']['camera_id']]} #{s['measured_by']['detection_index']} 测出")
    for r in rejected:
        if r.get('reason') != 'CROSS_CAMERA_MEASUREMENT_CONFLICT':
            lines.append(f"  未恢复：{LABELS[r['camera_id']]} #{r['detection_index']}：{r.get('reason')}")
    return lines


STATUS_COLOURS = {'MEASURED': (40, 220, 80), 'BY_OTHER': (40, 200, 230), 'NOT': (235, 60, 50)}
STAGES = (('detect', '检测'), ('segment', '分割'), ('recover', '箱体恢复'))


def palette(i):
    return (60 + (i * 53) % 170, 220 - (i * 37) % 150, 100 + (i * 71) % 150)


def legend(image, text):
    cv2.rectangle(image, (0, 0), (8 + 8 * len(text), 22), (0, 0, 0), -1)
    cv2.putText(image, text, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)


def detection_image(frame, result, role, threshold=None):
    """Detection stage: every box with its index and score (missed cartons have no box)."""
    image = np.asarray(frame.rgb).copy()
    for i, item in enumerate(result.detections):
        colour = palette(i); x1, y1, x2, y2 = np.round(item['bbox_xyxy']).astype(int)
        cv2.rectangle(image, (int(x1), int(y1)), (int(x2), int(y2)), colour, 2)
        cv2.putText(image, f"{TAGS[role]}{i} {item['score']:.2f}", (max(0, int(x1)) + 2, max(12, int(y1) + 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, .4, colour, 1)
    legend(image, f'detections {len(result.detections)}' + ('' if threshold is None else f' | threshold {threshold:.2f}'))
    return image


def segmentation_image(frame, result, role):
    """Segmentation stage: one coloured mask per detection with its contour and index."""
    image = np.asarray(frame.rgb).copy()
    for i, mask in enumerate(result.masks):
        colour = np.array(palette(i)); m = np.asarray(mask, bool)
        image[m] = (image[m] * .5 + colour * .5).astype('uint8')
        contours, _ = cv2.findContours(m.astype('uint8'), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(image, contours, -1, tuple(int(c) for c in colour), 2)
        ys, xs = np.nonzero(m)
        if len(xs):
            cv2.putText(image, f'{TAGS[role]}{i}', (int(xs.min()) + 2, int(ys.min()) + 14), cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 255, 255), 1)
    legend(image, f'masks {len(result.masks)}')
    return image


def result_image(frame, result, role, status):
    """This camera's detections coloured by outcome: green measured here, cyan measured by the other
    camera, red not measured; a legend (ASCII: OpenCV fonts). The other camera's boxes are not drawn."""
    image = np.asarray(frame.rgb).copy(); counts = {k: 0 for k in STATUS_COLOURS}
    for i, mask in enumerate(result.masks):
        state = status.get(i, 'NOT'); counts[state] += 1; colour = np.array(STATUS_COLOURS[state])
        m = np.asarray(mask, bool)
        image[m] = (image[m] * .55 + colour * .45).astype('uint8')
        contours, _ = cv2.findContours(m.astype('uint8'), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(image, contours, -1, tuple(int(c) for c in colour), 2)
        ys, xs = np.nonzero(m)
        if len(xs):
            cv2.putText(image, f'{TAGS[role]}{i}', (int(xs.min()) + 2, int(ys.min()) + 14), cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 255, 255), 1)
    legend = f"green measured {counts['MEASURED']} | cyan other camera {counts['BY_OTHER']} | red not {counts['NOT']}"
    cv2.rectangle(image, (0, 0), (8 + 8 * len(legend), 22), (0, 0, 0), -1)
    cv2.putText(image, legend, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
    return image


def save_run(folder, frames, results, poses, run, inference_s, geometry, pose_source, poses_record, threshold=None):
    """Write one run's records and overlays (GUI and headless alike); returns (lines, {role: overlay})."""
    per_camera, fused, rejected, record = run
    folder.mkdir(parents=True)
    for role in ('upper', 'lower'):
        f, r = frames[role], results[role]
        np.savez_compressed(folder / f'frame-{role}.npz', rgb=f.rgb, depth=f.depth)
        write_json(folder / f'frame-{role}.json', dict(frame_metadata(f), role=role, T_world_camera=poses[role]))
        write_json(folder / f'detections-{role}.json', dict(observation_id=f.observation_id, detections=r.detections))
        np.savez_compressed(folder / f'segmentation-{role}.npz', **{f'mask_{i}': m for i, m in enumerate(r.masks)})
    write_json(folder / 'geometry.json', dict(boxes=fused, rejected=rejected, camera_fusion=record, inference_s=inference_s,
               per_camera_geometry={c: dict(boxes=b, rejected=x) for c, (b, x) in per_camera.items()},
               geometry_config=geometry, pose_source=pose_source, poses_record=poses_record))
    lines = head_lines(per_camera, fused, rejected, record, inference_s, results)
    if pose_source == 'APPROXIMATE':
        lines.insert(0, '⚠ 近似位姿（未标定）：每台各自的箱体可信；重叠处的配对与核对仅供参考')
    details = summary_lines(per_camera, fused, rejected, record, inference_s)[2:]
    (folder / 'summary.txt').write_text('\n'.join(lines + ['', '逐箱明细：'] + details) + '\n', encoding='utf-8')
    status = camera_status(per_camera, fused, rejected, record, results)
    pixels = {stage: {} for stage, _ in STAGES}
    for role in ('upper', 'lower'):
        f, r = frames[role], results[role]
        for stage, image, name in (('detect', detection_image(f, r, role, threshold), 'detect'),
                                   ('segment', segmentation_image(f, r, role), 'segment'),
                                   ('recover', result_image(f, r, role, status[role]), 'overlay')):
            cv2.imwrite(str(folder / f'{name}-{role}.png'), image[:, :, ::-1]); pixels[stage][role] = image
    lines.append(f'逐箱明细：{folder}/summary.txt；"箱体恢复"页：绿=本台测出，青=另一台测出，红=没测出')
    return lines, pixels


def detect_both(detector, frames):
    results, inference_s = {}, {}
    for role in ('upper', 'lower'):
        started = time.monotonic(); results[role] = detector.detect(frames[role]); inference_s[role] = time.monotonic() - started
    return results, inference_s


# ------------------------------------------------------------------ UI
class Bench:
    def __init__(self, args):
        import tkinter as tk
        from tkinter import ttk, scrolledtext
        self.tk = tk
        self.config = load_config(args.config)
        devices = (self.config.get('cameras') or {}).get('devices') or []
        if len(devices) != 2:
            raise SystemExit('配置里没有两台相机的 cameras.devices（848×480@30、align、undistort）')
        self.device = dict(devices[0])
        self.geometry = self.config['geometry']
        self.board = boards()[args.board]
        stamp = datetime.now().strftime('%Y%m%dT%H%M%S')
        self.folder = Path(args.record_root) / stamp; self.folder.mkdir(parents=True, exist_ok=True)
        self.log_dir = Path(args.record_root) / 'orbbec_sdk_log'
        self.cameras = {}; self.poses = None; self.roles = None; self.calibrations = 0; self.runs = 0
        self.detector = None; self.detector_state = '正在连接 GPU 服务器'; self.busy = False
        self.serials = args.serials; self.camera_state = '相机连接中'
        self.upper_height_m = args.upper_height_m; self.upper_pitch_deg = args.upper_pitch_deg; self.pose_source = None
        self.events = queue.Queue(); self.result_pixels = {}; self.photos = {}; self.runs_shown = 0

        root = self.root = tk.Tk(); root.title('双 Gemini 335L 视觉试验台（不接机械臂）'); root.geometry('1500x950')
        top = ttk.Frame(root, padding=6); top.pack(fill='x')
        self.status = tk.StringVar(value='')
        ttk.Label(top, textvariable=self.status, width=1).pack(side='left', fill='x', expand=True)
        self.run_button = ttk.Button(top, text='运行双相机视觉', command=self.start_run); self.run_button.pack(side='right', padx=4)
        ttk.Button(top, text='标定（板平放、两台都看得到）', command=self.do_calibrate).pack(side='right', padx=4)
        ttk.Button(top, text='近似位姿（不标定）', command=self.do_approximate).pack(side='right', padx=4)
        ttk.Button(top, text='重新连接相机', command=self.reconnect).pack(side='right', padx=4)
        # Tabs: live view, then one tab per stage of the last run (user 2026-12-07 "把检测、分割、
        # 箱体恢复单独做到一个标签页中"); each stage tab shows both cameras side by side.
        self.tabs = ttk.Notebook(root); self.tabs.pack(fill='both', expand=True, padx=4, pady=2)
        self.panes = {}; self.tab_frames = {}
        def pane(parent, key, title, row, col):
            frame = ttk.LabelFrame(parent, text=title, padding=2); frame.grid(row=row, column=col, sticky='nsew', padx=2, pady=2)
            frame.pack_propagate(False)
            label = ttk.Label(frame, text='—（运行后显示）', anchor='center'); label.pack(fill='both', expand=True)
            self.panes[key] = (frame, label)
        live = ttk.Frame(self.tabs, padding=2); self.tabs.add(live, text='实时画面'); self.tab_frames['live'] = live
        for row in range(2):
            live.rowconfigure(row, weight=1, uniform='r')
            for col, title in enumerate(('实时 RGB', '实时深度（0–3 m）')):
                live.columnconfigure(col, weight=1, uniform='c'); pane(live, ('live', row, col), title, row, col)
        for stage, title in STAGES:
            tab = ttk.Frame(self.tabs, padding=2); self.tabs.add(tab, text=title); self.tab_frames[stage] = tab
            tab.rowconfigure(0, weight=1)
            for col in range(2):
                tab.columnconfigure(col, weight=1, uniform='c'); pane(tab, (stage, col), title, 0, col)
        self.shown = {}
        self.text = scrolledtext.ScrolledText(root, height=14, font=('Noto Sans Mono CJK SC', 10)); self.text.pack(fill='x', padx=6, pady=4)
        self.say(f'记录目录：{self.folder}')
        if args.board != 'field':
            self.say('⚠ 打印小板标签小：合成测试里 1.3 m 外两台相机的相对位置误差约 16 mm，超过融合容差 15 mm；'
                     '确认布局请用现场 80 mm AprilGrid 板（--board field，默认）。')
        self.say(f'标定板：{self.board.name}。步骤：① 把标定板正面朝上平放在两台相机都能完整看到的地方，点"标定"；'
                 '② 拿走标定板（相机和架子不能再动），摆好纸箱，点"运行双相机视觉"。本工具不连机械臂、不发任何运动或阀门指令。')
        root.protocol('WM_DELETE_WINDOW', self.close)
        threading.Thread(target=self.open_devices, args=(args.serials,), daemon=True).start()
        threading.Thread(target=self.open_detector, daemon=True).start()
        self.pool = None; self.recovery_options = None
        threading.Thread(target=self.open_pool, daemon=True).start()
        root.after(100, self.tick)

    # -- background
    def reconnect(self):
        """Close both cameras and open them again (e.g. plugged in after start). Calibration is kept
        only if the same two serials come back; move nothing in between."""
        if self.busy:
            self.say('运行中，稍后再重连'); return
        for camera in self.cameras.values(): camera.close()
        self.cameras = {}; self.camera_state = '相机连接中'
        threading.Thread(target=self.open_devices, args=(self.serials,), daemon=True).start()

    def open_devices(self, serials):
        try:
            serials = serials or connected_serials(self.log_dir)
            if len(serials) != 2:
                raise RuntimeError(f'需要恰好两台 Gemini 335L，当前识别到 {len(serials)} 台：{serials}')
            for serial in serials:
                camera = Camera(serial, self.device, self.log_dir); camera.open(); self.cameras[serial] = camera
            for camera in self.cameras.values():
                threading.Thread(target=camera.run, daemon=True, name='camera-' + camera.serial).start()
            self.camera_state = ''
            if self.roles and set(self.roles.values()) != set(self.cameras):
                self.poses = None; self.roles = None
                self.events.put(('say', '接上的相机和标定时不同，已作废标定，请重新标定'))
            self.events.put(('say', '两台相机已开始取流：' + '，'.join(f'{s}（{c.state}）' for s, c in self.cameras.items())))
        except Exception as error:
            for camera in self.cameras.values(): camera.close()
            self.cameras = {}; self.camera_state = '相机未连接（点"重新连接相机"）'
            self.events.put(('say', f'相机连接失败：{type(error).__name__}: {error}'))

    def open_pool(self):
        try:
            from unloading_sim.workbench.single_carton.box_recovery_options import options
            self.recovery_options = options(self.config); self.pool = recovery_pool(self.config)
        except Exception as error:
            self.events.put(('say', f'箱体恢复子进程不可用，改为串行：{type(error).__name__}: {error}'))

    def open_detector(self):
        try:
            self.detector = make_detector(self.config)
            self.detector_state = getattr(self.detector, 'description', '检测器就绪')
        except Exception as error:
            self.detector_state = '检测器连接失败'
            self.events.put(('say', f'检测器连接失败：{type(error).__name__}: {error}'))

    # -- UI helpers
    def say(self, line):
        self.text.insert('end', datetime.now().strftime('%H:%M:%S  ') + line + '\n'); self.text.see('end')

    def show(self, key, pixels):
        frame, label = self.panes[key]
        w, h = max(frame.winfo_width() - 8, 64), max(frame.winfo_height() - 24, 48)
        if key[0] != 'live':
            if self.shown.get(key) == (id(pixels), w, h):
                return   # a stage image of the last run already shown at this size
            self.shown[key] = (id(pixels), w, h)
        from PIL import Image, ImageTk
        im = Image.fromarray(pixels); scale = min(w / im.width, h / im.height)
        im = im.resize((max(1, int(im.width * scale)), max(1, int(im.height * scale))), Image.BILINEAR)
        self.photos[key] = ImageTk.PhotoImage(im); label.configure(image=self.photos[key], text='')

    def row_of(self):
        """Camera serials in display order: upper first once calibrated, else by serial."""
        if self.roles:
            return [self.roles[c] for c in ('upper', 'lower')]
        return sorted(self.cameras)

    def name(self, serial):
        if self.roles:
            role = next(c for c, s in self.roles.items() if s == serial)
            return f'{LABELS[role]} {serial}'
        return serial

    def tick(self):
        try:
            while True:
                kind, value = self.events.get_nowait()
                if kind == 'say': self.say(value)
                elif kind == 'run_done': self.finish_run(*value)
        except queue.Empty:
            pass
        rows = self.row_of()
        current = next((k for k, f in self.tab_frames.items() if str(f) == str(self.tabs.select())), 'live')
        for row, serial in enumerate(rows[:2]):
            if current == 'live':
                camera = self.cameras.get(serial); f = camera.latest() if camera else None
                self.panes[('live', row, 0)][0].configure(text=f'{self.name(serial)} · 实时 RGB' + (f' #{f.rgb_number}' if f else ''))
                self.panes[('live', row, 1)][0].configure(text=f'{self.name(serial)} · 实时深度（0–3 m）')
                if f is not None:
                    self.show(('live', row, 0), f.rgb)
                    d = np.uint8(np.clip(f.depth * f.depth_scale_m / 3.0, 0, 1) * 255)
                    self.show(('live', row, 1), cv2.applyColorMap(d, cv2.COLORMAP_TURBO)[:, :, ::-1])
            else:
                title = dict(STAGES)[current]
                self.panes[(current, row)][0].configure(text=f'{self.name(serial)} · {title}' + (f'（第 {self.runs_shown} 次）' if self.runs_shown else ''))
                image = self.result_pixels.get(current, {}).get(serial)
                if image is not None:
                    self.show((current, row), image)
        cams = '；'.join(f'{self.name(s)}：{c.state}{"（" + c.error[:80] + "）" if c.error else ""}' for s, c in self.cameras.items()) or self.camera_state
        calib = {'BOARD': '已标定', 'APPROXIMATE': '近似位姿（未标定）'}.get(self.pose_source, '未标定') if self.poses else '未标定'
        self.status.set(f'{cams} | 检测：{self.detector_state} | {calib}' + (' | 运行中…' if self.busy else ''))
        self.run_button.configure(state='disabled' if self.busy else 'normal')
        self.root.after(150, self.tick)

    # -- actions
    def frames(self):
        if len(self.cameras) != 2:
            raise ValueError('两台相机还没有都连上')
        out = {s: c.latest() for s, c in self.cameras.items()}
        if any(f is None for f in out.values()):
            raise ValueError('还没有收到两台相机的图像')
        return out

    def do_calibrate(self):
        try:
            frames = self.frames()
            poses, record = calibrate(frames, self.board)
        except Exception as error:
            self.say(f'标定失败：{error}'); return
        upper, lower = sorted(poses, key=lambda s: -poses[s][2, 3])
        self.poses = {'upper': poses[upper], 'lower': poses[lower]}; self.roles = {'upper': upper, 'lower': lower}
        self.calibrations += 1; self.pose_source = 'BOARD'
        record.update(roles=self.roles, frames={s: frame_metadata(f) for s, f in frames.items()})
        write_json(self.folder / f'calibration-{self.calibrations:02d}.json', record)
        for s, f in frames.items():
            np.savez_compressed(self.folder / f'calibration-{self.calibrations:02d}-{s}.npz', rgb=f.rgb, depth=f.depth)
        self.say(f'标定完成（第 {self.calibrations} 次）：两台相机相距 {record["camera_distance_m"]*1000:.0f} mm，光轴夹角 {record["optical_axes_angle_deg"]:.1f}°')
        for role in ('upper', 'lower'):
            s = self.roles[role]; c = record['cameras'][s]; depth = c.get('depth_check') or {}
            warn = '  ⚠ 重投影偏大，检查板是否平整、是否完整可见' if c['pnp_rms_px'] > PNP_WARN_PX else ''
            self.say(f'  {LABELS[role]} {s}：离板面高 {c["height_m"]*1000:.0f} mm，光轴下倾 {c["optical_axis_down_deg"]:.1f}°，'
                     f'{c["tags"]} 个标签，重投影 {c["pnp_rms_px"]:.2f} px，深度与板面差 '
                     + (f'{depth["median_error_m"]*1000:+.1f} mm' if depth.get('median_error_m') is not None else '—') + warn)
        self.say('标定后相机和架子不能再动；动过就重新标定。现在可以拿走标定板、摆纸箱。')

    def do_approximate(self):
        """Poses without a board (APPROX_NOTE): the floor-fitted camera(s), the other at the operator
        height and pitch. Each camera's own recovery is upright; the fusion is indicative only."""
        try:
            frames = self.frames()
            poses, record = approximate_poses(frames, self.upper_height_m, self.upper_pitch_deg)
        except Exception as error:
            self.say(f'近似位姿失败：{error}'); return
        upper, lower = sorted(poses, key=lambda s: -poses[s][2, 3])
        self.poses = {'upper': poses[upper], 'lower': poses[lower]}; self.roles = {'upper': upper, 'lower': lower}
        self.calibrations += 1; self.pose_source = 'APPROXIMATE'
        record.update(roles=self.roles, frames={s: frame_metadata(f) for s, f in frames.items()})
        write_json(self.folder / f'approximate-poses-{self.calibrations:02d}.json', record)
        self.say(f'近似位姿（未标定，第 {self.calibrations} 次）：')
        for role in ('upper', 'lower'):
            s = self.roles[role]; c = record['cameras'][s]; fit = record['floor_fit'][s]
            how = (f'地面拟合（占 {fit["inlier_fraction"]*100:.0f}% 点，残差 {fit["residual_mm_p50"]:.1f} mm，横滚 {fit["roll_deg"]:+.1f}°）'
                   if c['source'] == 'FLOOR_FIT' else '看不到地面，用给定高度与俯仰')
            self.say(f'  {LABELS[role]} {s}：离地 {c["height_m"]*100:.1f} cm，光轴下倾 {c["optical_axis_down_deg"]:.1f}° — {how}')
        self.say('  两台假设在同一竖杆上、朝向相同（未测）：每台各自的箱体恢复可信，重叠处的配对与核对仅供参考。')

    def start_run(self):
        if self.busy: return
        try:
            if not self.poses: raise ValueError('请先标定，或点"近似位姿（不标定）"')
            if self.detector is None: raise ValueError('检测器尚未就绪：' + self.detector_state)
            frames = self.frames()
        except Exception as error:
            self.say(f'不能运行：{error}'); return
        self.busy = True; self.runs += 1
        threading.Thread(target=self.run_worker, args=(self.runs, frames), daemon=True).start()

    def run_worker(self, number, frames_by_serial):
        try:
            frames = {role: frames_by_serial[s] for role, s in self.roles.items()}
            results, inference_s = detect_both(self.detector, frames)
            run = run_vision(frames, results, self.poses, ['upper', 'lower'], self.geometry, pool=self.pool, options=self.recovery_options)
            folder = self.folder / f'run-{number:03d}'
            lines, by_stage = save_run(folder, frames, results, self.poses, run, inference_s, self.geometry, self.pose_source,
                                       f'calibration-{self.calibrations:02d}.json' if self.pose_source == 'BOARD'
                                       else f'approximate-poses-{self.calibrations:02d}.json',
                                       threshold=self.config['detector'].get('box_threshold'))
            pixels = {stage: {self.roles[role]: image for role, image in images.items()} for stage, images in by_stage.items()}
            self.events.put(('run_done', (number, folder, lines, pixels)))
        except Exception as error:
            import traceback
            self.events.put(('say', f'第 {number} 次运行失败：{type(error).__name__}: {error}'))
            (self.folder / f'run-{number:03d}-error.txt').write_text(traceback.format_exc(), encoding='utf-8')
            self.busy = False

    def finish_run(self, number, folder, lines, pixels):
        self.busy = False; self.result_pixels = pixels; self.runs_shown = number
        self.tabs.select(self.tab_frames['recover'])
        self.say(f'第 {number} 次双相机视觉（记录 {folder.name}）：')
        for line in lines: self.say(line)

    def close(self):
        for camera in self.cameras.values(): camera.close()
        if self.pool is not None:
            try: self.pool.close()
            except Exception: pass
        if self.detector is not None and hasattr(self.detector, 'close'):
            threading.Thread(target=self.detector.close, daemon=True).start()
        self.root.destroy()


def headless(args):
    """No window: open both cameras, take poses (board or approximate) from their newest frames, then
    ``args.runs`` vision runs with the same records as the window (for tests driven from a terminal)."""
    config = load_config(args.config); devices = config['cameras']['devices']; folder = Path(args.record_root) / datetime.now().strftime('%Y%m%dT%H%M%S')
    folder.mkdir(parents=True); log_dir = Path(args.record_root) / 'orbbec_sdk_log'
    serials = args.serials or connected_serials(log_dir)
    if len(serials) != 2:
        raise SystemExit(f'需要恰好两台 Gemini 335L，当前识别到 {len(serials)} 台：{serials}')
    print('记录目录', folder, flush=True)
    detector_box = {}
    threading.Thread(target=lambda: detector_box.update(d=make_detector(config)), daemon=True).start()
    cameras = {}
    try:
        for s in serials:
            cameras[s] = Camera(s, dict(devices[0]), log_dir); cameras[s].open()
            threading.Thread(target=cameras[s].run, daemon=True).start()
        def newest(after=None):
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                out = {s: c.latest() for s, c in cameras.items()}
                if all(f is not None and (after is None or f.stamp.received_monotonic_ns > after) for f in out.values()):
                    return out
                bad = [f'{s}: {c.error}' for s, c in cameras.items() if c.state.startswith('采集失败（已重试')]
                if bad: raise RuntimeError('相机采集失败：' + '；'.join(bad))
                time.sleep(.05)
            raise RuntimeError('20 s 内没有拿到两台相机的新帧：' + '；'.join(f'{s} {c.state} {c.error[:120]}' for s, c in cameras.items()))
        frames = newest()
        if args.poses == 'board':
            poses, record = calibrate(frames, boards()[args.board]); name = 'calibration-01.json'; source = 'BOARD'
        else:
            poses, record = approximate_poses(frames, args.upper_height_m, args.upper_pitch_deg); name = 'approximate-poses-01.json'; source = 'APPROXIMATE'
        upper, lower = sorted(poses, key=lambda s: -poses[s][2, 3]); roles = {'upper': upper, 'lower': lower}
        record.update(roles=roles, frames={s: frame_metadata(f) for s, f in frames.items()}); write_json(folder / name, record)
        for role in ('upper', 'lower'):
            c = record['cameras'][roles[role]]
            print(f"{LABELS[role]} {roles[role]}：离地 {c['height_m']*100:.1f} cm，光轴下倾 {c['optical_axis_down_deg']:.1f}°"
                  + (f"（{c['source']}）" if 'source' in c else f"（标定，重投影 {c['pnp_rms_px']:.2f} px）"), flush=True)
        role_poses = {r: poses[s] for r, s in roles.items()}
        from unloading_sim.workbench.single_carton.box_recovery_options import options as box_options
        pool = recovery_pool(config)
        while 'd' not in detector_box:
            time.sleep(.1)
        try:
            for number in range(1, args.runs + 1):
                stamp = max(f.stamp.received_monotonic_ns for f in frames.values()) if number > 1 else None
                by_serial = newest(stamp) if number > 1 else frames
                fr = {r: by_serial[s] for r, s in roles.items()}
                results, inference_s = detect_both(detector_box['d'], fr)
                run = run_vision(fr, results, role_poses, ['upper', 'lower'], config['geometry'], pool=pool, options=box_options(config))
                lines, _ = save_run(folder / f'run-{number:03d}', fr, results, role_poses, run, inference_s, config['geometry'], source, name,
                                    threshold=config['detector'].get('box_threshold'))
                print(f'== 第 {number} 次（{folder.name}/run-{number:03d}）', flush=True)
                for line in lines: print(line, flush=True)
                frames = by_serial
        finally:
            if pool is not None: pool.close()
            detector_box['d'].close()
    finally:
        for c in cameras.values(): c.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=str(DEFAULT_CONFIG), help='含 cameras / detector / geometry 的配置（默认双相机视觉模板）')
    p.add_argument('--board', default='field', choices=sorted(boards()), help='field=现场 AprilGrid 5×5·80 mm；a3/a4=打印板')
    p.add_argument('--serials', nargs=2, metavar='SERIAL', help='两台相机的序列号（默认用当前接着的两台）')
    p.add_argument('--record-root', default=str(ROOT / 'outputs/dual_camera_bench'))
    p.add_argument('--upper-height-m', type=float, default=1.455, help='近似位姿：看不到地面的相机离地高度（用户 2026-12-07 三脚架 145.5 cm）')
    p.add_argument('--upper-pitch-deg', type=float, default=0., help='近似位姿：看不到地面的相机光轴下倾角（用户：视线水平）')
    p.add_argument('--headless', action='store_true', help='不开窗口：取帧、定位姿、运行 --runs 次，结果打印并写记录')
    p.add_argument('--poses', default='approximate', choices=('approximate', 'board'), help='无窗口模式的位姿来源')
    p.add_argument('--runs', type=int, default=1)
    args = p.parse_args()
    if args.headless:
        headless(args); return
    Bench(args).root.mainloop()


if __name__ == '__main__':
    main()
