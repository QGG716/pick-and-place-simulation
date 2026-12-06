"""Round 4 task 2.1: the real "segmentation result arrives -> scene ready" path, per frame, on saved records.

The path is TaskManager.perceive itself (the methods are borrowed, not copied): the box recovery pool
(box_recovery_processes / box_recovery_transport of the configuration), the resident scene precompute child
(scene_build SPLIT_PARALLEL), the planner build, the robot self filter, the cached STEP layout and build_scene
with its laps. As in the standing observation (standing.py), the precompute is submitted when the frame is
captured and the segmentation result "arrives" --inference-delay-s later (default 0.61 s, the measured
detection + segmentation median); then perceive runs. Children, planner, self filter and layout are created
once before the first frame (resident in the field process). Records are written as the runtime writes them
(async evidence writer when the configuration enables it).

Per frame: arrival -> scene ready (perceive's return), the spans inside it (observe.reconstruct,
observe.scene_precompute_wait, observe.build_scene and every scene.* lap, records), the precompute's own
time from capture, and - in a separate serial pass after the timed window - each detection's recovery time
with the same options, so that the transport/scheduling overhead of the pool is
reconstruct wall - (detections scheduled in submission order on the pool's processes).

No device, no motion, no valve. Outputs one JSON (--output) with per-frame rows and median / p95 / mean.
Usage: perception_path_bench.py RECORD_DIR... --config CFG --output OUT.json [--repeat N] [--inference-delay-s S]
"""
import argparse
import json
import math
import os
import platform
import statistics as st
import sys
import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault('ECO65_TIMING', '1')
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

import numpy as np  # noqa: E402

from unloading_sim.workbench import timing  # noqa: E402
from unloading_sim.workbench.single_carton.config import load  # noqa: E402
from unloading_sim.workbench.single_carton.runtime import TaskManager  # noqa: E402


def p95(v):
    v = sorted(v)
    return v[min(len(v) - 1, max(0, math.ceil(.95 * len(v)) - 1))]


def stats(v):
    v = [x for x in v if x is not None]
    return dict(n=len(v), median=round(st.median(v), 3), p95=round(p95(v), 3), mean=round(st.mean(v), 3),
                max=round(max(v), 3)) if v else dict(n=0)


def machine():
    info = dict(platform=platform.platform(), python=platform.python_version(), kernel=platform.release(),
                kernel_version=platform.version(), threads=os.cpu_count())
    try:
        for line in Path('/proc/cpuinfo').read_text().splitlines():
            if line.startswith('model name'):
                info['cpu'] = line.split(':', 1)[1].strip()
                break
    except OSError:
        pass
    try:   # hybrid Intel: cpu_core / cpu_atom sysfs lists
        for kind in ('cpu_core', 'cpu_atom'):
            p = Path(f'/sys/devices/{kind}/cpus')
            if p.exists():
                info[kind + '_cpus'] = p.read_text().strip()
    except OSError:
        pass
    info['preempt'] = 'PREEMPT_DYNAMIC' if 'PREEMPT_DYNAMIC' in platform.version() else platform.version()
    return info


class Bench:
    """The TaskManager attributes perceive reads, with TaskManager's own methods."""
    perceive = TaskManager.perceive
    _box_recovery_pool = TaskManager._box_recovery_pool
    _scene_precompute = TaskManager._scene_precompute
    _rejected_contact_pool = TaskManager._rejected_contact_pool
    submit_scene_precompute = TaskManager.submit_scene_precompute

    def __init__(self, config, planner, model):
        self.config, self.planner, self.model = config, planner, model
        self.precompute_lock = threading.Lock()
        self.scene_pool = self.box_pool = self.contact_pool = None
        self.self_filter = None
        self.backend = SimpleNamespace(observation_generation=0)

    def close(self):
        for pool in (self.box_pool, self.scene_pool, self.contact_pool):
            close = getattr(pool, 'close', None)
            if close is not None:
                try:
                    close()
                except Exception:
                    pass


def load_record(record):
    obs = json.loads((record / 'observation.json').read_text())
    with np.load(record / 'observation.npz', allow_pickle=False) as saved:
        rgb, depth = saved['rgb'], saved['depth']
    with np.load(record / 'segmentation.npz', allow_pickle=False) as saved:
        masks = tuple(saved[f'mask_{i}'].astype(bool) for i in range(len(saved.files)))
    old = json.loads((record / 'geometry.json').read_text()) if (record / 'geometry.json').is_file() else \
        json.loads((record / 'detections.json').read_text())
    detections = old.get('detections') or [dict(label='saved-mask')] * len(masks)
    frame = SimpleNamespace(observation_id=obs['observation_id'], rgb=rgb, depth=depth, intrinsics=obs['intrinsics'],
                            depth_scale_m=obs['depth_scale_m'], stamp=SimpleNamespace(source='SAVED_RECORD_OFFLINE_BENCH'))
    observation = SimpleNamespace(frame=frame, world_camera=obs['T_world_camera'], q_capture=obs['q_capture'], generation=0,
                                  lift_state=None)
    # The saved segmentation is that frame's own (same observation id); Source.LIVE only passes reconstruct()'s
    # same-frame guard inside this offline bench (nothing here is a task observation or a plan input).
    from unloading_sim.workbench.contracts import Source
    result = SimpleNamespace(observation_id=obs['observation_id'], detections=detections, masks=masks, source=Source.LIVE,
                             provenance='SAVED_RECORD_OFFLINE_BENCH')
    return observation, result


def schedule(times, processes):
    """Wall of ``times`` taken in order by ``processes`` workers (each takes the next when free)."""
    free = [0.] * max(1, processes)
    for t in times:
        k = min(range(len(free)), key=lambda i: free[i])
        free[k] += t
    return max(free) if times else 0.


def serial_detection_times(observation, result, config):
    """Each pending detection's _recover_one time, serially, after the timed window (same options; the
    duplicate and outside-workspace detections that the loop never recovers are skipped as in _recover_boxes)."""
    from unloading_sim.workbench.single_carton.box_recovery_options import options as box_options
    from unloading_sim.workbench.single_carton import perception
    from unloading_sim.workbench.single_carton.size_policy import size_policy
    from unloading_sim.workbench.single_carton.geometry import transform
    from unloading_sim.workbench.detection import metric_points
    f = observation.frame
    points = metric_points(f)
    geometry = config.get('geometry')
    bounds = (config.get('site') or {}).get('workspace_bounds_m')
    opts = box_options(config)
    policy = size_policy(geometry)
    seen, out = [], []
    with timing.suppressed():
        for i, (item, mask) in enumerate(zip(result.detections, result.masks)):
            if any(np.count_nonzero(mask & prev) / max(1, np.count_nonzero(mask | prev)) >= .95 for prev in seen):
                continue
            seen.append(mask)
            if bounds is not None:
                valid = mask & np.isfinite(points).all(-1) & (points[..., 2] > .1) & (points[..., 2] < 3.)
                surface = transform(observation.world_camera, points[valid]); lo, hi = np.asarray(bounds)
                if len(surface) and not np.any(np.all((surface >= lo) & (surface <= hi), axis=1)):
                    continue
            t = time.perf_counter()
            perception._recover_one(f, points, observation.world_camera, item, result.masks, i, geometry, policy, opts)
            out.append(round(time.perf_counter() - t, 4))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('records', nargs='+')
    ap.add_argument('--config', required=True, type=Path)
    ap.add_argument('--output', required=True, type=Path)
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--inference-delay-s', type=float, default=.61)
    ap.add_argument('--no-serial-pass', action='store_true')
    a = ap.parse_args()
    if not timing.ENABLED:
        raise SystemExit('ECO65_TIMING must be 1')
    config = load(a.config)
    work = Path(tempfile.mkdtemp(prefix='eco65-perception-bench-'))
    config['record_root'] = str(work / 'workers')
    # Same robot model and planner construction as tools/replay_single_carton_record.py.
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    bench = Bench(config, planner, model)
    evidence = None
    if config.get('async_evidence') is True:
        from unloading_sim.workbench.single_carton.evidence import EvidenceWriter
        evidence = EvidenceWriter('observation-evidence')
    started = time.monotonic()
    # Resident pieces, as _observation_prewarm builds them at entry start (not part of any frame).
    planner.build()
    from unloading_sim.workbench.single_carton.self_filter import RobotSelfFilter
    bench.self_filter = RobotSelfFilter(planner.init['parameters']['robot_description'], model)
    bench._scene_precompute(); bench._box_recovery_pool(); bench._rejected_contact_pool()
    if config.get('site_layout') is not None:
        from unloading_sim.workbench.single_carton.site_layout import load_layout
        load_layout(config, ROOT)
    prewarm_s = time.monotonic() - started
    timing.recorder.take()
    rows = []
    try:
        for rep in range(a.repeat):
            for rec in a.records:
                record = Path(rec)
                observation, result = load_record(record)
                folder = work / f'rep{rep + 1}' / record.name
                folder.mkdir(parents=True)

                def write(name, value, **options):
                    if evidence is not None:
                        evidence.write_json(folder / name, value, name, **options)
                    else:
                        timing.write_json(folder / name, value, name, **options)

                def write_npz(name, arrays):
                    if evidence is not None:
                        evidence.write_npz(folder / name, arrays, name)
                    else:
                        np.savez_compressed(folder / name, **arrays)
                capture = time.monotonic()
                precomputed = bench.submit_scene_precompute(observation)
                pre_done = {}
                if precomputed is not None:
                    precomputed.add_done_callback(lambda _f: pre_done.setdefault('t', time.monotonic()))
                time.sleep(max(0., a.inference_delay_s - (time.monotonic() - capture)))
                arrival = time.monotonic()
                target = SimpleNamespace(boxes=[], scene=None)
                rejected = bench.perceive(observation, result, target, write, write_npz, lambda path: planner.track(path),
                                          lambda: False, lambda _text: None, precomputed)
                ready = time.monotonic()
                if evidence is not None:
                    evidence.flush(timeout=120)
                flushed = time.monotonic()
                events, _ = timing.recorder.take(since=arrival - 1e-6)
                spans = {}
                for e in events:
                    if e.get('start_monotonic_s') is None or e['start_monotonic_s'] > ready:
                        continue
                    if e.get('thread') != threading.current_thread().name and not e['name'].startswith(('scene.', 'observe.')):
                        continue
                    spans[e['name']] = round(spans.get(e['name'], 0.) + e['duration_s'], 4)
                row = dict(rep=rep + 1, record=record.name, detections=len(result.detections), boxes=len(target.boxes),
                           rejected=len(rejected), arrival_to_scene_ready_s=round(ready - arrival, 4),
                           records_flush_after_ready_s=round(flushed - ready, 4),
                           precompute_from_capture_s=round(pre_done['t'] - capture, 4) if 't' in pre_done else None,
                           precompute_done_before_arrival=('t' in pre_done and pre_done['t'] <= arrival), spans=spans)
                if not a.no_serial_pass and rep == 0:
                    times = serial_detection_times(observation, result, config)
                    from unloading_sim.workbench.single_carton.box_recovery_pool import settings
                    n = settings(config)
                    row['detection_recovery_s'] = times
                    row['detections_scheduled_s'] = round(schedule(times, n) if n > 0 else sum(times), 4)
                    rec_wall = spans.get('observe.reconstruct')
                    row['pool_overhead_s'] = round(rec_wall - row['detections_scheduled_s'], 4) if rec_wall is not None else None
                rows.append(row)
                print(json.dumps({k: row[k] for k in ('rep', 'record', 'arrival_to_scene_ready_s')}), flush=True)
    finally:
        bench.close()
        if evidence is not None:
            evidence.close()
    names = sorted({k for r in rows for k in r['spans']})
    out = dict(schema='eco65_round4_perception_path_v1', config=str(a.config), records=a.records, repeat=a.repeat,
               inference_delay_s=a.inference_delay_s, machine=machine(), prewarm_s=round(prewarm_s, 2),
               switches={k: config.get(k) for k in ('box_recovery_processes', 'box_recovery_transport', 'box_recovery_early_reject',
                                                    'box_recovery_implementation', 'scene_build', 'scene_build_implementation',
                                                    'observation_mode', 'async_evidence', 'rejected_contact_evidence')},
               summary=dict(arrival_to_scene_ready_s=stats([r['arrival_to_scene_ready_s'] for r in rows]),
                            spans={n: stats([r['spans'].get(n, 0.) for r in rows]) for n in names},
                            detection_recovery_s=stats([t for r in rows for t in r.get('detection_recovery_s', [])]),
                            pool_overhead_s=stats([r.get('pool_overhead_s') for r in rows]),
                            precompute_from_capture_s=stats([r.get('precompute_from_capture_s') for r in rows]),
                            precompute_done_before_arrival=sum(1 for r in rows if r['precompute_done_before_arrival'])),
               rows=rows)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps(out['summary']['arrival_to_scene_ready_s']))


if __name__ == '__main__':
    main()
