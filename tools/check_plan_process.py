"""Offline check of batch_preplan_process SEPARATE_PROCESS on a saved field frame (2026-12-05).

For one saved record: carton 1 is planned in this process (the batch head), then carton 2 of
the batch queue on the predicted scene (carton 1 taken, its drop envelope an obstacle, start =
carton 1's q_return) twice from the same inputs:

  A. in this process (lifecycle.plan_cycle_isolated, the unchanged in-process preplan);
  B. in the planning process (plan_process.PlanProcess), promoted here: permits issued by
     this process's Authority, the binding recomputed here, every package then verified with
     ``Authority.verify(package, planner.binding())`` exactly as the execution claim does.

While A and B run, a ticker thread here sleeps 20 ms per step (like the cycle supervisor)
and records how late it wakes: the largest gap is what a cycle check in this process would
have seen. A and B are compared segment by segment (points/collision path digests,
durations, audit conclusions, target, candidate, q_release). Planning only: no device, no
motion, no valve; every permit is revoked at the end; nothing is executable.

Usage: python tools/check_plan_process.py RECORD --config CFG --output DIR [--order AB|BA] [--facing -1 0]
"""
import argparse
import gc
import hashlib
import json
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

from unloading_sim.workbench.contracts import Stamp  # noqa: E402
from unloading_sim.workbench.controlled.trajectory import Authority  # noqa: E402
from unloading_sim.workbench.coordinates import Installation, CoordinateModel  # noqa: E402
from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA  # noqa: E402
from unloading_sim.workbench.single_carton.config import load  # noqa: E402
from unloading_sim.workbench.single_carton.planner import SinglePlanner  # noqa: E402
from unloading_sim.workbench.single_carton import batch as B  # noqa: E402
from unloading_sim.workbench.single_carton.runtime import released_drop_object  # noqa: E402
from unloading_sim.workbench.single_carton.plan_process import PlanProcess, StaticObservation, policy  # noqa: E402
from unloading_sim.workbench.continuous import job as J  # noqa: E402


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o)).encode()).hexdigest()


def plan_key(plan):
    segments = []
    for s in plan['segments']:
        pk = s['package']; pr = pk['prepared']; ev = pk.get('evidence') or {}
        segments.append(dict(stage=s['stage'], points=digest(pr.get('points')), collision_path=digest(pr.get('collision_path')),
                             time_scale=pr.get('time_scale'), send_duration_s=pr.get('send_duration_s'),
                             native_plan=ev.get('native_plan'), sent_path_collision=ev.get('sent_path_collision')))
    return dict(target=plan['target']['id'], candidate=digest(plan.get('candidate')), q_release=plan.get('q_release'),
                q_return=plan.get('q_return'), segments=segments)


class Ticker:
    def __init__(self, step=.02):
        self.step, self.gaps, self.stop = step, [], threading.Event()
        self.gc = []; self._gc_start = None
        gc.callbacks.append(self._on_gc)
        self.threads_at_start = sorted(t.name for t in threading.enumerate())
        self.thread = threading.Thread(target=self.run, daemon=True, name='ticker'); self.thread.start()

    def _on_gc(self, phase, info):
        if phase == 'start':
            self._gc_start = time.perf_counter()
        elif self._gc_start is not None:
            self.gc.append((info['generation'], time.perf_counter() - self._gc_start)); self._gc_start = None

    def run(self):
        last = time.monotonic()
        while not self.stop.is_set():
            time.sleep(self.step)
            now = time.monotonic(); self.gaps.append(now - last); last = now

    def result(self):
        self.stop.set(); self.thread.join(1)
        if self._on_gc in gc.callbacks:
            gc.callbacks.remove(self._on_gc)
        g = np.asarray(self.gaps)
        return dict(samples=len(g), max_s=float(g.max()) if len(g) else None, p99_s=float(np.percentile(g, 99)) if len(g) else None,
                    over_100ms=int((g > .1).sum()), over_50ms=int((g > .05).sum()),
                    gc_collections=len(self.gc), gc_max_s=max((d for _, d in self.gc), default=0.),
                    gc_gen2=[round(d, 4) for gen, d in self.gc if gen == 2], threads_at_start=self.threads_at_start)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('record'); ap.add_argument('--config', required=True); ap.add_argument('--output', required=True)
    ap.add_argument('--order', default='AB', help='run sequence of A (in-process) and B (planning process), e.g. AB, BA, ABAB')
    ap.add_argument('--facing', type=float, nargs=2, default=[-1., 0.])
    a = ap.parse_args()
    record = Path(a.record).resolve(); out = Path(a.output).resolve(); out.mkdir(parents=True, exist_ok=False)
    config = load(Path(a.config))
    setting = policy(config)
    if setting is None:
        raise SystemExit('the configuration needs batch_preplan_process')
    config['record_root'] = config['execution']['record_root'] = str(out / 'workers')
    obs = json.loads((record / 'observation.json').read_text())
    geometry = json.loads((record / 'geometry.json').read_text())
    boxes, rejected = geometry['boxes'], geometry.get('rejected', [])
    scene = json.loads((record / 'site-scene.json').read_text())
    camera = np.asarray(obs['T_world_camera'], float)[:3, 3]
    order = J.target_order(boxes, rejected, dict(mode='TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT', layer_tolerance_m=0.05, basis='offline',
                                                 facing_base_xy=list(a.facing), facing_basis='offline'), camera)
    queue, membership = J.ContinuousJob._batch_queue(None, order, boxes, rejected, camera)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    process = PlanProcess(config, planner, setting)
    planner.build()
    if config.get('resident_workers'):
        planner.resident_pool().wait_ready(240.)
    process.ready.wait(300)
    report = dict(schema='eco65_plan_process_check_v1', record=str(record), queue=queue, order=a.order,
                  process=process.status(), scope='OFFLINE_PLANNING_ONLY_NOT_EXECUTABLE')

    # A measured lift (lift_control, 2026-12-16): the scene's frozen height, which must be one of this configuration.
    from unloading_sim.workbench.single_carton.lift_height import sensor_source
    lift_state = scene.get('observation_lift_state') if sensor_source(config) else None
    report['lift_state'] = lift_state

    def observation(q, folder_scene):
        return StaticObservation(q, model.tcp(np.asarray(q, float)).tolist(),
                                 SimpleNamespace(stamp=Stamp.receive(), observation_id=folder_scene['observation_id']),
                                 {'source': 'LIVE'}, dict(observation_id=folder_scene['observation_id'],
                                                          source='OFFLINE_PLAN_PROCESS_CHECK_NOT_EXECUTABLE', q_start=list(map(float, q))),
                                 obs['T_world_camera'], lift_state)
    try:
        if len(queue) < 2:
            raise SystemExit(f'batch queue {queue}: needs two cartons')
        started = time.monotonic()
        (out / 'carton-1').mkdir()
        head = planner.plan_cycle(observation(obs['q_start'], scene), boxes, out / 'carton-1', lambda _: None, list(queue),
                                  lambda: False, scene=scene)
        report['head'] = dict(target=head['target']['id'], planning_s=time.monotonic() - started)
        taken = [head['target']]
        rest = queue[queue.index(head['target']['detection_index']) + 1:]
        world_scene, world_boxes, prediction = B.predicted_scene(scene, boxes, [b['id'] for b in taken], camera,
                                                                 hidden_behind=B.hidden_behind_settings(
                                                                     ((config.get('continuous_job') or {}).get('batch') or {}).get('hidden_behind_taken')))
        start = head.get('q_return') or head['q_start']
        drop = released_drop_object(head, 'carton-1')
        runs = {}
        # cross_cycle_inheritance: every PLAN_READY plan appends its approach configuration to
        # <record folder parent>/cross-cycle-inheritance.json and later plans with the same q_start
        # use it as an IK seed. Each run here starts from the file as it was after carton 1, so
        # A and B see the same inputs (otherwise the later run gets one more seed).
        store = out / 'cross-cycle-inheritance.json'
        stored = store.read_bytes() if store.exists() else None
        seen = {}
        for letter in a.order:
            if stored is None:
                store.unlink(missing_ok=True)
            else:
                store.write_bytes(stored)
            seen[letter] = seen.get(letter, 0) + 1
            name = letter if seen[letter] == 1 else f'{letter}{seen[letter]}'
            folder = out / f'carton-2-{name}'; folder.mkdir()
            planner.next_drop_obstacle = drop
            ticker = Ticker(); t0 = time.monotonic(); error = None; key = None; extra = {}
            try:
                if letter == 'A':
                    pre = planner.plan_cycle_isolated(observation(start, world_scene), world_boxes, folder, lambda _: None, list(rest),
                                                      lambda: False, scene=world_scene)
                    elapsed = time.monotonic() - t0; tick = ticker.result()
                    key = plan_key(pre.plan); pre.discard('OFFLINE_CHECK'); pre.wait_cleanup(120)
                else:
                    pre = process.plan(observation(start, world_scene), world_boxes, folder, list(rest), lambda: False, lambda _: None,
                                       world_scene, False)
                    elapsed = time.monotonic() - t0; tick = ticker.result()
                    t1 = time.monotonic(); plan = pre.promote(); extra['promote_s'] = time.monotonic() - t1
                    binding = planner.binding()
                    for s in plan['segments']:
                        planner.authority.verify(s['package'], binding)   # the execution claim's check
                    extra.update(verified_packages=len(plan['segments']), status=dict(pre.status))
                    key = plan_key(plan)
            except Exception as e:
                elapsed = time.monotonic() - t0; tick = ticker.result(); error = f'{type(e).__name__}: {e}'[:800]
            finally:
                planner.next_drop_obstacle = None
            runs[name] = dict(planning_s=elapsed, ticker=tick, error=error, key=key, **extra)
            print(json.dumps(dict(run=name, planning_s=round(elapsed, 2), ticker_max_s=tick['max_s'], over_100ms=tick['over_100ms'],
                                  gc_max_s=round(tick['gc_max_s'], 4), gc_gen2=tick['gc_gen2'],
                                  error=error, target=(key or {}).get('target'))), flush=True)
        ka, kb = (runs.get('A') or {}).get('key'), (runs.get('B') or {}).get('key')
        report['repeats_identical'] = {n: r['key'] == runs[n[0]]['key'] for n, r in runs.items() if len(n) > 1}
        report.update(runs=runs, predicted_scene=prediction,
                      identical=ka is not None and kb is not None and ka == kb,
                      differences=None if ka is None or kb is None else sorted(
                          [k for k in ka if k != 'segments' and ka[k] != kb[k]] +
                          [f"{i}:{s['stage']}:{f}" for i, (s, t) in enumerate(zip(ka['segments'], kb['segments'])) for f in s if s[f] != t.get(f)]))
    finally:
        report['process_final'] = process.status()
        process.close(); planner.authority.invalidate(); planner.close()
        (out / 'plan-process-check.json').write_text(json.dumps(report, indent=1, ensure_ascii=False, default=str))
    print(json.dumps(dict(identical=report.get('identical'), differences=report.get('differences'), repeats_identical=report.get('repeats_identical'))))


if __name__ == '__main__':
    main()
