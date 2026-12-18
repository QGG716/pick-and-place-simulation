"""Offline batch feasibility on saved field frames (task 2026-12-03, step 0f).

For one saved record (frozen scene, saved geometry and masks): the layer order
(TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT, facing the stack along ``--facing``), the
batch queue (measured boxes of the first layer up to the first carton the frame
cannot measure), then carton 1 planned on the frame's scene from the record's
start, carton k > 1 on the predicted scene (batch.predicted_scene with cartons
1..k-1 taken) from carton k-1's end pose, with carton k-1's drop envelope as an
obstacle of its approach/contact/detach (as the job does). Later cartons use the
fast tier only when ``--fast`` (decision N: no slow fallback inside a batch).
Stops at the first carton without a plan. Reports per carton the planning time
and outcome, the batch size and why it stopped. Planning only: no device, no
permit outlives the call, nothing executable.

``--job-cache`` runs the frame's cartons as one job of the 5d cache (decision P; ECO65_VERIFY_JOB_CACHE=1
recomputes every hit); ``--detach-end-precheck`` turns on 5f.
Usage: python tools/batch_feasibility.py RECORD --config CFG --output DIR [--start-arm-deg 5 x deg] [--fast]
       [--job-cache] [--detach-end-precheck]
"""
import argparse
import json
import shutil
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

from unloading_sim.workbench import timing  # noqa: E402
from unloading_sim.workbench.contracts import Stamp  # noqa: E402
from unloading_sim.workbench.controlled.trajectory import Authority  # noqa: E402
from unloading_sim.workbench.coordinates import Installation, CoordinateModel  # noqa: E402
from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA  # noqa: E402
from unloading_sim.workbench.single_carton.config import load  # noqa: E402
from unloading_sim.workbench.single_carton.planner import SinglePlanner  # noqa: E402
from unloading_sim.workbench.single_carton import batch as B  # noqa: E402
from unloading_sim.workbench.single_carton.runtime import released_drop_object  # noqa: E402
from unloading_sim.workbench.continuous import job as J  # noqa: E402


def observation(q, model, scene, obs, return_j1_rad=None):
    return SimpleNamespace(q_start=tuple(map(float, q)), world_tcp_start=model.tcp(np.asarray(q, float)).tolist(), return_j1_rad=return_j1_rad,
                           frame=SimpleNamespace(stamp=Stamp.receive(), observation_id=scene['observation_id']),
                           robot_sample={'source': 'LIVE'}, world_camera=obs['T_world_camera'],
                           metadata=lambda: dict(observation_id=scene['observation_id'], source='OFFLINE_BATCH_FEASIBILITY_NOT_EXECUTABLE',
                                                 q_start=list(map(float, q))))


class GilProbe:
    """--gil-probe (measurement only): a daemon thread asks for a 1 ms sleep in a loop; how much later than asked it
    runs again is the time it waited for the interpreter (GIL) and the CPU. mark() / summary(mark) give the samples
    of one window."""
    def __init__(self, period_s=0.001):
        import threading
        self.period = period_s; self.samples = []; self.lock = threading.Lock()
        threading.Thread(target=self.run, daemon=True, name='gil-probe').start()

    def run(self):
        while True:
            t = time.perf_counter(); time.sleep(self.period); late = time.perf_counter() - t - self.period
            with self.lock:
                self.samples.append(late)

    def mark(self):
        with self.lock:
            return len(self.samples)

    def summary(self, mark):
        with self.lock:
            s = np.asarray(self.samples[mark:], float)
        if not len(s):
            return dict(samples=0)
        return dict(samples=int(len(s)), late_p50_ms=float(np.percentile(s, 50) * 1e3), late_p95_ms=float(np.percentile(s, 95) * 1e3),
                    late_p99_ms=float(np.percentile(s, 99) * 1e3), late_max_ms=float(s.max() * 1e3),
                    late_over_5ms=int((s > .005).sum()), late_over_20ms=int((s > .02).sum()), late_sum_s=float(s.sum()))


def copy_stores(source, target):
    for name in ('cross-cycle-inheritance.json', 'release-side-cache.json'):
        if (source / name).is_file():
            shutil.copy2(source / name, target / name)


def motion_summary(plan, model):
    """Per segment send durations, the approach via (if any) and the carried carton's edge angle from base X/Y at the
    release (FK of q_release with the plan's attachment; release_pose edge_alignment, 2026-12-09)."""
    from unloading_sim.workbench.single_carton import release_pose as rp
    out = dict(segments_s={s['stage']: round(float(s['package']['prepared']['send_duration_s']), 3) for s in plan['segments']},
               approach_via=(((plan['segments'][0]['package'].get('evidence') or {}).get('planner') or {}).get('approach_via')),
               q_return_j1_deg=None if plan.get('q_return') is None else float(np.rad2deg(plan['q_return'][0])),
               observation_return=plan.get('observation_return'))
    try:
        att = np.asarray(plan['binding']['physical_cycle']['attachment'], float)
        pose = np.asarray(model.world_from_base, float) @ model.frames(np.asarray(plan['q_release'], float))['link_6'] @ att
        off, tilt = rp.edge_angle(pose[:3, :3])
        out.update(release_carton_edge_from_base_xy_deg=float(np.degrees(off)), release_carton_vertical_tilt_deg=tilt,
                   release_point_m=[float(x) for x in pose[:3, 3]])
    except Exception as e:
        out['release_edge_error'] = f'{type(e).__name__}: {e}'
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('record'); ap.add_argument('--config', required=True); ap.add_argument('--output', required=True)
    ap.add_argument('--start-arm-deg', type=float, nargs=5)
    ap.add_argument('--facing', type=float, nargs=2, default=[-1., 0.], help='base -> stack (B8 facing)')
    ap.add_argument('--fast', action='store_true', help='decision N: fast tier, later cartons fast only')
    ap.add_argument('--max-cartons', type=int, default=6)
    ap.add_argument('--job-cache', action='store_true', help='5d: one job cache for the frame (decision P)')
    ap.add_argument('--detach-end-precheck', action='store_true', help='5f: detach end before the release region')
    ap.add_argument('--overlap', action='store_true',
                    help='round 2 2.4: as the job with fake IO and zero motion - promote each preplan at PLAN_READY without waiting for its '
                         'cleanup (record-only audits, pool hand-back) and start the next one at once')
    ap.add_argument('--record-worker', choices=('PLANNING_POOL', 'DEDICATED_PROCESS'), help='round 2 2.4: record_only_audits.worker override')
    ap.add_argument('--pool-handback', action='store_true', help='round 2 2.4: preplan_pool_handback WAIT_FOR_RETURN')
    ap.add_argument('--warm-start', action='store_true',
                    help='round 2 3.5 (report only): carton k screens carton k-1\'s chosen release region point first')
    ap.add_argument('--direct-next', action='store_true',
                    help='2026-12-09 batch.next_carton_start RELEASE_POSE_DIRECT (also on when the configuration sets it): carton k > 1 '
                         'starts at carton k-1\'s planned release pose, its return keeps the batch head\'s J1')
    ap.add_argument('--repeat-last', type=int, default=0,
                    help='round 2 2.4 pseudo batch: after the queue, plan the last carton again N times on the same predicted scene '
                         '(scheduling measurement only: pool and record-audit waits; not a batch of distinct cartons)')
    ap.add_argument('--record-in-plan-process', action='store_true',
                    help='2026-12-18 plan overhead step 0 item 4 (measurement only): with record_only_audits.runner PLAN_PROCESS the '
                         'offline planner is not the planning process, so every record-only audit ends PLAN_PROCESS_NOT_AVAILABLE '
                         'at once; this runs them here on the dedicated record worker, as the field planning process does')
    ap.add_argument('--gil-probe', action='store_true',
                    help='2026-12-18 plan overhead step 0 item 4 (measurement only): a thread sleeps 1 ms in a loop and records how late '
                         'it wakes (interpreter / GIL contention), and the process CPU time per carton is recorded')
    ap.add_argument('--stores', help='2026-12-16: folder whose cross-cycle-inheritance.json / release-side-cache.json the planner starts '
                                     'from and which is updated afterwards (several frames replayed as one job)')
    a = ap.parse_args()
    record = Path(a.record).resolve(); out = Path(a.output).resolve(); out.mkdir(parents=True, exist_ok=False)
    config = load(Path(a.config)); config['record_root'] = str(out / 'workers')
    stores = None if a.stores is None else Path(a.stores).resolve()
    if stores is not None:
        stores.mkdir(parents=True, exist_ok=True)
        copy_stores(stores, out)          # beside the carton folders, as the record root is beside the task folders
    if a.fast:
        config['fast_planning'] = dict(mode='FAST_THEN_FULL', per_target_budget_s=2.0, basis='decision N 2026-12-03 (offline 0f)')
    if a.job_cache:
        config['job_cache'] = dict(mode='PURE_FUNCTION_BYTE_IDENTICAL', basis='decision P 2026-12-03 (offline 0f)')
    if a.detach_end_precheck:
        config['detach_end_precheck'] = dict(mode='BEFORE_RELEASE_REGION', basis='task 2026-12-03 step 5f (offline 0f)')
    if a.warm_start:
        config['release_region_warm_start'] = dict(mode='PREVIOUS_POINT_FIRST')
    if a.pool_handback:
        config['preplan_pool_handback'] = dict(mode='WAIT_FOR_RETURN', timeout_s=30)
    if a.record_worker:
        config['record_only_audits'] = dict(config.get('record_only_audits') or dict(mode='AFTER_PLAN_READY_ASYNC', basis='offline 2.4'),
                                            worker=dict(mode=a.record_worker, basis='offline round 2 2.4 measurement'))
    obs = json.loads((record / 'observation.json').read_text())
    q = list(obs['q_start'])
    if a.start_arm_deg is not None:
        q = [float(q[0]), *np.deg2rad(a.start_arm_deg).tolist()]
    geometry = json.loads((record / 'geometry.json').read_text())
    boxes, rejected = geometry['boxes'], geometry.get('rejected', [])
    scene = json.loads((record / 'site-scene.json').read_text())
    camera = np.asarray(obs['T_world_camera'], float)[:3, 3]
    # continuous_job.batch.hidden_behind_taken of the configuration (user decision 2026-12-06; absent = OBSTACLE)
    hidden_behind = B.hidden_behind_settings(((config.get('continuous_job') or {}).get('batch') or {}).get('hidden_behind_taken'))
    # continuous_job.batch.taken_carton_pieces (user decision 2026-12-10 "删掉已取箱的残块"; absent = KEPT)
    taken_pieces = B.taken_pieces_settings(((config.get('continuous_job') or {}).get('batch') or {}).get('taken_carton_pieces'))
    order_settings = dict(mode='TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT', layer_tolerance_m=0.05, basis='B7 (offline 0f)',
                          facing_base_xy=list(a.facing), facing_basis='offline 0f: stack at base -X')
    # The configuration's own job order when it has one (e.g. middle_tie RIGHT of the field variants, 2026-12-07); the
    # batch queue reads it from the job settings (middle tie), so a settings stand-in replaces the job object.
    try:
        configured = (J.settings(config) or {}).get('target_order')
    except Exception:
        configured = None
    if isinstance(configured, dict) and configured.get('mode') == 'TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT':
        order_settings = dict(configured)
    direct = a.direct_next or (((config.get('continuous_job') or {}).get('batch') or {}).get('next_carton_start') or {}).get('mode') == 'RELEASE_POSE_DIRECT'
    order = J.target_order(boxes, rejected, order_settings, camera)
    queue, membership = J.ContinuousJob._batch_queue(SimpleNamespace(settings=dict(target_order=order_settings)), order, boxes, rejected, camera)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    planner.build()
    if a.record_in_plan_process:
        planner.in_plan_process = True   # as plan_process.serve sets it in the field planning process
    probe = GilProbe() if a.gil_probe else None
    if config.get('resident_workers'):
        planner.resident_pool().wait_ready(240.)
    cache = planner.job_cache_begin('offline-0f-' + record.name[:8]) if a.job_cache else None
    rows = []; taken = []; prev = None; stop = None; remaining = list(queue); repeats = 0; last = None
    timing_events = []  # ECO65_TIMING=1 only: every span of this run, also written per carton (plan overhead step 0)
    report = dict(schema='eco65_batch_feasibility_0f_v1', record=str(record), observation_id=scene['observation_id'], q_start=q, hidden_behind_taken=hidden_behind['mode'],
                  taken_carton_pieces='KEPT' if taken_pieces is None else taken_pieces['mode'],
                  next_carton_start='RELEASE_POSE_DIRECT' if direct else 'OBSERVATION_START',
                  order=order, queue=queue, membership=membership, fast=a.fast, scope='OFFLINE_PLANNING_ONLY_NOT_EXECUTABLE')
    try:
        while (remaining and len(taken) < a.max_cartons) or (last is not None and repeats < a.repeat_last):
            pseudo = not (remaining and len(taken) < a.max_cartons)
            if pseudo:
                # Pseudo batch (2.4 scheduling measurement): the last carton again, same predicted scene and start.
                repeats += 1; taken, prev, remaining = last['taken'], last['prev'], last['remaining']
            k = len(rows) + 1
            folder = out / f'carton-{k}'; folder.mkdir()
            return_j1 = None
            if prev is None:
                world_scene, world_boxes, prediction = scene, boxes, None
                start = q
            else:
                world_scene, world_boxes, prediction = B.predicted_scene(scene, boxes, [b['id'] for b in taken], camera,
                                                                         hidden_behind=hidden_behind, taken_pieces=taken_pieces)
                start = prev['plan'].get('q_return') or prev['plan']['q_start']
                if direct:
                    start = prev['plan']['q_release']; return_j1 = float(prev['plan']['q_return'][0])
                planner.next_drop_obstacle = released_drop_object(prev['plan'], prev['task'])
                if a.warm_start:
                    chosen = (((prev['plan'].get('release_pose') or {}).get('evidence') or {}).get('release_region') or {}).get('chosen') or {}
                    planner.region_warm_start_point = chosen.get('point')
            started = time.monotonic(); error = None; plan = None
            cpu0 = time.process_time(); probe_mark = None if probe is None else probe.mark()
            try:
                if prev is None:
                    plan = planner.plan_cycle(observation(start, model, world_scene, obs), world_boxes, folder, lambda _: None, list(remaining),
                                              lambda: False, scene=world_scene)
                else:
                    pre = planner.plan_cycle_isolated(observation(start, model, world_scene, obs, return_j1), world_boxes, folder, lambda _: None,
                                                      list(remaining), lambda: False, scene=world_scene, fast_only=a.fast)
                    if not a.overlap:
                        pre.wait_cleanup(120)
                    plan = pre.promote()
            except Exception as e:
                error = f'{type(e).__name__}: {e}'[:600]
            finally:
                planner.next_drop_obstacle = None
            elapsed = time.monotonic() - started
            if timing.ENABLED:
                # Measurement only (2026-12-18 plan overhead step 0): this carton's spans with the planning start on the
                # same monotonic clock; spans still running (record-only audits, cleanup) land in the next carton's file.
                events, overhead = timing.recorder.take(None); timing_events.extend(events)
                (folder / 'timing-events.json').write_text(json.dumps(dict(
                    schema='eco65_batch_feasibility_timing_events_v1', carton=k, planning_started_monotonic_s=started,
                    planning_s=elapsed, measurement_overhead_s=overhead, events=events), default=str))
            row = dict(carton=k, start=list(map(float, start)), remaining=list(remaining), planning_s=elapsed,
                       outcome='PLAN_READY' if plan else 'NO_PLAN', error=error, predicted_scene=prediction,
                       **({} if not pseudo else dict(pseudo_repeat=repeats)))
            if probe is not None:
                # Measurement only: this process's CPU seconds over the carton's planning window (all its threads,
                # record-only audit threads included; the native workers are other processes) and the probe's lateness.
                row.update(process_cpu_s=time.process_time() - cpu0, gil_probe=probe.summary(probe_mark))
            if plan and not pseudo:
                last = dict(taken=list(taken), prev=prev, remaining=list(remaining))
            if plan and pseudo:
                rows.append(row); taken = last['taken'] + [plan['target']]
                print(json.dumps({x: row[x] for x in ('carton', 'outcome', 'planning_s')} | dict(pseudo_repeat=repeats)), flush=True)
                remaining = []
                continue
            if plan:
                row.update(motion_summary(plan, model))
                target = plan['target']; row.update(target=target['id'], detection_index=target['detection_index'],
                                                      fast_planning=plan.get('fast_planning'),
                                                      skipped_before=[i for i in remaining[:remaining.index(target['detection_index'])]])
                taken.append(target); prev = dict(plan=plan, task=folder.name)
                remaining = remaining[remaining.index(target['detection_index']) + 1:]
            rows.append(row)
            print(json.dumps({x: row[x] for x in ('carton', 'outcome', 'planning_s', 'remaining')} | dict(target=row.get('target'))), flush=True)
            if not plan:
                stop = 'NO_PLAN_FOR_REMAINING_QUEUE'; break
        if stop is None:
            stop = 'QUEUE_DONE' if not remaining else 'MAX_CARTONS'
        if membership.get('stopped_at_unresolved') is not None:
            stop += '_THEN_UNRESOLVED_CARTON_FOR_ANOTHER_VIEW'
    finally:
        if a.record_in_plan_process:
            # Measurement only: let every record-only audit thread finish so its record (and wall time) is written.
            import threading
            waited = time.monotonic()
            for thread in [t for t in threading.enumerate() if t.name.startswith('record-only-audits')]:
                thread.join(600)
            report['record_audits_wait_after_last_carton_s'] = time.monotonic() - waited
        if cache is not None:
            report['job_cache'] = dict(cache, **planner.job_cache_end('OFFLINE_FRAME_DONE'))
        planner.authority.invalidate(); planner.close()
        if stores is not None:
            copy_stores(out, stores)
    report.update(cartons=rows, batch_size=len([r for r in rows if r['outcome'] == 'PLAN_READY' and 'pseudo_repeat' not in r]),
                  stop=stop, detach_end_precheck=a.detach_end_precheck, overlap=a.overlap, record_worker=a.record_worker,
                  pseudo_repeats=repeats)
    if timing.ENABLED:
        # Round 2 2.4: the waits and pool starts of this run (spans of this process).
        events, _ = timing.recorder.take(None); events = timing_events + events
        (out / 'timing-events-after-last-carton.json').write_text(json.dumps(dict(
            schema='eco65_batch_feasibility_timing_events_v1', events=events[len(timing_events):]), default=str))
        names = ('native.resident_wait_ready', 'plan_cycle.wait_previous_record_audits', 'native.resident_pool_created',
                 'native.record_worker_pool_created', 'native.record_worker_wait_ready', 'plan_cycle.record_after_plan_ready',
                 'native.resident_handback_wait')
        report['scheduling_spans'] = {n: dict(count=sum(1 for e in events if e.get('name') == n),
                                              total_s=sum(e.get('duration_s', e.get('duration', 0.)) for e in events if e.get('name') == n),
                                              each_s=[round(e.get('duration_s', e.get('duration', 0.)), 3) for e in events if e.get('name') == n])
                                      for n in names}
    (out / 'batch-feasibility.json').write_text(json.dumps(report, indent=1, ensure_ascii=False, default=str))
    print(json.dumps(dict(batch_size=len(taken), stop=stop, planning_s=[round(r['planning_s'], 2) for r in rows])))


if __name__ == '__main__':
    main()
