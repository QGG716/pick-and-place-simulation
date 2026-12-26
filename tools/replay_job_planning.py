"""Replay the planning of one finished continuous job, carton by carton, in the field's order.

One process plans the batch heads and one resident planning process plans the later cartons of a batch, as in the
workbench: the same planner, worker pools, layout cache, job cache and record-only audits, kept from the first carton to
the last. Every carton starts from the plan made here for the carton before it. The inputs are the job's saved frames,
masks, boxes and scenes; recognition is not repeated. Offline measurement: no device is imported, the permits stay in
this process and are invalidated at the end, plan files are renamed to NOT-EXECUTABLE. Physical acceptance NOT_RUN.

Times: a head from the start of its field preparation to PLAN_READY, a later carton from the dispatch to the reply of
the planning process.
"""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import time
from types import SimpleNamespace as NS
import numpy as np

from unloading_sim.workbench import timing
from unloading_sim.workbench.contracts import DeviceTime, RGBDFrame, Stamp
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.coordinates import CoordinateModel, Installation
from unloading_sim.workbench.single_carton import batch, field_layered as field, site_layout
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.cycle import Cycle
from unloading_sim.workbench.single_carton.perception import Observation
from unloading_sim.workbench.single_carton.plan_process import PlanProcess, policy
from unloading_sim.workbench.single_carton.planner import SinglePlanner, record_audit_runner
from unloading_sim.workbench.single_carton.runtime import TaskManager, released_drop_object
from unloading_sim.workbench.single_carton.ui_gc import GcRecorder, policy as gc_policy
from unloading_sim.workbench.ui import ROOT, URDF, URDF_SHA, load_mapping


def rounds(job):
    """[((head record, its target), target order, [((record, target), queue)])] of the cartons this job planned and finished."""
    out, queue = [], None
    done = set()
    events = [json.loads(line) for line in (job/'events.jsonl').read_text().splitlines() if line.strip()]
    for e in events:
        if e['kind'] == 'round_cycle_terminal': done.add(e['task_id'])
    for e in events:
        if e['kind'] == 'round_observed' and e.get('target_order'): order = e['target_order']['order']
        elif e['kind'] == 'batch_preplan_started': queue = e['queue']
        elif e['kind'] == 'round_plan_ready' and e['task_id'] in done:
            if e['batch_position'] == 1: out.append(((e['task_id'], e['target']), order, []))
            else: out[-1][2].append(((e['task_id'], e['target']), queue))
    return out


def frame_inputs(record):
    read = lambda name: json.loads((record/(name+'.json')).read_text())
    data = read('observation')
    with np.load(record/'observation.npz') as image, np.load(record/'segmentation.npz') as masks:
        frame = RGBDFrame(data['observation_id'], data['serial'], data['stream'], data['rgb_number'], data['depth_number'],
            DeviceTime(), DeviceTime(), replace(Stamp.receive(), received_monotonic_ns=data['stamp']['received_monotonic_ns']),
            data['intrinsics'], data['depth_scale_m'], image['rgb'], image['depth'])
        result = NS(observation_id=frame.observation_id, masks={int(k[5:]): masks[k] for k in masks.files})
    observation = Observation(frame, tuple(data['q_start']), tuple(data['q_capture']), dict(source='LIVE'), (), data['generation'],
        data['T_world_camera'], data['T_world_tcp_start'], lift_state=data['lift_state'], lift_evidence=data['lift_evidence'])
    return observation, result, read('geometry')['boxes'], read('site-scene')


def plan_head(planner, observation, result, boxes, scene, order, folder):
    folder.mkdir(parents=True)
    ready = {}
    def finish(plan, guard):
        guard('CYCLE_READY'); field.check_plan(planner, plan)
        Cycle(None, NS(holding=False), {}, lambda **event: None, None, None).ready(
            folder.name, plan, digest_memo=getattr(planner, 'digest_memo', lambda: None)())
        ready['at'] = timing.now()
    started = timing.now()
    boxes, scene, targets = field.prepare(planner.site, planner.release_policy, observation, boxes, result, scene, order, lambda: False)
    prepared = timing.now()
    plan = planner.plan_cycle(observation, boxes, folder, lambda _: None, targets, lambda: False, scene=scene, finalize=finish,
                              deadline=time.monotonic()+float(planner.site['planning_deadline_s']))
    return plan, ready['at']-started, dict(preparation_s=round(prepared-started, 3))


def summary(plan):
    return dict(target=plan['target']['id'], candidate=plan['candidate_index'],
                stages=[s['stage'] for s in plan['segments']],
                send_s=round(sum(s['package']['prepared']['send_duration_s'] for s in plan['segments']), 3))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('job', type=Path, help='jobs/<id> folder of the finished job')
    ap.add_argument('--config', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--batches', help='comma-separated batch numbers (default: all)')
    ap.add_argument('--limit-s', type=float, default=4.)
    ap.add_argument('--execution-gap-s', type=float, default=.7, help='pause between a plan and the dispatch of the next one')
    args = ap.parse_args()
    out = args.output.resolve(); out.mkdir(parents=True)
    records = args.job.resolve().parents[1]
    chosen = None if args.batches is None else {int(x) for x in args.batches.split(',')}
    config = load(args.config)
    config['record_root'] = config['execution']['record_root'] = str(out)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    process = PlanProcess(config, planner, policy(config))
    rows = []; lift = [None]
    try:
        planner.build()
        planner.resident_pool().wait_ready(240.)
        from unloading_sim.workbench.single_carton.multi_target import prewarm
        prewarm(planner)
        assert process.ready.wait(240) and not process.error, process.status()
        if record_audit_runner(config) == 'PLAN_PROCESS': planner.remote_record_audits = process.record_audits
        planner.job_cache_begin(args.job.name)
        manager = NS(planner=planner, plan_process=process, plan=None, config=config, model=model,
                     backend=NS(observation_generation=None), lift_height_changed=lambda _: None, lift=NS(settled_mm=None))
        setting = config['continuous_job']['batch']
        recorder = None if gc_policy(config) is None else GcRecorder(gc_policy(config))
        print('ready', flush=True)
        for number, (head_id, order, later) in enumerate(rounds(args.job), 1):
            if chosen is not None and number not in chosen: continue
            observation, result, boxes, scene = frame_inputs(records/head_id[0])
            manager.backend.observation_generation = observation.generation
            # As the observation does: its height reaches the planning process, its scene is built with the layout.
            if hasattr(process, 'warm'): process.warm(observation.lift_state)
            started = time.monotonic(); layout = site_layout.load_layout(config, ROOT, observation.lift_state)
            for path in layout['inputs']: planner.track(path)
            layout_s = time.monotonic()-started
            def add(plan, record, seconds, folder, **more):
                row = dict(batch=number, position=len(taken)+1, field_record=record[0][:8], folder=folder, seconds=round(seconds, 3), **more)
                row.update(summary(plan), same_target_as_field=plan['target']['id'] == record[1])
                rows.append(row); print(json.dumps(row, ensure_ascii=False), flush=True)
            taken = []
            plan, seconds, more = plan_head(planner, observation, result, boxes, scene, order, out/f'{number}-1')
            add(plan, head_id, seconds, f'{number}-1', scene_layout_s=round(layout_s, 3), **more)
            task = f'{number}-1'; manager.plan = plan
            head = dict(observation=observation, boxes=boxes, task_id=task, result=result, scene=scene)
            taken.append(plan['target']['id'])
            for record, queue in later:
                if recorder is not None: recorder.collect_freeze()   # as before every cycle in the field
                time.sleep(args.execution_gap_s)
                started = time.monotonic()
                predicted, remaining, _ = batch.predicted_scene(scene, boxes, taken, np.asarray(observation.world_camera)[:3, 3],
                    hidden_behind=setting.get('hidden_behind_taken'), taken_pieces=setting.get('taken_carton_pieces'))
                predicted_s = time.monotonic()-started
                planner.next_drop_obstacle = field.landing_obstacle(manager.plan, released_drop_object(manager.plan, task))
                started = time.monotonic()
                handle = TaskManager.preplan(manager, list(queue), q_start=field.successor_start(manager.plan), boxes=remaining,
                    scene=predicted, head=head, batch=dict(taken=list(taken), remaining=list(queue)),
                    deadline=started+float(setting['preplan_budget']['max_s']), return_j1_rad=manager.plan['q_return'][0])
                seconds = time.monotonic()-started
                field.check_handover(manager, head, handle, task)
                pre = handle['preplan']
                plan = pre.promote()
                handle['journal'].close()
                add(plan, record, seconds, handle['task_id'], predicted_scene_s=round(predicted_s, 3), planning_s=round(pre.status['planning_s'], 3))
                task = handle['task_id']; manager.plan = plan; taken.append(plan['target']['id'])
            planner.wait_record_audits(60.)   # a head's audits end long before the next view in the field
        # The field's processes stay open after a job; closing them here at once would drop the last record-only audits.
        audits = [out/r['folder']/'record-only-audits.json' for r in rows] if record_audit_runner(config) == 'PLAN_PROCESS' else []
        end = time.monotonic()+90
        while time.monotonic() < end and not all(f.is_file() for f in audits): time.sleep(.2)
        print('record audits', sum(f.is_file() for f in audits), 'of', len(audits), flush=True)
    finally:
        process.close(); planner.authority.invalidate(); planner.close()
        for path in out.glob('*/complete-plan.json'): path.replace(path.with_name('complete-plan-NOT-EXECUTABLE.json'))
        slow = [r for r in rows if r['seconds'] >= args.limit_s]
        (out/'job-planning.json').write_text(json.dumps(dict(job=args.job.name, config=str(args.config), limit_s=args.limit_s,
            cartons=rows, over_limit=len(slow), physical_acceptance='NOT_RUN'), indent=1, ensure_ascii=False))
    print(json.dumps(dict(cartons=len(rows), slowest_s=max(r['seconds'] for r in rows), over_limit=len(slow))))


if __name__ == '__main__':
    main()
