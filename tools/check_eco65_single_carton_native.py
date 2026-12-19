"""Offline native component check: never connects hardware or mints a permit.

Uses a fixed regression posture and a synthetic far-away box. This is NOT a
four-stage physical cycle or a substitute for a real frozen observation.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import time
import numpy as np
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA, ROOT
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.moveit2_backend import ResidentMoveItClient
from unloading_sim.workbench.single_carton.geometry import corners, contact_candidates
from unloading_sim.workbench import timing


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'configs/workbench/single_carton.example.json')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    folder = args.output or ROOT/'outputs/single_carton_development'/('native-'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S'))
    folder = folder.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    config = load(args.config)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    report = dict(scope='OFFLINE_NATIVE_COMPONENT_NOT_FULL_CYCLE', hardware_execution='NOT_RUN',
                  input_source='SYNTHETIC_REGRESSION_FIXTURE', status='RUNNING')
    try:
        planner.build()
        q = np.deg2rad([86.447, 16.414, -69.186, -30.712, 86.945, 77.313])
        pose = np.eye(4); pose[:3, 3] = [.8, .8, .8]
        box = dict(id='offline-target', pose=pose.tolist(), size_m=[.15, .1, .1],
                   corners_m=corners(pose, [.15, .1, .1]).tolist(),
                   faces=[dict(observed=True, center_m=[.8, .8, .85], normal=[0, 0, 1],
                               u=[1, 0, 0], v=[0, 1, 0], size_m=[.15, .1])])
        candidate = contact_candidates(box, planner.source['tool'], config['topology'])[0]
        world = [x for x in planner.world if x.get('category') != 'carton']
        # A CAD layout with fixed-mount permissions must supply the matching world objects.
        # No field observation exists in this synthetic component check. Use the reference height.
        if config.get('site_layout'):
            from unloading_sim.workbench.single_carton.site_layout import load_layout
            from unloading_sim.workbench.single_carton.lift_height import offline_state
            offline,state = offline_state(config, ROOT)
            layout = load_layout(offline, ROOT, state)
            if layout and layout['transform_source']=='CAD_DESIGN_USER_CONFIRMED':
                world.extend(layout['world'])
                report['synthetic_reference_layout'] = dict(parts=len(layout['world']), lift_state=state)
        world += [dict(id=box['id'], pose=box['pose'], size=box['size_m'], category='carton')]
        planner.client = ResidentMoveItClient(['env', 'ROS_LOG_DIR='+str(folder),
            str(ROOT/'ros2/m710_moveit_backend/worker.sh')], log_path=folder/'worker.log')
        # Capabilities of the worker decide the deferral flags exactly as in the
        # field (code defaults since 2026-11-25 include defer_pilz_solution_check).
        planner.worker_ready(planner.client.request(planner.init))
        context = planner.context(q, world, box, candidate, 'approach')
        goal = q.copy(); goal[1] += .003
        start = time.monotonic()
        segment = planner.checked_segment(context, goal, 'offline-small-PTP', 10., folder, print)
        report.update(status='PASS', native_plan=segment['evidence']['native_plan'],
                      sent_path=segment['evidence']['sent_path_collision'],
                      points=len(segment['prepared']['points']),
                      duration_s=segment['prepared']['send_duration_s'], elapsed_s=time.monotonic()-start,
                      binding=planner.binding())
    except Exception as error:
        report.update(status='FAILED', reason=str(error))
        raise
    finally:
        (folder/'result.json').write_text(json.dumps(report, indent=2))
        planner.close()
        if timing.ENABLED:
            # Measurement only (ECO65_TIMING=1), written after the check.
            events, overhead = timing.recorder.take()
            (folder/'timing-native-check.json').write_text(json.dumps(dict(
                schema='eco65_timing_v1', phase='native_component_check', clock='time.monotonic',
                measurement_overhead_s=overhead, events=events), default=str))
        print(json.dumps({k:v for k,v in report.items() if k!='binding'}, indent=2))


if __name__ == '__main__':
    main()
