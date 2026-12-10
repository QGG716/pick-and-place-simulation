#!/usr/bin/env python3
"""Native check of payload_neighbour_record_only_v1 (user decision 2026-12-10 "脱垛段允许被抓箱与其临箱接触"): the worker
accepts the neighbour permission in a loaded detach request, and refuses it in another stage, for an observed return,
for the target itself and for an object already named as a support. Synthetic fixture; no hardware.

    M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 .venv/bin/python tools/check_payload_neighbour_native.py --output DIR
"""
import argparse
from copy import deepcopy
import json
from pathlib import Path

import numpy as np

from unloading_sim.moveit2_backend import ResidentMoveItClient
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.coordinates import CoordinateModel, Installation
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.geometry import contact_candidates, corners
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from unloading_sim.workbench.ui import ROOT, URDF, URDF_SHA, load_mapping

KEY = 'payload_neighbour_record_only'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'configs/workbench/single_carton.example.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    folder = args.output.resolve(); folder.mkdir(parents=True, exist_ok=False)
    config = load(args.config)
    config['payload_neighbour_contact'] = dict(mode='PAYLOAD_NEIGHBOUR_CONTACT_DETACH_RECORD_ONLY', reach_m=.02, basis='SYNTHETIC_CHECK')
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    planner.build()
    q = np.deg2rad([86.447, 16.414, -69.186, -30.712, 86.945, 77.313])
    pose = np.eye(4); pose[:3, 3] = [.8, .8, .8]
    box = dict(id='offline-target', pose=pose.tolist(), size_m=[.15, .1, .1], corners_m=corners(pose, [.15, .1, .1]).tolist(),
               faces=[dict(observed=True, center_m=[.8, .8, .85], normal=[0, 0, 1], u=[1, 0, 0], v=[0, 1, 0], size_m=[.15, .1])])
    candidate = contact_candidates(box, planner.source['tool'], config['topology'])[0]
    beside = pose.copy(); beside[:3, 3] += [.155, 0, 0]
    behind = pose.copy(); behind[:3, 3] += [0, -.11, 0]
    above = pose.copy(); above[:3, 3] += [0, 0, .06]
    world = [x for x in planner.world if x.get('category') != 'carton']
    world += [dict(id=box['id'], pose=box['pose'], size=box['size_m'], category='carton'),
              dict(id='neighbour-carton', pose=beside.tolist(), size=[.15, .1, .1], category='carton'),
              dict(id='neighbour-shadow', pose=behind.tolist(), size=[.15, .1, .1], category='neighbor_shadow'),
              dict(id='observed-return', pose=above.tolist(), size=[.01, .01, .01], category='observed')]
    planner.client = ResidentMoveItClient(['env', 'ROS_LOG_DIR='+str(folder), str(ROOT/'ros2/m710_moveit_backend/worker.sh')],
                                          log_path=folder/'worker.log')
    ready = planner.client.request(planner.init)
    planner.worker_ready(ready)
    attach = np.linalg.inv(model.frames(q)['link_6']) @ pose
    detach = planner.context(q, world, box, candidate, 'detach', attach, [])
    assert detach[KEY]['object_ids'] == ['neighbour-carton', 'neighbour-shadow'], detach[KEY]
    probe = dict(op='validate', probe_path=[list(q)])

    def ask(name, context):
        # A refused request ends the worker's session; each case gets its own worker.
        request = dict(context, **probe)
        request.pop(KEY, None)
        client = ResidentMoveItClient(['env', 'ROS_LOG_DIR='+str(folder), str(ROOT/'ros2/m710_moveit_backend/worker.sh')],
                                      log_path=folder/'worker.log')
        try:
            client.request(planner.init)
            reply = client.request(request)
            out = dict(case=name, replied=True, status=reply.get('status'), error=reply.get('error'),
                       native_valid=reply.get('native_valid'))
        except Exception as error:        # the worker's refusal comes back as an error reply / exception
            out = dict(case=name, replied=False, error=f'{type(error).__name__}: {error}'[:300])
        finally:
            try:
                client.close()
            except Exception:
                pass
        print(json.dumps(out, ensure_ascii=False))
        return out

    results = [ask('detach with the neighbour permission', detach)]
    wrong_stage = deepcopy(detach); wrong_stage['stage'] = 'transfer'; wrong_stage['clearance_policy']['stage'] = 'transfer'
    results.append(ask('the same permission in the transfer stage', wrong_stage))
    observed = deepcopy(detach)
    observed['single_carton_contact'][KEY]['object_ids'] = ['observed-return']
    observed['allowed_pairs'] = [p for p in observed['allowed_pairs'] if p[1] not in ('neighbour-carton', 'neighbour-shadow')] + [[box['id'], 'observed-return']]
    results.append(ask('an observed return named as a neighbour', observed))
    target = deepcopy(detach)
    target['single_carton_contact'][KEY]['object_ids'] = [box['id']]
    target['allowed_pairs'] = [p for p in target['allowed_pairs'] if p[1] not in ('neighbour-carton', 'neighbour-shadow')] + [[box['id'], box['id']]]
    results.append(ask('the target named as its own neighbour', target))
    extra = deepcopy(detach); extra['allowed_pairs'] = extra['allowed_pairs'] + [[box['id'], 'observed-return']]
    results.append(ask('an extra pair beside the named neighbours', extra))
    text = lambda r: (r.get('error') or '') + ' ' + str(r.get('status'))
    expected = [lambda r: 'SINGLE_CARTON' not in text(r) and r['replied'] and r.get('error') is None,
                lambda r: 'SINGLE_CARTON_PAYLOAD_NEIGHBOUR_STAGE_INVALID' in text(r),
                lambda r: 'SINGLE_CARTON_PAYLOAD_NEIGHBOUR_OBJECT_INVALID' in text(r),
                lambda r: 'SINGLE_CARTON_PAYLOAD_NEIGHBOUR_OBJECT_INVALID' in text(r),
                lambda r: 'SINGLE_CARTON_EXTRA_COLLISION_PERMISSION' in text(r)]
    for r, ok in zip(results, expected):
        r['as_expected'] = bool(ok(r))
    report = dict(scope='OFFLINE_NATIVE_POLICY_CHECK_SYNTHETIC', hardware_execution='NOT_RUN',
                  capability=bool((ready.get('capabilities') or {}).get('payload_neighbour_record_only_v1')),
                  results=results, status='PASS' if all(r['as_expected'] for r in results) else 'FAIL')
    (folder/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=1))
    print(json.dumps(dict(status=report['status'], capability=report['capability']), ensure_ascii=False))
    planner.client.close() if hasattr(planner.client, 'close') else None
    return 0 if report['status'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
