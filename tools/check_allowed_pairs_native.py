#!/usr/bin/env python3
"""Native check of allowed_pairs_native_v1 (user decision 2026-12-17 "按此方案做": the pair list is derived once,
by the worker, from single_carton_contact). Synthetic fixture; no hardware.

For an approach, a contact, a loaded detach (with the neighbour and support permissions) and a loaded transfer:
the same request is sent with the Python list (the unchanged exact comparison: it passes only when the worker's
own derivation equals that list) and without it (allowed_pairs_source NATIVE_FROM_SPEC); both must give the same
reply and the worker must report as many derived pairs as the list has. A request with both a list and the
source, a wrong source value, or neither, is refused. One sc_validate_group with derived sub-requests too.

    M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev24 .venv-workbench/bin/python tools/check_allowed_pairs_native.py --output DIR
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

SOURCE = 'NATIVE_FROM_SPEC'
REPLY_KEYS = ('status', 'error', 'native_valid', 'valid', 'failure', 'min_clearance_m', 'first_failure')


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
    world = [x for x in planner.world if x.get('category') != 'carton']
    world += [dict(id=box['id'], pose=box['pose'], size=box['size_m'], category='carton'),
              dict(id='neighbour-carton', pose=beside.tolist(), size=[.15, .1, .1], category='carton'),
              dict(id='neighbour-shadow', pose=behind.tolist(), size=[.15, .1, .1], category='neighbor_shadow')]
    worker = ['env', 'ROS_LOG_DIR='+str(folder), str(ROOT/'ros2/m710_moveit_backend/worker.sh')]
    planner.client = ResidentMoveItClient(worker, log_path=folder/'worker.log')
    ready = planner.client.request(planner.init)
    planner.worker_ready(ready)
    planner.client.close()
    attach = np.linalg.inv(model.frames(q)['link_6']) @ pose
    listed = {stage: planner.context(q, world, box, candidate, stage, a, [])
              for stage, a in (('approach', None), ('contact', None), ('detach', attach), ('transfer', attach))}
    assert listed['detach']['payload_neighbour_record_only']['object_ids'] == ['neighbour-carton', 'neighbour-shadow']
    probe = dict(op='validate', probe_path=[list(q)])

    def derived(context):
        out = {k: v for k, v in context.items() if k != 'allowed_pairs'}
        out['allowed_pairs_source'] = SOURCE
        return out

    def ask(name, request):
        # A refused request ends the worker's session; each case gets its own worker.
        for key in ('payload_neighbour_record_only', 'payload_support_record_only'):
            request.pop(key, None)
        client = ResidentMoveItClient(worker, log_path=folder/'worker.log')
        try:
            client.request(planner.init)
            reply = client.request(request)
            out = dict(case=name, replied=True, **{k: reply.get(k) for k in REPLY_KEYS if k in reply},
                       allowed_pairs_native=reply.get('allowed_pairs_native'),
                       replies=[{k: r.get(k) for k in REPLY_KEYS if k in r} for r in reply.get('replies') or []] or None)
        except Exception as error:        # the worker's refusal comes back as an error reply / exception
            out = dict(case=name, replied=False, error=f'{type(error).__name__}: {error}'[:300])
        finally:
            try:
                client.close()
            except Exception:
                pass
        print(json.dumps(out, ensure_ascii=False))
        return out

    def same(a, b):
        keys = set(REPLY_KEYS) | {'replied'}
        return {k: a.get(k) for k in keys} == {k: b.get(k) for k in keys}

    results, checks = [], []
    for stage, context in listed.items():
        a = ask(f'{stage}: Python list (exact comparison)', dict(context, **probe))
        b = ask(f'{stage}: derived by the worker', dict(derived(context), **probe))
        results += [a, b]
        checks.append(dict(stage=stage, pairs=len(context['allowed_pairs']),
                           listed_passed=a['replied'] and a.get('error') is None,
                           same_reply=same(a, b),
                           derived_count=(b.get('allowed_pairs_native') or {}).get('count'),
                           ok=a['replied'] and a.get('error') is None and same(a, b) and
                              (b.get('allowed_pairs_native') or {}).get('count') == len(context['allowed_pairs'])))
    both = dict(listed['detach'], allowed_pairs_source=SOURCE, **probe)
    wrong = dict(derived(listed['detach']), allowed_pairs_source='PYTHON', **probe)
    neither = dict({k: v for k, v in listed['detach'].items() if k != 'allowed_pairs'}, **probe)
    for name, request, marker in (('list and source', both, 'ALLOWED_PAIRS_WITH_NATIVE_SOURCE'),
                                  ('wrong source value', wrong, 'ALLOWED_PAIRS_SOURCE_INVALID'),
                                  ('neither list nor source', neither, 'allowed_pairs')):
        r = ask(name, request); results.append(r)
        checks.append(dict(stage='refusal', case=name, ok=not (r['replied'] and r.get('error') is None) and
                           marker.lower() in (str(r.get('error')) + str(r.get('status'))).lower()))
    subs = [dict(derived(listed[s]), op='validate') for s in ('approach', 'transfer')]
    for s in subs:
        s.pop('payload_neighbour_record_only', None)
    group_listed = ask('sc_validate_group, Python lists',
                       dict(op='sc_validate_group', identity=subs[0]['identity'],
                            requests=[dict(listed[s], op='validate', probe_path=[list(q)]) for s in ('approach', 'transfer')]))
    group = ask('sc_validate_group, derived sub-requests',
                dict(op='sc_validate_group', identity=subs[0]['identity'], requests=[dict(s, probe_path=[list(q)]) for s in subs]))
    results += [group_listed, group]
    checks.append(dict(stage='sc_validate_group', ok=group['replied'] and group.get('error') is None and
                       group.get('replies') == group_listed.get('replies')))
    report = dict(scope='OFFLINE_NATIVE_POLICY_CHECK_SYNTHETIC', hardware_execution='NOT_RUN',
                  capability=bool((ready.get('capabilities') or {}).get('allowed_pairs_native_v1')),
                  checks=checks, results=results,
                  status='PASS' if all(c['ok'] for c in checks) and (ready.get('capabilities') or {}).get('allowed_pairs_native_v1') else 'FAIL')
    (folder/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=1))
    print(json.dumps(dict(status=report['status'], capability=report['capability'], checks=checks), ensure_ascii=False))
    return 0 if report['status'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
