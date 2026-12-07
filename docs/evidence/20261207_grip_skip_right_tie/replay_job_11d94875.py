"""Replay the target order of field job 11d94875 (2026-12-07) with and without the two switches.

Reads the job record and each round's geometry.json (boxes, rejected) read-only, and runs the
unchanged ``target_order`` with the job's own settings, then with
``target_order.middle_tie`` and ``grip_failed_target`` of the dated variant
``single_carton.field_obsR_20261207_default_size_skip_right.json``. The layer line is the
job's own (``layer_lines``), as the job reused it from round 1. No planning is run.

Usage: PYTHONPATH=src python docs/evidence/20261207_grip_skip_right_tie/replay_job_11d94875.py RECORD_ROOT VARIANT OUT.json
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

from unloading_sim.workbench.continuous import job as J


def main(root, variant, out):
    root = Path(root)
    record = json.loads((root / 'jobs' / '11d94875c9534a60a2a35212bb6b52a2' / 'job.json').read_text())
    new = J.settings(json.loads(Path(variant).read_text()))
    old = dict(new, target_order={k: v for k, v in new['target_order'].items() if k != 'middle_tie'})
    old.pop('grip_failed_target')
    rows, failed = [], []
    for r in record['rounds']:
        task = r['task_id']
        geometry = json.loads((root / task / 'geometry.json').read_text())
        observation = json.loads((root / task / 'observation.json').read_text())
        camera = None
        for key in ('world_camera', 'T_world_camera'):
            if key in observation:
                camera = np.asarray(observation[key], float)[:3, 3]
        row = dict(round=r['round'], task_id=task, recorded_order=r['target_order']['order'],
                   recorded_offsets=r['target_order']['layers'][0].get('lateral_offset_m'))
        for name, s in (('old', old), ('new', new)):
            state = [dict(line) for line in record['layer_lines']]
            order = J.target_order(geometry['boxes'], geometry['rejected'], s['target_order'], camera, layers_state=state)
            if name == 'new':
                order, skipped = J.skip_grip_failed(order, geometry['boxes'], failed, s['grip_failed_target']['match_tolerance_m'])
                row['new_skipped'] = skipped
            row[name + '_order'] = order['order']
            row[name + '_middle_rule'] = order['layers'][0].get('middle_rule') if order['layers'] else None
        row['ids'] = {b['detection_index']: b['id'] for b in geometry['boxes']}
        row['centres_m'] = {b['detection_index']: [round(float(x), 4) for x in J.box_centre_m(b)] for b in geometry['boxes']}
        if r.get('grip_failed') and r.get('target'):
            box = next(b for b in geometry['boxes'] if b['id'] == r['target'])
            failed.append(dict(round=r['round'], task_id=task, target_id=r['target'], centre_m=J.box_centre_m(box).tolist()))
        rows.append(row)
    Path(out).write_text(json.dumps(dict(job='11d94875c9534a60a2a35212bb6b52a2', variant=str(variant), rounds=rows), ensure_ascii=False,
                                    indent=1, default=lambda v: v.tolist() if hasattr(v, 'tolist') else str(v)))
    for row in rows:
        print(row['round'], 'recorded', row['recorded_order'], 'old', row['old_order'], 'new', row['new_order'],
              'skipped', [(s['detection_index'], s['distance_m']) for s in row['new_skipped']], row['new_middle_rule'])


if __name__ == '__main__':
    main(*sys.argv[1:4])
