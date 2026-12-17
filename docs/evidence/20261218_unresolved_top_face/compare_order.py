"""target_order on every saved field frame, without / with target_order.unresolved_top_face (offline, read only).

    PYTHONPATH=src python compare_order.py CONFIG.json FIELD_ROOT [OUT.json]

CONFIG: a field variant whose continuous_job.target_order is used for every frame (the switch is added for "on").
FIELD_ROOT: e.g. /home/jd/eco65-field; every <tree>/outputs/single_carton/<task>/geometry.json with its
observation.json (camera position) is ordered twice.
"""
import json
import sys
from pathlib import Path

import numpy as np

from unloading_sim.workbench.continuous import job as J

BASIS = 'offline comparison 2026-12-18'


def frames(root):
    for geometry in sorted(Path(root).glob('*/outputs/single_carton/*/geometry.json')):
        observation = geometry.with_name('observation.json')
        if observation.is_file():
            yield geometry, observation


def main(config, root, out=None):
    cfg = json.loads(Path(config).read_text())
    off = J.settings(cfg)['target_order']
    cfg['continuous_job']['target_order']['unresolved_top_face'] = dict(mode=J.UNRESOLVED_TOP_FACE_MODE, basis=BASIS)
    on = J.settings(cfg)['target_order']
    rows, changed = [], []
    for geometry, observation in frames(root):
        g = json.loads(geometry.read_text()); o = json.loads(observation.read_text())
        if not g.get('rejected'):
            continue
        camera = np.asarray(o['T_world_camera'], float).reshape(4, 4)[:3, 3]
        a = J.target_order(g['boxes'], g['rejected'], off, camera)
        b = J.target_order(g['boxes'], g['rejected'], on, camera)
        faces = b.get('unresolved_footprint', {}).get('faces', {})
        tops = [k for k, v in faces.items() if v['extruded_m'] == 0 and v['face_from_vertical_deg'] <= 45]
        middles = lambda r: [layer.get('lateral_middle_m') for layer in r['layers']]
        row = dict(frame=str(geometry.parent.relative_to(root)), unresolved=a['unresolved_counted'], top_faces_not_extruded=tops,
                   order_off=a['order'], order_on=b['order'], skipped_off=a['skipped'], skipped_on=b['skipped'],
                   middles_off=middles(a), middles_on=middles(b))
        row['changed'] = (a['order'] != b['order'] or a['skipped'] != b['skipped'] or middles(a) != middles(b))
        rows.append(row)
        if row['changed']:
            changed.append(row)
    summary = dict(frames_with_unresolved=len(rows), frames_with_a_top_face=sum(1 for r in rows if r['top_faces_not_extruded']),
                   changed=len(changed))
    print(json.dumps(summary))
    for r in changed:
        print(json.dumps({k: r[k] for k in ('frame', 'top_faces_not_extruded', 'order_off', 'order_on', 'skipped_off', 'skipped_on',
                                            'middles_off', 'middles_on')}, ensure_ascii=False))
    if out:
        Path(out).write_text(json.dumps(dict(config=str(config), summary=summary, rows=rows), indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main(*sys.argv[1:])
