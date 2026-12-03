"""Offline estimate (geometry and timing only): the one-segment detach + transfer
built from a field record's own planned detach LIN (Pilz waypoints in the chosen
candidate's detach-native.json) and its planned release pose q_release.

Pure Python: no native worker, no turn screen, no sent-path audit, nothing sent.
Usage: PYTHONPATH=src python merge_field_timing.py <config.json> <record dir>...
"""
import json, sys, time
from pathlib import Path
import numpy as np
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton import loaded_merge as lm, posture
from unloading_sim.workbench.controlled.trajectory import prepare, Limits
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.ui import URDF, URDF_SHA

config = load(Path(sys.argv[1]))
inst = Installation.load(config['execution']['installation'])
model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
pol = posture.bind(config, model)
W = np.asarray(model.world_from_base, float); tool = np.asarray(model.tool.matrix, float)
tcp_many = lambda Q: W[None]@posture._batch_transforms(pol, np.asarray(Q, float))['link_6']@tool[None]
rows = []
for rec in sys.argv[2:]:
    root = Path(rec)
    plan = plan_record.load(root/'complete-plan.json')
    segs = {s['stage']: s['package'] for s in plan['segments']}
    det, tr = segs['detach'], segs['transfer']
    cand = [d for d in root.iterdir() if d.is_dir() and (d/'detach-native.json').is_file()][0]
    lin = [p['q'] for p in json.loads((cand/'detach-native.json').read_text())['result']['points']]
    qR = np.asarray(plan['q_release'], float)
    lim = Limits(**det['prepared']['limits']); _, _, vmax, amax = lim.arrays()
    cart = det['evidence']['planner']['lin_time_parametrization']['cartesian_limits']
    reach = det['prepared']['collision_sampling']['reach_bound_m']
    out = dict(record=root.name[:8], field_detach_s=det['prepared']['send_duration_s'], field_transfer_s=tr['prepared']['send_duration_s'],
               field_send_scale=[det['prepared']['time_scale'], tr['prepared']['time_scale']])
    for back in lm.BLEND_BACK_M:
        t0 = time.monotonic()
        path = lm.blended_path(lin, model.tcp, qR, back, max(plan['target']['size_m']))
        pts, info = lm.retime(path, model.tcp, vmax, amax, cart, .95, tcp_many=tcp_many)
        t1 = time.monotonic()
        sent = prepare(pts, lim, 1., .005, reach, probe_grid='GEOMETRIC')     # raises if x1.0 is not enough
        out[f'turn_{int(back*1000)}mm'] = dict(pull_cm=round(path['pull_m']*100, 1), straight_cm=round(path['straight_m']*100, 1),
            turn_deg=round(path['turn_angle_deg']), corner_offset_deg=round(path['corner_offset_deg'], 2),
            send_scale=sent['time_scale'], send_s=round(sent['send_duration_s'], 2), turn_at_s=round(info['split_time_s'], 1),
            speed_at_turn_rad_s=round(info['speed_at_turn_rad_s'], 3), acceleration_fraction=round(info['acceleration_fraction'], 3),
            timing_compute_s=round(t1-t0, 2))
    jpts, jinfo = lm.joined_at_rest(lin, model.tcp, qR, vmax, amax, cart, .95, tcp_many=tcp_many)
    out['joined_at_rest_s'] = round(prepare(jpts, lim, 1., .005, reach, probe_grid='GEOMETRIC')['send_duration_s'], 2)
    print(json.dumps(out, ensure_ascii=False), flush=True)
