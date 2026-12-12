#!/usr/bin/env python3
"""Analysis-only variants without the upper-arm gate (user 2026-12-12 "若不拉近箱堆，0和1箱正吸失败的原因是什么，是大臂门吗还是
其他原因"): the field variant of job 51dcb764 (speed_half) and the 233 carton-type variant (box233), each with
posture_preference.upper_arm_max_from_vertical_deg = 180 (no upper-arm angle can exceed it: the gate removes nothing);
the field variant also at 65 and 90 deg (keeps the 51-82 deg branches the 45 deg gate removed).
Everything else unchanged. Offline replays only; never a field variant."""
import json
from pathlib import Path

from unloading_sim.workbench.single_carton.config import load

W = Path('outputs/workbench')
for name, gate in (('single_carton.field_obsR_20261211_speed_half', 180), ('single_carton.field_obsR_20261211_box233', 180),
                   ('single_carton.field_obsR_20261211_speed_half', 65), ('single_carton.field_obsR_20261211_speed_half', 90)):
    src = W / f'{name}.json'
    v = json.loads(src.read_text())
    posture = dict(load(str(src))['posture_preference'])          # the effective policy (code defaults filled)
    posture['upper_arm_max_from_vertical_deg'] = float(gate)
    posture['basis'] = (posture.get('basis', '') + f' | ANALYSIS ONLY 2026-12-12: upper-arm gate set to {gate} deg (180 removes nothing) to '
                        'test whether the 45 deg gate decides the front grip of round 4 of job 51dcb764')
    v['posture_preference'] = posture
    out = W / f'{name}_gate{gate}_analysis_20261212.json'
    out.write_text(json.dumps(v, ensure_ascii=False, indent=1))
    eff = load(str(out))['posture_preference']
    assert eff['upper_arm_max_from_vertical_deg'] == float(gate)
    print(out, {k: eff[k] for k in ('upper_arm_max_from_vertical_deg', 'arm_facing', 'wrist_flip')})
