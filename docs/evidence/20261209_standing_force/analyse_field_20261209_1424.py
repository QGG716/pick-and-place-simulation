"""Read-only summary of the field run 2026-12-09 14:24 (tree 20261208-bf91403): why the approach stopped
(SDK_SEND_OVERRUN) and why the following jobs never got an observation. Usage:
    python analyse_field_20261209_1424.py /home/jd/eco65-field/20261208-bf91403/outputs/single_carton > summary.json
"""
import json, statistics, sys
from pathlib import Path

root = Path(sys.argv[1])
TASK, MOTION = 'b767173e0a4e48c9bc1f26a97db61ee2', '30d9442df1e248edb5ddcf9633561f8c'
JOBS = ['1a95751fe5d746d98ec611b1c18cfab7', '47d3ae48683f43f69a99e0d4db34cf05', '290262efb7704596a8db91a4d44e5d24',
        '7a6cad0376d949c79dfb55a64565ab7f', '707f4728119341cba384cc1cce2ade49']
rows = [json.loads(l) for l in (root/TASK/'motion'/MOTION/'events.jsonl').open()]
send = [r for r in rows if r['kind'] == 'send']; fb = [r for r in rows if r['kind'] == 'feedback']
accepted = next(r for r in rows if r['kind'] == 'accepted')
call = [r['returned_s'] - r['sent_s'] for r in send]
t0 = send[0]['sent_s']
t_last = send[-1]['returned_s']
recv = [r['sample']['received_s'] for r in fb if r['sample']['received_s'] >= t0]
gap = lambda xs: [b - a for a, b in zip(xs, xs[1:])]
gaps = gap([t for t in recv if t <= t_last]); after = gap([t for t in recv if t > t_last])
pressure = [json.loads(l) for l in (root/TASK/'events.jsonl').open()]
pressure = [p for p in pressure if p['kind'] == 'pressure' and p['host_monotonic_s'] >= t0 - 1]
out = dict(
    task=TASK, motion_task=MOTION,
    result=json.load((root/TASK/'motion'/MOTION/'result.json').open()),
    monitor=dict(jitter_s=accepted['monitor']['jitter_s'], max_send_gap_s=accepted['monitor']['max_send_gap_s']),
    sends=len(send), total_points=4560, stopped_after_s=round(send[-1]['sent_s'] - t0, 3),
    sdk_call_ms=dict(median=round(statistics.median(call)*1e3, 4), p99=round(sorted(call)[int(.99*len(call))]*1e3, 3),
                     max=round(max(call)*1e3, 3), last=round(call[-1]*1e3, 3),
                     over_0_25_ms_at_s=[round(s['sent_s'] - t0, 3) for s, c in zip(send, call) if c > 2.5e-4]),
    feedback_receiver_gap_ms=dict(max_while_sending=round(max(gaps)*1e3, 2),
                                  median_while_sending=round(statistics.median(gaps)*1e3, 3),
                                  max_after_stop_request=round(max(after)*1e3, 2)),
    pressure_gripper_kpa=sorted({round(p['kpa'], 1) for p in pressure if p['channel'] in (1, 2, 3)}),
    pressure_ch4_kpa=sorted({round(p['kpa'], 1) for p in pressure if p['channel'] == 4}),
    jobs=[])
for j in JOBS:
    ev = [json.loads(l) for l in (root/'jobs'/j/'events.jsonl').open()]
    start = ev[0]['host_monotonic_s']; end = [e for e in ev if e['kind'] == 'job_ended'][-1]
    out['jobs'].append(dict(job=j, kinds=[e['kind'] for e in ev], ended=end['reason'], detail=end.get('detail'),
                            duration_s=round(end['host_monotonic_s'] - start, 1)))
print(json.dumps(out, ensure_ascii=False, indent=1))
