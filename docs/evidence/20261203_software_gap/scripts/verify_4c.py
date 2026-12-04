"""4c (2026-12-03): one detect_segment exchange versus detect + segment, bit for bit, on the GPU server.

Saved field colour frames (model input unchanged: full frame, JPEG95, field thresholds and prompt).
Per frame, in this order: A = detect then segment (two exchanges, as today), M = detect_segment
(one exchange), B = A again (shows whether the GPU path itself repeats). Compared: labels, scores,
boxes, SAM IoUs and every mask bit. Times: total per path and each exchange's round trip, server
inference and the rest (transfer and protocol). The first frame warms the GPU and is reported but
left out of the summary. Host details stay in the ignored local file. No robot, no vacuum.
Usage: ECO65_TIMING=1 python verify_4c.py CONFIG RECORD_DIR... --output OUT.json
"""
import argparse, json, statistics, sys, time
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'src'))
from unloading_sim.workbench import timing
from unloading_sim.workbench.contracts import RGBDFrame, DeviceTime, Stamp, Source
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.perception import make_detector


def stats(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs: return None
    p95 = xs[min(len(xs) - 1, int(round(0.95 * (len(xs) - 1))))]
    return dict(n=len(xs), median=round(statistics.median(xs), 4), p95=round(p95, 4), max=round(xs[-1], 4), min=round(xs[0], 4))


def run(detector, rgb, depth, oid, merged):
    detector.single_round_trip = merged
    frame = RGBDFrame(oid, 'saved', {}, 0, 0, DeviceTime(0, 'camera'), DeviceTime(0, 'camera'), Stamp.receive(Source.LIVE),
                      dict(width=rgb.shape[1], height=rgb.shape[0], fx=600, fy=600, ppx=320, ppy=240, model='SAVED', coeffs=[0] * 5),
                      .001, rgb, depth)
    mark = len(timing.recorder.events); t = time.monotonic()
    det = detector.detect_boxes(frame); seg = detector.segment(frame, det); total = time.monotonic() - t
    ex = [e for e in timing.recorder.events[mark:] if e['name'] == 'remote.round_trip']
    result = dict(labels=[d['label'] for d in seg.detections], scores=[d['score'] for d in seg.detections],
                  boxes=[d['bbox_xyxy'] for d in seg.detections], ious=[d['sam_predicted_iou'] for d in seg.detections],
                  masks=[np.asarray(m).tobytes() for m in seg.masks])
    times = dict(total_s=total, exchanges=len(ex), round_trip_s=sum(e['duration_s'] for e in ex),
                 server_inference_s=sum(e['server_inference_s'] or 0 for e in ex),
                 transfer_and_protocol_s=sum(e['transfer_and_protocol_s'] or 0 for e in ex))
    return result, times


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('config'); ap.add_argument('records', nargs='+'); ap.add_argument('--output', required=True)
    a = ap.parse_args()
    assert timing.ENABLED, 'run with ECO65_TIMING=1'
    c = load(Path(a.config)); det = dict(c['detector'], single_round_trip=False)
    t = time.monotonic(); detector = make_detector(**det); connect_s = time.monotonic() - t
    rows = []
    try:
        for k, r in enumerate(a.records):
            z = np.load(Path(r) / 'observation.npz'); rgb, depth = z['rgb'], z['depth']
            A, ta = run(detector, rgb, depth, f'v4c-{k}-A', False)
            M, tm = run(detector, rgb, depth, f'v4c-{k}-M', True)
            B, tb = run(detector, rgb, depth, f'v4c-{k}-B', False)
            row = dict(record=Path(r).name[:8], boxes=len(A['boxes']), merged_identical=A == M, repeat_identical=A == B,
                       differing=[key for key in A if A[key] != M[key]], separate=ta, merged=tm, separate_again=tb, warmup=k == 0)
            rows.append(row)
            print(json.dumps({x: row[x] for x in ('record', 'boxes', 'merged_identical', 'repeat_identical', 'differing')}
                             | dict(sep=round(ta['total_s'], 3), merged=round(tm['total_s'], 3))), flush=True)
    finally:
        detector.close()
    warm = [r for r in rows if not r['warmup']]
    summary = {f'{path}_{key}': stats([r[path][key] for r in warm]) for path in ('separate', 'merged', 'separate_again')
               for key in ('total_s', 'round_trip_s', 'server_inference_s', 'transfer_and_protocol_s')}
    summary['saved_total_s'] = stats([r['separate']['total_s'] - r['merged']['total_s'] for r in warm])
    out = dict(schema='eco65_verify_4c_v1', host='REDACTED_LOCAL_FILE', connect_s=connect_s, frames=len(rows),
               merged_identical_all=all(r['merged_identical'] for r in rows), repeat_identical_all=all(r['repeat_identical'] for r in rows),
               rows=rows, summary=summary, model_input='UNCHANGED_JPEG95_FULL_FRAME_FIELD_THRESHOLDS',
               scope='MEASUREMENT_ONLY_NO_ROBOT_NO_VACUUM')
    Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps(dict(merged_identical_all=out['merged_identical_all'], repeat_identical_all=out['repeat_identical_all'],
                          summary=summary), indent=1))


if __name__ == '__main__':
    main()
