"""0c (2026-12-03): detection link on the field uplink, per stage, saved field frames.

The field configuration's remote GPU detector (unchanged model, thresholds, prompt, JPEG95)
detects and segments each saved colour frame exactly as the workbench does (detect, then
segment by image digest, uploading again only if the server has not cached it). Spans of
the existing timing module split each frame into encode, round trip (server inference and
upload/protocol) and mask decode. Then the ICMP round trip (ping) and the SSH upload rate
(2 MB and 8 MB, minus a 0-byte transfer). Host details stay in the ignored local file and
are not written to the output. No robot, no vacuum, nothing executable.
Usage: ECO65_TIMING=1 python link_0c.py CONFIG RECORD_DIR... --output OUT.json
"""
import argparse, json, os, re, statistics, subprocess, sys, time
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


def ssh_cmd(remote, command):
    return ['ssh', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=15', '-i',
            os.path.expanduser(remote['identity_file']), '-p', str(remote['port']), f"{remote['user']}@{remote['host']}", command]


def upload_rate(remote, size, reps=3):
    data = os.urandom(size); out = []
    for _ in range(reps):
        t = time.monotonic(); subprocess.run(ssh_cmd(remote, 'cat > /dev/null'), input=data, check=True, timeout=600); out.append(time.monotonic() - t)
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('config'); ap.add_argument('records', nargs='+'); ap.add_argument('--output', required=True)
    a = ap.parse_args()
    assert timing.ENABLED, 'run with ECO65_TIMING=1'
    c = load(Path(a.config)); det = c['detector']; remote = det['remote']
    started = time.monotonic(); detector = make_detector(**det); connect_s = time.monotonic() - started
    rows = []
    for k, r in enumerate(a.records):
        z = np.load(Path(r) / 'observation.npz'); rgb = z['rgb']
        frame = RGBDFrame(f'link-0c-{k}', 'saved', {}, k, k, DeviceTime(0, 'camera'), DeviceTime(0, 'camera'), Stamp.receive(Source.LIVE),
                          dict(width=rgb.shape[1], height=rgb.shape[0], fx=600, fy=600, ppx=320, ppy=240, model='SAVED', coeffs=[0] * 5),
                          .001, rgb, z['depth'])
        mark = len(timing.recorder.events)
        t0 = time.monotonic(); seg = detector.detect(frame); total = time.monotonic() - t0
        ev = timing.recorder.events[mark:]
        get = lambda name, **m: [e for e in ev if e['name'] == name and all(e.get(k) == v for k, v in m.items())]
        rt = {op: (get('remote.round_trip', op=op) or [None])[0] for op in ('detect', 'segment')}
        rows.append(dict(record=Path(r).name[:8], total_s=total, boxes=len(seg.detections),
                         encode_detect_s=sum(e['duration_s'] for e in get('remote.encode_image', op='detect')),
                         encode_segment_s=sum(e['duration_s'] for e in get('remote.encode_image', op='segment')),
                         decode_masks_s=sum(e['duration_s'] for e in get('remote.decode_masks')),
                         **{f'{op}_{k}': (rt[op] or {}).get(k2) for op in rt for k, k2 in (('round_trip_s', 'duration_s'), ('server_inference_s', 'server_inference_s'),
                                                                                       ('transfer_and_protocol_s', 'transfer_and_protocol_s'),
                                                                                       ('sent_bytes', 'sent_image_bytes'), ('received_bytes', 'received_bytes'))}))
        print(rows[-1], flush=True)
    detector.close()
    host = remote['host']
    ping = subprocess.run(['ping', '-c', '20', '-i', '0.2', host], stdout=subprocess.PIPE, text=True).stdout
    rtts = [float(x) / 1000 for x in re.findall(r'time=([\d.]+) ms', ping)]
    zero = upload_rate(remote, 0); two = upload_rate(remote, 2 << 20); eight = upload_rate(remote, 8 << 20)
    base = statistics.median(zero)
    link = dict(icmp_rtt_s=stats(rtts), icmp_received=len(rtts), ssh_zero_byte_s=stats(zero),
                upload_2MB_s=stats(two), upload_8MB_s=stats(eight),
                upload_rate_bytes_s=dict(two_MB=(2 << 20) / (statistics.median(two) - base), eight_MB=(8 << 20) / (statistics.median(eight) - base)))
    keys = [k for k in rows[0] if k not in ('record', 'boxes')]
    summary = {k: stats([r[k] for r in rows]) for k in keys}
    out = dict(schema='eco65_link_0c_v1', host='REDACTED_LOCAL_FILE', connect_s=connect_s, frames=len(rows), rows=rows, summary=summary, link=link,
               model_input='UNCHANGED_JPEG95_FULL_FRAME', scope='MEASUREMENT_ONLY_NO_ROBOT_NO_VACUUM')
    Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps(dict(summary=summary, link=link), indent=1))


if __name__ == '__main__':
    main()
