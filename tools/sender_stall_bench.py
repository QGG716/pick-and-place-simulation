"""Timed-sender stall benchmark under CPU load (user request 2026-12-01
"SEND_DEADLINE_MISSED ... 必须要根治"). No device, no robot, no valve.

A child process mimics the execution worker (controlled.service.worker): a
SCHED_FIFO timed thread that wakes every 0.5 ms and "sends" every 5 ms (a
0.2 ms GIL-free call, like the vendor ctypes call), a UDP-receiver-like thread
(json.loads + numpy per 5 ms packet), a record-writer thread (json.dumps per
event) and the command loop (pipe.poll). Normal-priority busy processes load
every CPU the UI would use.

    BEFORE: only the sender is SCHED_FIFO; no CPU reservation (field until 2026-12-01).
    AFTER:  helpers SCHED_FIFO below the sender (service.thread_realtime); the
            worker on the reserved CPUs (service.pin_execution_process) and the
            load processes off them (service.leave_execution_cpus).

Reports, per mode, the sends late by more than the engine's 2 ms jitter limit
and the largest gap between sends (the engine stops above 9 ms) - the two
SEND_DEADLINE_MISSED conditions.

    python tools/sender_stall_bench.py --seconds 60 --load 24
Run only while the field UI is closed: the load processes occupy every CPU.
"""
import argparse
import json
import multiprocessing as mp
import os
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))

PERIOD_S = .005
JITTER_LIMIT_S = .002          # MonitorConfig.jitter_s
MAX_GAP_S = .009               # MonitorConfig.max_send_gap_s


def load_process(stop, cpus):
    if cpus is not None:
        os.sched_setaffinity(0, cpus)
    x = 0
    payload = {'q': [0.1] * 6, 'raw': {'joint_status': {'joint_position': list(range(6))}}}
    while not stop.is_set():
        for _ in range(2000):
            x += 1
        json.loads(json.dumps(payload))     # interpreter-heavy work like the UI/vision threads


def bench_worker(mode, seconds, out):
    from unloading_sim.workbench.controlled import service as S
    import numpy as np
    if mode in ('AFTER', 'AFTER_PIN'):
        pinned = S.pin_execution_process(dict(mode='RESERVED'))
    else:
        pinned = dict(mode='NOT_RESERVED')
    S.sender_switch_interval()
    stop = threading.Event()
    from queue import SimpleQueue
    events = SimpleQueue()
    scheduling = {}
    helper = (lambda role: scheduling.__setitem__(role, S.thread_realtime(role))) if mode in ('AFTER', 'AFTER_FIFO') else (lambda role: None)
    latest = {}

    def receiver():
        helper('udp_receiver')
        raw = json.dumps({'state': 'realtime_arm_joint_state', 'joint_status': {
            'joint_position': [1000 * i for i in range(6)], 'joint_speed': [10] * 6,
            'joint_en_flag': [1] * 6, 'joint_err_code': [0] * 6}, 'err': {'err': ['0']}})
        while not stop.is_set():
            time.sleep(PERIOD_S)
            data = json.loads(raw); j = data['joint_status']
            q = np.asarray(j['joint_position'], float) * .001
            latest['sample'] = dict(q=q.tolist(), received_s=time.monotonic(), raw=data)

    def writer():
        helper('record_writer')
        sink = open(os.devnull, 'w')
        while True:
            msg = events.get()
            if msg is None:
                return
            sink.write(json.dumps(msg) + '\n')

    sends = []

    def timed():
        scheduling['sender'] = S.sender_realtime()
        start = time.monotonic(); index = 0; last = None
        while not stop.is_set():
            due = start + index * PERIOD_S
            begin = time.monotonic()
            if begin >= due:
                time.sleep(.0002)                       # GIL-free vendor call
                sends.append((due, begin))
                events.put(dict(kind='send', index=index, due_s=due, sent_s=begin, q=[0.] * 6))
                index += 1
                last = begin
            s = latest.get('sample')
            if s is not None:
                events.put(dict(kind='feedback', sample={'q': s['q'], 'received_s': s['received_s']}))
            time.sleep(.0005)

    helper('command_loop')
    threads = [threading.Thread(target=f, daemon=True) for f in (receiver, writer, timed)]
    for t in threads:
        t.start()
    end = time.monotonic() + seconds
    a, b = mp.Pipe()
    while time.monotonic() < end:
        a.poll(.01)
    stop.set(); events.put(None)
    for t in threads:
        t.join(1)
    import numpy as np
    late = np.array([begin - due for due, begin in sends])
    gaps = np.diff([begin for _, begin in sends])
    t0 = sends[0][0] if sends else 0.
    worst = sorted(((begin - due) * 1000, due - t0) for due, begin in sends)[-5:]
    out.put(dict(mode=mode, worst_late_ms_at_s=[(round(a, 2), round(b, 2)) for a, b in worst],
                 threads=len(os.listdir('/proc/self/task')), sends=len(sends), late_over_2ms=int((late > JITTER_LIMIT_S).sum()),
                 gaps_over_9ms=int((gaps > MAX_GAP_S).sum()), max_late_ms=float(late.max() * 1000),
                 p999_late_ms=float(np.percentile(late, 99.9) * 1000), max_gap_ms=float(gaps.max() * 1000),
                 scheduling=scheduling, pinned=pinned))


def run(mode, seconds, load):
    from unloading_sim.workbench.controlled import service as S
    reserved = S.reserved_cpus(dict(mode='RESERVED'))
    ui_cpus = None if (mode in ('BEFORE', 'AFTER_FIFO') or reserved is None) else set(range(os.cpu_count())) - reserved
    ctx = mp.get_context('spawn'); stop = ctx.Event(); out = ctx.Queue()
    loads = [ctx.Process(target=load_process, args=(stop, ui_cpus), daemon=True) for _ in range(load)]
    for p in loads:
        p.start()
    time.sleep(1.)
    w = ctx.Process(target=bench_worker, args=(mode, seconds, out)); w.start()
    result = out.get(timeout=seconds + 60); w.join(5)
    stop.set()
    for p in loads:
        p.join(5)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds', type=float, default=60.)
    p.add_argument('--load', type=int, default=None, help='busy processes (default: 1.5 x CPUs)')
    p.add_argument('--modes', default='BEFORE,AFTER')
    p.add_argument('--output', type=Path)
    a = p.parse_args()
    load = a.load if a.load is not None else int(1.5 * (os.cpu_count() or 4))
    results = []
    for mode in a.modes.split(','):
        r = run(mode, a.seconds, load); r['load_processes'] = load; r['seconds'] = a.seconds
        results.append(r); print(json.dumps(r, ensure_ascii=False), flush=True)
    if a.output:
        a.output.write_text(json.dumps(dict(scope='SENDER_STALL_BENCH_NO_DEVICE', results=results), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
