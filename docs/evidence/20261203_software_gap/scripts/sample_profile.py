"""Sampling profile of one replay (2026-12-05): where the Python time of the planning threads goes.

Runs tools/replay_single_carton_record.py in this interpreter (same arguments) with a daemon
thread that samples sys._current_frames() every --interval-ms for threads whose name starts
with one of --threads, and writes, per thread group, the sample counts by innermost
function (self) and by every function on the stack (inclusive), plus the share of samples
spent waiting (innermost frame in threading/queue/selectors/socket waits).
Usage: sample_profile.py --profile-out OUT.json [--interval-ms 2] -- <replay arguments>
Measurement only; the sampler adds a few percent of GIL contention.
"""
import collections
import json
import runpy
import sys
import threading
import time

WAITS = ('threading.py', 'queue.py', 'selectors.py', 'socket.py', 'subprocess.py', 'concurrent/futures')


def main():
    argv = sys.argv[1:]
    split = argv.index('--')
    own, rest = argv[:split], argv[split+1:]
    out = own[own.index('--profile-out')+1]
    interval = float(own[own.index('--interval-ms')+1]) / 1000 if '--interval-ms' in own else .002
    prefixes = tuple(own[own.index('--threads')+1].split(',')) if '--threads' in own else (
        'planning-task', 'candidate', 'release-region', 'screen-lane')
    self_counts = collections.defaultdict(collections.Counter)
    incl_counts = collections.defaultdict(collections.Counter)
    totals = collections.Counter(); waits = collections.Counter()
    stop = threading.Event()

    def sampler():
        me = threading.get_ident()
        while not stop.is_set():
            names = {t.ident: t.name for t in threading.enumerate()}
            for ident, frame in sys._current_frames().items():
                if ident == me:
                    continue
                name = names.get(ident, '')
                if not name.startswith(prefixes):
                    continue
                group = next(p for p in prefixes if name.startswith(p))
                totals[group] += 1
                code = frame.f_code
                top = f'{code.co_filename.split("/src/")[-1]}:{code.co_name}'
                self_counts[group][top] += 1
                if any(w in code.co_filename for w in WAITS):
                    waits[group] += 1
                seen = set(); f = frame
                while f is not None:
                    c = f.f_code; key = f'{c.co_filename.split("/src/")[-1]}:{c.co_name}'
                    if key not in seen:
                        incl_counts[group][key] += 1; seen.add(key)
                    f = f.f_back
            time.sleep(interval)

    thread = threading.Thread(target=sampler, daemon=True, name='profile-sampler'); thread.start()
    sys.argv = ['tools/replay_single_carton_record.py'] + rest
    try:
        runpy.run_path('tools/replay_single_carton_record.py', run_name='__main__')
    except SystemExit:
        pass
    finally:
        stop.set(); thread.join(1.)
        report = dict(interval_s=interval, groups={
            g: dict(samples=totals[g], waiting_samples=waits[g],
                    self=self_counts[g].most_common(60), inclusive=incl_counts[g].most_common(120)) for g in totals})
        with open(out, 'w') as fh:
            json.dump(report, fh, indent=1)


if __name__ == '__main__':
    main()
