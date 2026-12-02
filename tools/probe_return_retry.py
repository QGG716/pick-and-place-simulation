"""Replay one saved task record and screen EVERY stage of the loaded-return retry chain.

    python tools/probe_return_retry.py <task id | record folder> --config <single-carton config> [--output DIR]

Runs ``tools/replay_single_carton_record.py --frozen-scene --plan-cycle-entry`` on
the record with one change for this diagnostic only: when the direct loaded
return of a candidate has failed and ``return_retry_via`` is called, each stage
of the chain is screened on its own, as if every earlier stage had found
nothing:

  1. mirrored vias        (return_via)
  2. above the release    (return_above_release)
  3. free-lane centre     (return_centre_via)
  4. lift / retreat       (the lift options of return_retry_via)

Each stage stops at its own first clear option, exactly as when the chain
reaches it. The value returned to the planner is the production chain result
(the first stage that found an option), so the replayed plan is the
production plan. ``return-retry-probe.json`` in the output folder lists, per
call: the detach end ``qe``, the release goal, the carried carton, and every
stage's option rows (vias, legs, failing pair and fraction). Stage 5 (OMPL,
same goal) is used only when stages 1-4 find nothing; it is not searched here.

Offline diagnostic: no device, no motion or valve command; the replay's plan is
NOT_EXECUTABLE. Display it with ``tools/view_return_retry_in_sim.py``.
"""
from pathlib import Path
import json
import sys
import threading

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))
sys.path.insert(0, str(ROOT/'tools'))

import numpy as np

from unloading_sim.workbench.single_carton import planner as planner_module
from unloading_sim.workbench.single_carton.planner import SinglePlanner

CALLS = []
LOCK = threading.Lock()
ORIGINAL = SinglePlanner.return_retry_via


class _LiftOnly:
    """The planner with stages 1-3 switched off: return_retry_via then runs only its lift options."""

    def __init__(self, planner):
        site = {k: v for k, v in planner.site.items() if k not in ('loaded_return_above_release', 'loaded_return_centre_via')}
        object.__setattr__(self, '_planner', planner); object.__setattr__(self, 'site', site)

    def __getattr__(self, name):
        return getattr(self._planner, name)

    def return_via(self, *a, **k):
        return None


def _rows(folder, name):
    path = Path(folder)/name
    return json.loads(path.read_text()) if path.is_file() else None


def probe(self, context, qe, goal, folder, cancelled=None, record='detach', client=None, world=None):
    folder = Path(folder); attached = context.get('attachment')
    call = dict(record=record, folder=str(folder), qe=list(map(float, qe)), goal=list(map(float, goal)),
                attachment=None if not attached else dict(id=attached.get('id'), size=list(map(float, attached['size'])),
                                                          pose=np.asarray(attached['pose'], float).tolist()),
                stages=[])
    found = []
    tag = record + '-probe'

    def stage(key, name, run, evidence):
        try:
            vias = run()
            call['stages'].append(dict(key=key, name=name, found=vias, evidence=evidence))
        except Exception as e:
            vias = None
            call['stages'].append(dict(key=key, name=name, found=None, error=f'{type(e).__name__}: {e}', evidence=evidence))
        found.append(vias)
    stage('MIRRORED', '镜像中间点', lambda: self.return_via(context, qe, goal, folder, cancelled, tag + '1', client, {}),
          f'return-via-{tag}1.json')
    stage('ABOVE', '释放点正上方', lambda: self.return_above_release(context, qe, goal, folder, cancelled, tag + '2', client, {}),
          f'return-above-{tag}2.json')
    if world is not None:
        stage('CENTRE', '通道中线', lambda: self.return_centre_via(context, qe, goal, world, folder, cancelled, tag + '3', client, {}),
              f'return-centre-{tag}3.json')
    stage('LIFT', '抬升 / 外退', lambda: ORIGINAL(_LiftOnly(self), context, qe, goal, folder, cancelled, tag + '4', client, world),
          f'return-lift-{tag}4.json')
    # The production chain's answer, with its own switches.
    order = ['MIRRORED'] + (['ABOVE'] if planner_module.return_above_release_enabled(self.site) else []) \
        + (['CENTRE'] if world is not None and planner_module.return_centre_via_enabled(self.site) else []) + ['LIFT']
    result = None
    for key in order:
        k = next((i for i, s in enumerate(call['stages']) if s['key'] == key), None)
        if k is not None and found[k] is not None:
            result = found[k]; call['chain_choice'] = key; break
    call.setdefault('chain_choice', 'OMPL_SAME_GOAL')
    with LOCK:
        CALLS.append(call)
    return result


def main():
    SinglePlanner.return_retry_via = probe
    import replay_single_carton_record as replay
    argv = sys.argv[1:]
    out = None
    if '--output' in argv:
        out = Path(argv[argv.index('--output') + 1])
    else:
        from datetime import datetime
        out = ROOT/'outputs/single_carton_development'/f'retry-probe-{Path(argv[0]).name[:8]}-{datetime.now():%Y%m%dT%H%M%S}'
        argv += ['--output', str(out)]
    for flag in ('--frozen-scene', '--plan-cycle-entry'):
        if flag not in argv: argv.append(flag)
    sys.argv = [sys.argv[0]] + argv
    try:
        replay.main()
    finally:
        out = Path(out).resolve()
        # Evidence is written asynchronously (async_evidence): the rows are read once the replay has finished.
        for call in CALLS:
            for stage in call['stages']:
                stage['rows'] = _rows(call['folder'], stage['evidence'])
        record = Path(argv[0]) if Path(argv[0]).is_dir() else ROOT/'outputs/single_carton'/argv[0]
        (out/'return-retry-probe.json').write_text(json.dumps(dict(
            source_record=str(Path(record).resolve()), replay_folder=str(out), calls=CALLS,
            note='Every stage screened on its own (diagnostic); the replayed plan used the production chain order. '
                 'Joint-line screen results, not planned or audited paths; OMPL is not searched here.',
            physical_result='NOT_RUN'), ensure_ascii=False, indent=1))
        print('return-retry-probe.json:', out/'return-retry-probe.json', f'{len(CALLS)} calls', flush=True)


if __name__ == '__main__':
    main()
