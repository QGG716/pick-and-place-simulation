"""Serial, fresh-directory A/B runner. Run in a prepared checkout (see README)."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from variants import variant

TASKS = dict(b94860c7=0, **{'6264ddda': 0}, aa9afe8c=0, d480b523=1, a3d790dc=0,
             **{'1d1bddc7': 0, '470c5790': 1}, cf821db5=1)
GATE = '420b3d54'
BATCH = '06e49d08'


def read(path):
    return json.loads(path.read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, default=str) + '\n')


def history(field, task, dest):
    tree = '3dd040c' if task in ('d480b523', 'a3d790dc', GATE) else '3dd040c-gate80'
    record, = (field / ('20261217-' + tree) / 'outputs/single_carton').glob(task + '*')
    root = field / '20261217-3dd040c-gate80/outputs/single_carton'
    h = read(root / 'cross-cycle-inheritance.json')
    rc = read(root / 'release-side-cache.json')
    for old, count in [('6944926', 18), ('3dd040c', 20)]:
        prior = field / ('20261217-' + old) / 'outputs/single_carton'
        assert read(prior / 'cross-cycle-inheritance.json')['entries'] == h['entries'][:count]
        assert read(prior / 'release-side-cache.json') == dict(rc, return_lines=rc['return_lines'][:count-3])
    n = read(record / 'cross-cycle-inheritance-input.json')['available']
    assert n == 20 if task == GATE else h['entries'][n]['task_id'] == record.name
    save(dest / 'cross-cycle-inheritance.json', dict(h, entries=h['entries'][:n]))
    save(dest / 'release-side-cache.json', dict(rc, return_lines=rc['return_lines'][:n-3]))
    return record, n


def field_ui_running():
    """The field UI (any unloading_sim.workbench entry but the plan process and the smoke test): no replay while it runs
    (an offline replay once broke two real cycles)."""
    out = subprocess.run(['pgrep', '-af', 'python (-u )?-m unloading_sim.workbench'], capture_output=True, text=True).stdout
    return any(line and 'single_carton.plan_process' not in line and '--ui-smoke' not in line for line in out.splitlines())


def run(a, dest, task, mode):
    while field_ui_running():
        time.sleep(30)
    dest.mkdir(parents=True, exist_ok=False)
    tree = a.baseline if mode in ('base', 'cap2') and task != 'budget' else a.code
    cfg = dest / 'config.json'
    save(cfg, variant(a.config, mode))
    env = dict(os.environ, ROS_DOMAIN_ID=str(a.domain), PYTHONPATH=str(tree / 'src'),
               M710_MOVEIT_INSTALL_PREFIX=str(a.native), PYTHONDONTWRITEBYTECODE='1', ECO65_TIMING='1')
    def git(*args):
        return subprocess.check_output(['git', *args], cwd=tree)
    (dest / 'source.patch').write_bytes(git('diff', 'HEAD', '--', 'src', 'tools', 'ros2'))
    args = ['--config', str(cfg), '--output', str(dest / 'plan')]
    if task in (BATCH, 'budget'):
        record, n = a.frame, 0
        cmd = ['tools/batch_feasibility.py', str(record), '--max-cartons', '2']
        if task == 'budget':
            cmd += ['--preplan-deadline-s', '20']
    else:
        record, n = history(a.field, task, dest)
        cmd = ['tools/replay_single_carton_record.py', str(record), '--frozen-scene',
               '--targets', str(TASKS.get(task, 0)), '--plan-cycle-entry', '--prewarm-workers',
               '--planning-deadline-s', '90']
    command = [str(a.python), '-B', str(Path(__file__).with_name('record_runtime.py').resolve()),
               str(dest / 'runtime.json'), *cmd, *args]
    processes = subprocess.check_output(['ps', '-eo', 'args='], text=True).splitlines()
    meta = dict(task=task, mode=mode, tree=tree, commit=git('rev-parse','HEAD').decode().strip(),
                patch=digest(dest / 'source.patch'), config_sha256=digest(cfg), record=record,
                native=a.native, history=n, domain=a.domain, command=command, load=os.getloadavg(),
                other_replays=[s[:180] for s in processes if ('python' in s and 'bash -' not in s and
                    any(t in s for t in ('tools/replay_single_carton_record.py ', 'tools/batch_feasibility.py ')))],
                start=time.strftime('%F %T'))
    save(dest / 'result.json', meta)
    print('START', dest.name, mode, task, meta['start'], flush=True)
    with (dest / 'run.log').open('w') as log:
        r = subprocess.run(command, cwd=tree, env=env, stdout=log, stderr=subprocess.STDOUT)
    meta.update(code=r.returncode, end=time.strftime('%F %T'))
    for line in (dest / 'run.log').read_text().splitlines():
        if line.startswith('plan_cycle_entry '):
            meta.update(json.loads(line.split(' ', 1)[1]))
    batch = dest / 'plan/batch-feasibility.json'
    if batch.exists():
        meta.update(outcome=[(x['outcome'], x['planning_s']) for x in read(batch)['cartons']])
    save(dest / 'result.json', meta)
    print('END', mode, task, meta.get('outcome'), meta.get('entry_to_plan_ready_s'), r.returncode, flush=True)
    if 'outcome' not in meta:
        raise RuntimeError(str(dest / 'run.log'))


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    m = Path('/home/jd/eco65-measure/20261218-eec482e')
    p.add_argument('--code', type=Path, default=Path.cwd())
    p.add_argument('--baseline', type=Path, required=True)
    p.add_argument('--python', type=Path, default=m/'.venv-workbench/bin/python')
    p.add_argument('--config', type=Path)
    p.add_argument('--frame', type=Path, default=m/'replay-20261218/scene-after'/BATCH)
    p.add_argument('--field', type=Path, default=Path('/home/jd/eco65-field'))
    p.add_argument('--native', type=Path, default=m/'install/moveit-dev24')
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--domain', type=int, default=107)
    p.add_argument('--rounds', type=int, default=1)
    p.add_argument('--modes', nargs='+', default=['base','cap2','recover'])
    p.add_argument('--tasks', nargs='+', choices=[*TASKS,GATE,BATCH,'budget'], default=list(TASKS))
    a = p.parse_args()
    if a.config is None:
        a.config, = (m/'outputs/workbench').glob('single_carton.field_obsR_20261218_merged_gemini335l.calib-*.json')
    for k in ('code','baseline','config','native','output','field','frame','python'):
        setattr(a, k, getattr(a, k).absolute())
    a.output.mkdir(parents=True, exist_ok=False)
    for r in range(a.rounds):
        for task in a.tasks:
            for mode in a.modes[::(-1 if r % 2 else 1)]:
                run(a, a.output / f'r{r+1}' / task / mode, task, mode)
