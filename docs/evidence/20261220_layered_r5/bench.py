"""R5, same historical inputs and resident dev24 worker policy as R4."""
import argparse
import os
import sys
import subprocess
from contextlib import redirect_stdout, redirect_stderr
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'20261220_layered_r3'))
from replay import cases, one, read, save
from measure import observe, planning_process
from contextlib import nullcontext

FOCUS = {'06e49d08-0','06e49d08-1','470c5790-1','cf821db5-1','e324c69d-0'}


def bench(root, mode, repeats, only, profile_all=False):
    variant = 'layered-'+mode+'.json'
    pool = []
    assert os.environ['M710_MOVEIT_INSTALL_PREFIX'].endswith('/moveit-dev24')
    assert root.resolve().is_relative_to(Path('outputs').resolve())
    root.mkdir(parents=True)
    try:
        for i in range(repeats+1):
            for c in cases():
                key=c['key']
                if (only and key not in only) or (i and key not in FOCUS):
                    continue
                dst=root.resolve()/('main' if not i else 'repeat-'+str(i))/key
                dst.mkdir(parents=True)
                if subprocess.call(['pgrep','-f','^.*python[0-9.]* (-u )?-m unloading_sim.workbench($| )'],stdout=subprocess.DEVNULL)==0:
                    raise RuntimeError('WORKBENCH_BUSY')
                c['resources']=dict(cpu=sorted(os.sched_getaffinity(0)),native='dev24',
                    omp=os.environ['OMP_NUM_THREADS'],blas=os.environ['OPENBLAS_NUM_THREADS'])
                print('start',i,key,flush=True)
                with (dst/'run.log').open('w') as file, redirect_stdout(file), redirect_stderr(file), observe(c,profile_all):
                    one(c,dst,'layered',pool,variant=variant)
                save(dst/'result.json',c)
                print(i,key,c['status'],round(c['elapsed_s'],2),str(c.get('error',''))[:95],flush=True)
    finally:
        for workers in pool:
            workers.close()
            workers.wait_closed(60.)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('mode')
    p.add_argument('--repeats',type=int,default=0)
    p.add_argument('--only',nargs='+')
    p.add_argument('--record-worker',action='store_true')
    p.add_argument('--record-keys',nargs='+')
    p.add_argument('--profile-all',action='store_true')
    a=p.parse_args()
    with (planning_process(a.record_keys) if a.record_worker or a.mode=='r5' else nullcontext()):
        bench(a.root,a.mode,a.repeats,a.only,a.profile_all)
