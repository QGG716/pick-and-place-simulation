"""Keep native solver, encoding, queue and audit clocks separate from uninstrumented runs."""
import os
import sys
import time
from contextlib import redirect_stdout, redirect_stderr
from pathlib import Path

from replay import cases, one, save
from measure import observe
from unloading_sim.workbench import timing

def run(root, keys, mode='r5'):
    assert timing.ENABLED and root.resolve().is_relative_to(Path('outputs').resolve())
    pool=[]
    try:
        for c in cases():
            if keys and c['key'] not in keys:continue
            dst=root.resolve()/'main'/c['key']
            dst.mkdir(parents=True)
            print('start',c['key'],flush=True)
            begin=time.monotonic()
            with (dst/'run.log').open('w') as log, redirect_stdout(log),redirect_stderr(log),observe(c):
                one(c,dst,'layered',pool,variant='layered-'+mode+'.json')
            save(dst/'result.json',c)
            writer=timing.write_later(dst/'spans.json','replay',since=begin)
            writer.join()
            if writer.error:raise writer.error
            print(c['key'],c['status'],round(c['elapsed_s'],3),flush=True)
    finally:
        for w in pool:
            w.close()
            w.wait_closed(60.)

if __name__=='__main__':
    run(Path(sys.argv[1]),sys.argv[2:],os.getenv('R6_PROFILE','r5'))
