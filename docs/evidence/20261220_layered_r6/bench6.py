"""One reused dev24 pool. Interleave modes by target, rotate order each warm repeat."""
import argparse
from contextlib import contextmanager, redirect_stdout, redirect_stderr
from copy import deepcopy
from threading import Lock
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch
import numpy as np

from replay import cases, one, save
from measure import observe, planning_process
from bench import FOCUS
from unloading_sim.workbench.single_carton import layered_direct as direct, geometry, layered_audit, pipeline
from unloading_sim.workbench.single_carton.planner import SinglePlanner

SLOW={'ff7f0319-0','b94860c7-0','470c5790-1','cf821db5-1','6264ddda-0'}


@contextmanager
def concrete(c):
    """Observe inputs at real decision sites independently of the final ledger."""
    queued=pipeline.SegmentAudit.run
    fingerprint=layered_audit.fingerprint
    queue=[]
    hashes=[]
    lock=Lock()
    def run_chunk(audit,index,worker):
        with lock:
            queue.append([audit.segment['record'],index,time.monotonic()-audit.started])
        return queued(audit,index,worker)
    def hash_request(*args,**kw):
        t=time.thread_time()
        try:return fingerprint(*args,**kw)
        finally:
            with lock:hashes.append(time.thread_time()-t)
    original=geometry.valid_cups
    elbow=direct.registered_reach
    reserve=direct.reserve_release
    screen=SinglePlanner.screen_candidate
    calls=[]
    sources=set()
    points=set()
    pairs=set()
    def account(kind,row,transform,ledger):
        pose=(row['face'],*np.round(np.array(transform).ravel(),8))
        assert row in ledger['candidates'] and any(e['event']=='REGISTER' and e['index']==row['index']
                                                   for e in ledger['events'])
        assert np.allclose(transform,row['tcp'],atol=1e-9,rtol=0)
        calls.append([kind,row['index']])
        sources.add(pose)
        assert len(sources)<=2
    def reach(row,*args):
        account('elbow',row,row['tcp'],sys._getframe(1).f_locals['data'])
        return elbow(row,*args)
    def cups(tcp,*args,**kw):
        frame=sys._getframe(1)
        if frame.f_code is direct._generate.__code__:
            v=frame.f_locals
            account('seal',v['row'],tcp,v['data'])
        return original(tcp,*args,**kw)
    def precheck(*a,**kw):
        frame=sys._getframe(1)
        if frame.f_code is direct.search.__code__:
            v=frame.f_locals
            account('screen',v['row'],v['row']['tcp'],v['data'])
        return screen(*a,**kw)
    def release(ctx,box,tcp,point,belt):
        p=((belt or {}).get('id'),*np.round(point,6))
        points.add(p)
        pairs.add((box['grip_face'],*np.round(np.asarray(tcp).ravel(),7),*p))
        assert len(points)<=2 and len(pairs)<=4
        return reserve(ctx,box,tcp,point,belt)
    with patch.object(layered_audit,'fingerprint',hash_request),patch.object(pipeline.SegmentAudit,'run',run_chunk), \
         patch.object(direct,'registered_reach',reach),patch.object(geometry,'valid_cups',cups), \
         patch.object(direct,'reserve_release',release),patch.object(SinglePlanner,'screen_candidate',precheck):
        yield
    c['overhead']=dict(chunk_queue_s=queue,fingerprint_thread_cpu_s=sum(hashes),fingerprints=len(hashes))
    c['concrete']=dict(calls=calls,poses=len(sources),points=len(points),combinations=len(pairs))


def run(root,modes,n,only,record):
    assert root.resolve().is_relative_to(Path('outputs').resolve())
    assert os.environ['M710_MOVEIT_INSTALL_PREFIX'].endswith('/moveit-dev24')
    pool=[]
    try:
        with planning_process(record):
            for i in range(n+1):
                for j,case in enumerate(cases()):
                    key=case['key']
                    if (i and key not in FOCUS|SLOW) or (only and key not in only):continue
                    for mode in (modes if (i+j)%2==0 else reversed(modes)):
                        c=deepcopy(case)
                        dst=root.resolve()/mode/('main' if not i else 'repeat-'+str(i))/key
                        dst.mkdir(parents=True)
                        print('start',i,mode,key,flush=True)
                        c['resources']=dict(cpu=sorted(os.sched_getaffinity(0)),native='dev24',
                            omp=os.environ['OMP_NUM_THREADS'],blas=os.environ['OPENBLAS_NUM_THREADS'])
                        with (dst/'run.log').open('w') as log,redirect_stdout(log),redirect_stderr(log),observe(c),concrete(c):
                            one(c,dst,'layered',pool,variant='layered-'+mode+'.json')
                        save(dst/'result.json',c)
                        print(i,mode,key,c['status'],round(c['elapsed_s'],2),str(c.get('error',''))[:90],flush=True)
    finally:
        for worker in pool:
            worker.close()
            worker.wait_closed(60.)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('modes',nargs='+')
    p.add_argument('--repeats',type=int,default=0)
    p.add_argument('--only',nargs='+')
    p.add_argument('--record',nargs='*',default=[])
    p.add_argument('--all-record',action='store_true')
    a=p.parse_args()
    run(a.root,a.modes,a.repeats,a.only,None if a.all_record else a.record)
