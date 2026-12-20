"""Serial warm-pool R2/R3 repeats; unchanged native, budgets and source inputs."""
import argparse,time,copy
from pathlib import Path
from contextlib import redirect_stdout,redirect_stderr
import replay
from unloading_sim.workbench.single_carton import layered as lp, geometry as geo, layered_reach as reach, layered_direct as direct, pipeline
from unloading_sim.workbench.single_carton.planner import SinglePlanner
profile={}
def wrap(obj,name,key):
 old=getattr(obj,name)
 def call(*a,**kw):
  start=time.monotonic()
  try:return old(*a,**kw)
  finally:
   d=profile.setdefault(key,dict(calls=0,seconds=0.));d['calls']+=1;d['seconds']+=time.monotonic()-start
 setattr(obj,name,call)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('output',type=Path);p.add_argument('--only',nargs='+');p.add_argument('--repeats',type=int,default=3);p.add_argument('--mode',choices=['layered','preset'],default='layered');args=p.parse_args()
 wrap(lp,'candidates','generation_inclusive')
 wrap(direct,'reach_disk','analytic_reach')
 wrap(geo,'valid_cups_many','grid_seal')
 wrap(reach.Estimate,'__call__','numeric_estimate')
 wrap(SinglePlanner,'screen_candidate','precheck')
 wrap(pipeline,'pipelined_candidates','full')
 pool=[]
 try:
  for case in replay.cases():
   if args.only and case['key'] not in args.only:continue
   for rep in range(-1,args.repeats): # -1 is warmup of both modes, excluded from the report.
    for mode in ('r2','r3'):
     out=args.output/f'{case["key"]}-{mode}-{rep+1}'
     if (out/'result.json').exists():continue
     out.mkdir(parents=True,exist_ok=True);profile.clear()
     print(out.name,flush=True)
     with (out/'run.log').open('w') as f,redirect_stdout(f),redirect_stderr(f):
      replay.one(copy.deepcopy(case),out,args.mode,pool,disable=['direct_lazy_poses'] if mode=='r2' else [])
     replay.save(out/'profile.json',dict(profile))
 finally:
  for workers in pool:workers.close();workers.wait_closed(60)
