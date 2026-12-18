"""Inspect a pinned local checkout with yesterday's historical prefixes. Offline only."""
import json, os, time, subprocess, shutil, hashlib, sys
from pathlib import Path as P
base=P(__file__).resolve().parent
work=P('/home/jd/eco65-measure/20261218-eec482e')
field=P('/home/jd/eco65-field')
cfg=next((work/'outputs/workbench').glob('single_carton.field_obsR_20261218_merged_gemini335l.calib-*.json'))
end=field/'20261217-3dd040c-gate80/outputs/single_carton'
def read(p):return json.loads(p.read_text())
h=read(end/'cross-cycle-inheritance.json');rc=read(end/'release-side-cache.json')
for old,n in [('6944926',18),('3dd040c',20)]:
 root=field/('20261217-'+old)/'outputs/single_carton'
 assert read(root/'cross-cycle-inheritance.json')['entries']==h['entries'][:n]
 assert read(root/'release-side-cache.json')==dict(rc,return_lines=rc['return_lines'][:n-3])
env=dict(os.environ,ROS_DOMAIN_ID='81',PYTHONPATH=str(work/'src'),M710_MOVEIT_INSTALL_PREFIX=str(work/'install/moveit-dev24'),PYTHONDONTWRITEBYTECODE='1',ECO65_TIMING='1')
chosen={'b94860c7':0,'d480b523':1,'cf821db5':1,'470c5790':1,'6264ddda':0,'aa9afe8c':0,'a3d790dc':0,'1d1bddc7':0,'420b3d54':0}
for t in sys.argv[1:] or chosen:
 subprocess.run(['git','diff','--quiet','eec482ed','--','src','ros2','tools/replay_single_carton_record.py'],cwd=work,check=True)
 procs=subprocess.check_output(['ps','-eo','args='],text=True).splitlines()
 if any(' -m unloading_sim.workbench.' in s and '.ui ' in s and 'python' in s and 'bash -' not in s for s in procs):sys.exit('live field UI')
 tree='3dd040c' if t in ('d480b523','a3d790dc','420b3d54') else '3dd040c-gate80'
 (record,)=(field/('20261217-'+tree)/'outputs/single_carton').glob(t+'*')
 n=read(record/'cross-cycle-inheritance-input.json')['available']
 assert n==20 if t=='420b3d54' else h['entries'][n]['task_id']==record.name
 dest=base/t;out=dest/'plan'
 if out.exists():continue
 dest.mkdir(exist_ok=True)
 (dest/'cross-cycle-inheritance.json').write_text(json.dumps(dict(h,entries=h['entries'][:n])))
 (dest/'release-side-cache.json').write_text(json.dumps(dict(rc,return_lines=rc['return_lines'][:n-3])))
 other=[s for s in procs if 'python' in s and ' tools/' in s and 'bash -' not in s and ('replay_single_carton_record.py' in s or 'batch_feasibility.py' in s)]
 meta=dict(task=t,history=n,lines=n-3,other_replays_at_start=bool(other),config=cfg.name,config_sha=hashlib.sha256(cfg.read_bytes()).hexdigest(),load=os.getloadavg(),start=time.strftime('%T'))
 print('START',meta,flush=True)
 with (dest/'run.log').open('w') as log:
  r=subprocess.run(['timeout','360',str(work/'.venv-workbench/bin/python'),'-B','tools/replay_single_carton_record.py',str(record),'--config',str(cfg),'--frozen-scene','--targets',str(chosen[t]),'--plan-cycle-entry','--prewarm-workers','--planning-deadline-s','90','--output',str(out)],stdout=log,stderr=subprocess.STDOUT,cwd=work,env=env)
 meta.update(end=time.strftime('%T'),code=r.returncode)
 lines=(dest/'run.log').read_text().splitlines()
 for line in lines:
  if line.startswith('plan_cycle_entry '):meta.update(json.loads(line.split(' ',1)[1]))
 (dest/'result.json').write_text(json.dumps(meta,indent=2))
 print('FINISH',t,meta.get('outcome','-'),meta.get('entry_to_return_s'),meta.get('candidate_index'),r.returncode,flush=True)
 if 'outcome' not in meta:
  print(*lines[-12:],sep='\n');sys.exit(1)
