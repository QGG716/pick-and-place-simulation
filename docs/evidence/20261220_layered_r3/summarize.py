"""Portable counters and same-input outcome/timing evidence, including regressions."""
import json,importlib.util,statistics as st
from pathlib import Path
from collections import Counter
import numpy as np
from replay import read,save
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
spec=importlib.util.spec_from_file_location('r1summary',HERE.parent/'20261219_layered/summarize.py');old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)
def compact(path):
 d=read(path/'result.json');folder=path/'plan';reports=[read(f) for f in folder.rglob('*layered-search.json')]
 new=any('seal_batches' in r for r in reports)
 if new:reports=[max(reports,key=lambda r:len(r['candidates']))]
 cs=[c for r in reports for c in r['candidates']]
 r=dict(key=d['key'],status=d['status'],error=d.get('error'),layer=d.get('height',{}).get('layer'),
        preparation_s=d.get('preparation_s'),motion_s=d.get('motion_planning_s'),total_s=d.get('planning_s',d.get('elapsed_s')),
        physical='NOT_RUN',cycle_estimate_s=d.get('serial_cycle_estimate_s'),virtual_s=d.get('total_virtual_s'),lift_virtual_s=d.get('lift_motion_virtual_s'),settle_virtual_s=d.get('settle_wait_virtual_s'),candidates=cs,first_hit=d.get('candidate')==0 if d['status']=='PLAN_READY' else False)
 r['counts']=dict(poses=len(cs),screens=sum(c['screen']!='NOT_STARTED' for c in cs),
    full=sum(len(x['planning_order']) for x in reports),points=len(d.get('points',[])))
 if new:
  v=reports[0];r['counts'].update(grid_scans=v['grid_scans'],numeric_estimates=v['numerical_reach_estimates'],
    seal_batches=v['seal_batches'],same_pose_rechecks=v['rechecks'],combinations=len(v.get('release_combinations',[])),
    native_dispatched=len(v.get('native_dispatches',[])),
    ik_batch_dispatches=sum(e.get('operation') in ('ik','sc_ik_batch') for e in v.get('native_dispatches',[])),
    detach_path_dispatches=sum(e.get('operation') in ('plan','sc_detach_transfer','sc_plan_segment') and 'detach' in e['name'] for e in v.get('native_dispatches',[])))
  r['times']=v['times'];r['native_dispatches']=v.get('native_dispatches',[])
  assert r['counts']['poses']<=3 and r['counts']['combinations']<=9 and r['counts']['points']<=3
  assert sum(v['seal_batches'])==len(cs)
  assert not v['grid_scans'] and not v['numerical_reach_estimates']
 # Persisted per-native-call files include pending and cancellation records, not only successes.
 native=[];pairs=[]
 for f in folder.rglob('*-native.json'):
  x=read(f);req=x.get('request',{});res=x.get('result') or {};fail=res.get('failure') or res.get('path_failure') or {}
  if fail.get('pair') and fail['pair'] not in pairs:pairs.append(fail['pair'])
  if 'ik' in f.name or 'detach' in f.name:
   native.append(dict(file=str(f.relative_to(folder)),status=x.get('status',res.get('status')),
    solutions=len(x.get('distinct_solutions',res.get('solutions',[]))),seeds=len(x.get('seeds',req.get('seeds',[]))),replied_seeds=len(x.get('replies',[]))))
 r['native_records']=native;r['failure_pairs']=pairs
 r['counts'].update(ik_request_records=sum('ik' in x['file'].split('/')[-1] for x in native),
      ik_seed_replies=sum(x['replied_seeds'] for x in native),returned_ik_branches=sum(x['solutions'] for x in native),detach_records=sum('detach' in x['file'].split('/')[-1] for x in native))
 if d['status']=='PLAN_READY':
  r['choice']=old.choice(read(folder/'complete-plan-NOT-EXECUTABLE.json')['plan'])
  assert r['choice']['full_audit'] and all(s[1]=='PASS' for s in d['stages'])
  assert d['simulation']['state']=='COMPLETE'
 return r

def main():
 rows=[]
 for p in sorted((ROOT/'outputs/layered-r3-verified').glob('*/result.json')):
  d=read(p);base=ROOT/'outputs/layered-r3-r2control'/p.parent.name
  if not (base/'result.json').exists():base=ROOT/'outputs/layered-r2-verified'/p.parent.name
  b=read(base/'result.json')
  for key in ['sha256','q_start','budget','target','queue','return_j1','frozen_lift']:assert d[key]==b[key],(p,key)
  rows.append(dict(key=d['key'],r2=compact(base),r2_original=compact(ROOT/'outputs/layered-r2-verified'/p.parent.name),r3=compact(p.parent)))
 save(HERE/'results.json',rows)
 lines=['# 第三轮逐箱同输入对照','', '| 箱 | 层 | 二轮 / 三轮 | 三轮 抓姿/预检/完整派发 | 二轮 / 三轮总时间 s | 三轮选姿/预检/完整规划 s | 失败说明 |','|---|---|---|---|---|---|---|']
 for r in rows:
  a,b=r['r2'],r['r3'];c=b['counts'];t=b.get('times',{});select=t.get('direct',0)+t.get('seal',0)
  lines.append(f"| {r['key']} | {b['layer']} | {a['status']} / {b['status']} | {c['poses']}/{c['screens']}/{c['full']} | {a['total_s']:.2f} / {b['total_s']:.2f} | {select:.3f}/{t.get('precheck',0):.3f}/{t.get('full',0):.3f} | {old.simple_pair(b['error'] or '')[:300]} |")
 (HERE/'cartons.md').write_text('\n'.join(lines)+'\n')
 quality=['# 质量与实际内部工作','','原生逆解分支/脱垛尝试包含同一抓姿的合法恢复，不能等同于新抓姿。原始 native_dispatches 和含失败/取消的逐请求记录索引见 results.json。','', '| 箱 | 二轮 / 三轮成功密封数 | 二轮 / 三轮 TCP半径 mm | 三轮首次命中 | 抓姿 / 密封批内姿态 / 预检 / 完整派发 | 数值估计 / 网格 | 共享点 / 不同抓放组合 | IK批量派发/种子回复/返回分支 | 脱垛路径派发/含审计记录 |','|---|---|---|---|---|---|---|---|---|']
 for r in rows:
  a,b=r['r2_original'],r['r3'];c=b['counts']
  def val(x,k,scale=1):
   z=x.get('choice',{}).get(k);return '—' if z is None else str(round(z*scale,2))
  quality.append(f"| {r['key']} | {val(a,'seals')} / {val(b,'seals')} | {val(a,'radius_m',1000)} / {val(b,'radius_m',1000)} | {b['first_hit']} | {c['poses']} / {sum(c.get('seal_batches',[]))} / {c['screens']} / {c['full']} | {c.get('numeric_estimates',0)} / {c.get('grid_scans',0)} | {c['points']} / {c.get('combinations',0)} | {c.get('ik_batch_dispatches',0)}/{c['ik_seed_replies']}/{c['returned_ik_branches']} | {c.get('detach_path_dispatches',0)}/{c['detach_records']} |")
 (HERE/'quality.md').write_text('\n'.join(quality)+'\n')
 cycles=['# 计划等待与模拟周期','','模拟升降/停稳不冒充墙钟。串行周期估计来自原回放器（准备+规划墙钟+虚拟执行），无真机节拍证据。','', '| 箱 | 三轮准备/运动规划墙钟 s | 三轮模拟升降/停稳 s | 二轮 / 三轮串行周期估计 s |','|---|---|---|---|']
 for r in rows:
  a,b=r['r2'],r['r3']
  def fmt(v):return '—' if v is None else f'{v:.2f}'
  cycles.append(f"| {r['key']} | {fmt(b['preparation_s'])}/{fmt(b['motion_s'])} | {fmt(b['lift_virtual_s'])}/{fmt(b['settle_virtual_s'])} | {fmt(a['cycle_estimate_s'])} / {fmt(b['cycle_estimate_s'])} |")
 (HERE/'cycles.md').write_text('\n'.join(cycles)+'\n')


 repeats={}
 for p in sorted([*(ROOT/'outputs/layered-r3-repeats').glob('*/result.json'),*(ROOT/'outputs/layered-r3-static-repeats').glob('*/result.json')]):
  parts=p.parent.name.rsplit('-',2);case,mode,rep=parts
  if 'static-repeats' in str(p):case+=' [preset 639 mm]'
  if rep=='0':continue
  c=compact(p.parent);pr=read(p.parent/'profile.json')
  select=(sum(c['times'][k] for k in ['direct','seal']) if mode=='r3' and 'times' in c else pr.get('generation_inclusive',{}).get('seconds',0))
  repeats.setdefault(case,{}).setdefault(mode,[]).append(dict(status=c['status'],select_s=select,total_s=c['total_s'],
    direct_s=max(0.,c.get('times',{}).get('direct',0)-pr.get('analytic_reach',{}).get('seconds',0)) if mode=='r3' else max(0.,select-pr.get('grid_seal',{}).get('seconds',0)-pr.get('numeric_estimate',{}).get('seconds',0)),
    seal_s=c.get('times',{}).get('seal',0) if mode=='r3' else pr.get('grid_seal',{}).get('seconds',0),
    reach_s=pr.get('analytic_reach' if mode=='r3' else 'numeric_estimate',{}).get('seconds',0),
    precheck_s=pr.get('precheck',{}).get('seconds',0),full_s=pr.get('full',{}).get('seconds',0)))
 save(HERE/'repeated_times.json',repeats)
 lines=['# 同机预热后重复测量','', '每个模式先预热一次（编号0，不计），随后交替串行各3次。选择=直接计算+精确密封（旧模式含数值估计）；预检、完整候选规划互不重复。总时间另含准备和任务开销，不将子项重复相加。失败/提前拒绝不算成功提速。','', '| 箱/模式 | 成功/重复 | 选姿中位/最慢 s | 预检中位/最慢 s | 完整候选规划中位/最慢 s | 总时间中位/最慢 s |','|---|---|---|---|---|---|']
 for k,modes in repeats.items():
  for mode,rr in modes.items():
   vals=['%.3f / %.3f'%(st.median(x[v] for x in rr),max(x[v] for x in rr)) for v in ['select_s','precheck_s','full_s','total_s']]
   lines.append('| '+f"{k}/{mode} | {sum(x['status']=='PLAN_READY' for x in rr)}/{len(rr)} | "+' | '.join(vals)+' |')
 (HERE/'timing.md').write_text('\n'.join(lines)+'\n')
 breakdown=['# 选姿计时分解','','均为预热后3次的中位数/最慢值，单位秒。R3直接计算不含解析可达和精确密封；R2其他生成=总生成减批量密封扫描和数值估计，含少量最终候选封装/接触复核，不能当作纯解析计算比较。工具公共预处理及任务开销在总墙钟内，不重复相加。','', '| 箱/模式 | 直接计算或其他生成 | 密封（R2批量扫描/R3精确单姿态） | 可达（R2数值/R3解析） |','|---|---|---|---|']
 for key,modes in repeats.items():
  for mode,rr in modes.items():
   vals=['%.4f / %.4f'%(st.median(x[k] for x in rr),max(x[k] for x in rr)) for k in ['direct_s','seal_s','reach_s']]
   breakdown.append('| '+key+'/'+mode+' | '+' | '.join(vals)+' |')
 (HERE/'selection_breakdown.md').write_text('\n'.join(breakdown)+'\n')

 chain=[]
 for p in (ROOT/'outputs/layered-r3-chain').glob('*-timeline.json'):
  d=read(p);chain.append(dict(group=p.stem,stop=d['stop'],layers=d['layers'],moves=d['simulated_lift_moves'],remaining=d['remaining'],
   cases=[compact(p.parent/e['key']) for e in d['events']]))
 save(HERE/'continuous.json',chain)
 print('cases',len(rows),'r2/r3',sum(r['r2']['status']=='PLAN_READY' for r in rows),sum(r['r3']['status']=='PLAN_READY' for r in rows))
 print('regressions versus original R2',[r['key'] for r in rows if r['r2_original']['status']=='PLAN_READY' and r['r3']['status']!='PLAN_READY'])
 print('counts',{k:sum(r['r3']['counts'].get(k,0) for r in rows) for k in ['poses','screens','full','grid_scans','numeric_estimates','combinations','native_dispatched','ik_seed_replies','returned_ik_branches']})
 common=[r for r in rows if r['r2']['status']==r['r3']['status']=='PLAN_READY']
 if common:print('common',len(common),'medians',*[st.median(r[k]['total_s'] for r in common) for k in ['r2','r3']])
 print('repeat groups',len(repeats),'continuous',[(x['group'],len(x['cases']),sum(c['status']=='PLAN_READY' for c in x['cases'])) for x in chain])
if __name__=='__main__':main()
