"""Read-only layered replay viewer. No device connections or planning."""
import sys,json,argparse,os
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('M710_MOVEIT_INSTALL_PREFIX',str(ROOT/'install/moveit-dev24'))
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'docs/evidence/20261220_layered_r3'),str(ROOT/'tools')]
from replay import inputs,read
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton import layered_lift as ll,scene_gpu
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.ui import load_mapping,URDF,URDF_SHA
from unloading_sim.workbench.coordinates import Installation,CoordinateModel
import viewer_failure_paths as FP
import layered_review_records as review
import time

def display_reports(folder):
 reports=[read(f) for f in folder.rglob('*layered-search.json')]
 direct=[r for r in reports if 'seal_batches' in r]
 return [max(direct,key=lambda r:len(r['candidates']))] if direct else reports

import tkinter as tk
from tkinter import ttk
p=argparse.ArgumentParser();p.add_argument('--root',type=Path);p.add_argument('--sequence');p.add_argument('--capture',type=Path);p.add_argument('--case');p.add_argument('--group',choices=['layered-r4-verified'],default='layered-r4-verified');p.add_argument('--at-release',action='store_true');p.add_argument('--failure',type=int);args=p.parse_args()
variant='layered-r6.json' if args.root and (args.root/'blind').exists() else 'layered-r5.json' if args.root else 'layered-r2.json'
config=ll.simulated_config(load(ROOT/'outputs/workbench'/variant))
height=ll.LiftHeight(config,ROOT)
ins=Installation.load(config['execution']['installation']);model=CoordinateModel(URDF,URDF_SHA,ins.world_from_base,ins.tool)
planner=SinglePlanner(config,load_mapping(config['execution']['mapping']),Authority('eco65_single_carton_segment_v1'),model)
collections=review.groups(args.root,ROOT/'outputs'/args.group)
if not collections:p.error('找不到离线回放结果')
entries=[]
groups={}
previous={}
for label,files in collections.items():
 rows=groups[label]=[]
 last=None
 for path in files:
  d=read(path)
  status='待重观测' if d.get('refresh_required') else '通过' if d['status']=='PLAN_READY' else '未通过'
  frame=Path(d['task']).name[:8]
  item=(f"{label}  {d['key']}  {frame} 的 {d['target']} 号箱  {status}",path,d)
  rows.append(item);entries.append(item)
  if last and last.get('executed'):previous[path]=last
  last=d.get('link')
main=next(iter(groups.values()))
selected=next((name for name,rows in groups.items() if (not args.sequence or args.sequence in name)
               and (not args.case or any(e[2]['key']==args.case for e in rows))),None)
if selected is None:p.error('未找到所选箱或组')
start=next((e for e in groups[selected] if e[2]['key']==(args.case or '79ad42bb-0')),groups[selected][0])
root=tk.Tk();root.title('ECO65 分层抓放复核 · 2026-12-20 · 离线三维查看器');root.geometry('1580x1000')
passed=sum(d['status']=='PLAN_READY' for _,_,d in main)
ttk.Label(root,text=f'单箱对照 {len(main)} 箱 · 通过 {passed} · 未通过 {len(main)-passed} · 连续记录单独计数 · 离线模拟',font=('',12)).pack(fill='x')
bar=ttk.Frame(root);bar.pack(fill='x')
group=tk.StringVar(value=selected)
group_selector=ttk.Combobox(bar,textvariable=group,values=list(groups),state='readonly',width=21)
group_selector.pack(side='left')
choice=tk.StringVar(value=start[0])
combo=ttk.Combobox(bar,textvariable=choice,values=[e[0] for e in groups[selected]],state='readonly',width=65)
combo.pack(side='left')
phase=tk.StringVar(value='起始高度');ph=ttk.Combobox(bar,textvariable=phase,values=['起始高度','目标高度'],state='readonly',width=14);ph.pack(side='left')
failure_bar=ttk.Frame(root);failure_bar.pack(fill='x')
ttk.Label(failure_bar,text='失败线路（曾被拒绝，未下发）').pack(side='left')
failure_choice=tk.StringVar(value='观测/升降结果')
failure_combo=ttk.Combobox(failure_bar,textvariable=failure_choice,state='readonly',width=110);failure_combo.pack(side='left')
diagnosis=tk.StringVar()
diagnosis_line=ttk.Label(root,textvariable=diagnosis,font=('Noto Sans CJK SC',13,'bold'),wraplength=1540)
diagnosis_line.pack(fill='x')
text=tk.Text(root,height=11,wrap='word',font=('Noto Sans CJK SC',10));text.pack(fill='x')
state={'view':None,'extras':[],'hits':set()}
orig=scene_gpu.task_objects
def objects(manager,hide=None):
 out=[]
 for obj in orig(manager,hide):
  if obj[0] in state['hits']:obj=(*obj[:4],(1,.08,.08,.30))
  out.append(obj)
 drop=state.get('drop')
 if drop:
  motion=state['view'].motion if state['view'] else None
  entry=motion.timeline.entry(motion.t) if motion and motion.timeline else None
  if not entry or entry['stage'] in ('approach','contact'):
   out.append((drop['id'],'上一箱落箱包络',np.array(drop['pose']),np.array(drop['size'])/2,(.16,.65,1.,.45)))
 return out+state['extras']
scene_gpu.task_objects=objects

def details():
 w=tk.Toplevel(root);w.title('本轮审查与已知限制');w.geometry('1050x780');t=tk.Text(w,wrap='word',font=('Noto Sans CJK SC',11));t.pack(fill='both',expand=True)
 t.insert('end',(ROOT/'docs/evidence'/('20261220_layered_r6' if variant=='layered-r6.json' else '20261220_layered_r5' if args.root else '20261220_layered_r4')/'README.md').read_text());t.configure(state='disabled')
ttk.Button(bar,text='本轮说明',command=details).pack(side='left')

def overview():
 w=tk.Toplevel(root);w.title('本轮 22 箱总览');w.geometry('1180x720')
 ttk.Label(w,text='双击一行查看对应三维场景。绿色为完整通过，橙色为待重观测，红色为规划未通过。').pack(fill='x')
 columns=['箱子','结果','吸法','附着盘数','释放位置','运动规划秒','原因']
 table=ttk.Treeview(w,columns=columns,show='headings',height=22)
 for c in columns:table.heading(c,text=c);table.column(c,width=115,anchor='center')
 table.column('箱子',width=150);table.column('原因',width=370)
 table.pack(fill='both',expand=True)
 for name,color in [('pass','#087248'),('refresh','#b45309'),('fail','#b42318')]:table.tag_configure(name,foreground=color)
 rows={}
 for label,path,d in main:
  ok=d['status']=='PLAN_READY'; refresh=bool(d.get('refresh_required'))
  receiver=(d.get('chosen') or {}).get('receiver')
  reason='完整抓放和空返通过' if ok else '箱底包络占用释放余量，需要重观测' if refresh else d.get('error','未通过')[:65]
  seconds=d.get('motion_planning_s')
  item=table.insert('',tk.END,values=[d['key'],'通过' if ok else '待重观测' if refresh else '未通过',
      {'top':'顶吸','front':'正吸'}.get(d.get('grip'),'—'),d.get('seals','—'),
      '横带 '+receiver.split('_')[-1] if receiver else '纵带' if ok else '—',
      f'{seconds:.2f}' if seconds is not None else '—',reason],tags=['pass' if ok else 'refresh' if refresh else 'fail'])
  rows[item]=label
 def jump(event):
  item=table.identify_row(event.y)
  if item in rows:group.set(next(iter(groups)));select_group();choice.set(rows[item]);show();w.destroy()
 table.bind('<Double-1>',jump)
ttk.Button(bar,text='22 箱总览',command=overview).pack(side='left')

def show(*_):
 _,path,d=next(e for e in entries if e[0]==choice.get());obs,scene,boxes,head=inputs(d)
 planpath=path.parent/'plan/complete-plan-NOT-EXECUTABLE.json';plan=plan_record.load(planpath) if planpath.exists() else None
 plan=review.executed(plan,d)
 state['drop']=((previous.get(path) or {}).get('condition',{}).get('previous_drop',{})).get('object')
 notes=review.annotations(d,previous.get(path))
 mm=d.get('request_mm') if phase.get()=='目标高度' else d.get('initial_mm')
 if plan is not None or d.get('simulated_state'):liftstate=d.get('simulated_state') or d.get('frozen_lift');mm=None
 else:liftstate=height.canonical(mm) if mm is not None else d.get('frozen_lift')
 if liftstate is None:liftstate=height.canonical(300)
 extras=[];hits=set();shown_record=set()
 reason='完整抓放与返回通过（离线）'
 if d['status']!='PLAN_READY':
  error=d.get('error','')
  if d.get('refresh_required')=='HIDDEN_TOP':
   reason='上方箱已取走，旧画面只测到正面。等待新画面确认顶面，本帧没有尝试抓取。'
  elif d.get('refresh_required')=='BOTTOM_ENVELOPE':
   m=d['release_margins'][0]
   reason=f"需要重测箱底。包络向下多出 {m['bottom_extension_m']*1000:.1f} mm，加上带高误差和碰撞间隙后，50 mm 落差还缺 {-m['remaining_m']*1000:.1f} mm。"
  elif 'LAYER_BOTTOM_UNMEASURED_SINGLE_TOP_FACE' in error:
   reason='下一层仅测到箱顶，无法确定箱底和横带高度。需重新观测，本次未升降、未抓取。'
  elif 'SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION' in error:
   reason='脱垛时持箱与支撑包络重叠。升降准备已经通过。'
  elif 'SWEEP_' in error:
   event=next((e for e in d.get('board_events',[]) if (e.get('status') or '').startswith('SWEEP_')), {})
   pair=event.get('pair') or (event.get('robot_hit') or {}).get('pair') or []
   names=[('剪叉内部包络' if x=='lift_interior_envelope' else '下层支撑包络' if x.startswith('rgbd_resting_support_') else '升降布局件 '+x if x.startswith('layout_part_') else FP.object_name(x,{o['id']:o for o in scene['world']})) for x in pair]
   reason='停在升降准备：'+' 与 '.join(names)+' 冲突；尚未开始抓取。橙色187/横带已只记录，红色才是本次否决对象。'
  elif error.startswith('PlanningBudgetExhausted:'):
   reason=f"运动规划预算 {d['budget']:.0f} 秒用完；不是已证明不可达。失败线路仅显示搜索中被拒绝的尝试。"
  else:reason='本轮候选用尽，未证明整箱无解；下方显示一条被拒绝线路，其他原因可切换查看。'
 if d['status']=='PLAN_READY' and d.get('chosen'):
  goal=d['chosen']; belt=goal.get('receiver')
  direction='顶吸朝下' if d.get('grip')=='top' else '正吸 · 吸盘板平行 YZ' if belt else '正吸 · 放箱时朝下'
  receipt=('横带 '+belt.split('_')[-1]) if belt else '纵带'
  reason=f"{direction} → {receipt} · {d['seals']} 盘 · 抓放与返回全部通过（离线）"
  if any(stage=='withdraw' for stage,_ in d['stages']):reason+=' · 松开后沿箱面法向退离'
 if d.get('recorded_refresh'):
  link=d['recorded_refresh']
  reason+=f"  换帧 {link['source'][:8]} → {link['destination'][:8]}，旧→新编号 {link['matched_indices']}"
 diagnosis_line.configure(foreground='#087248' if d['status']=='PLAN_READY' else '#b45309' if d.get('refresh_required') else '#b42318')
 if (d.get('link') or {}).get('route')=='DIRECT' and d['link'].get('executed'):
  reason=reason.replace('抓放与返回全部通过','抓放通过，已直达下一箱')
 if notes:reason+=' · '+notes[0]
 diagnosis.set(reason)

 for event in d.get('board_events',[]):
  for finding in event.get('record_only',[]):
   if finding['pair'][0] in shown_record:continue
   lo,hi=finding['h_interval_m']
   for b in height.mechanism.boxes(lo,hi):
    if b['id']==finding['pair'][0] and b['id'] not in shown_record:
     shown_record.add(b['id'])
     extras.append(('record187_'+str(len(extras)),finding['pair'][0]+' 升降仅记录',height.T_base_cad@np.array(b['pose']),np.array(b['size'])/2,(1,.6,.05,.12)))
  if event.get('pair'):
   hits.update(event['pair']);lo,hi=event['h_interval_m']
   for b in height.mechanism.boxes(lo,hi):
    if b['id']==event['pair'][0]:extras.append(('sweep_'+b['id'],'升降扫掠包络',height.T_base_cad@np.array(b['pose']),np.array(b['size'])/2,(1,.08,.08,.12)))
   for b in height.mechanism.boxes(liftstate['h_m']):
    if b['id']==event['pair'][0]:extras.append(('hit_'+b['id'],b['id']+' 实际拒绝',height.T_base_cad@np.array(b['pose']),np.array(b['size'])/2,(1,.08,.08,.18)))
 for i,pt in enumerate(d.get('points',d.get('proposed_points',[]))):
  b=pt['receiver'];z=b['top_z_m'] if b else config['release_pose']['start_height_m'];
  if b and 'points' not in d:z=(d.get('receivers',{}).get(b['id'],{}).get('target_m') or z)
  T=np.eye(4);T[:3,3]=[*pt['xy'],z];extras.append((f'point{i}',f'释放候选{i+1}',T,np.array([.009]*3),(0,1,1,1)))
 for report in display_reports(path.parent/'plan'):
  for r in report['candidates']:
   reach=(r['placement'].get('placement') or {}).get('reach_estimate') or {}
   good=reach.get('status')=='EXPECTED_REACHABLE'
   extras.append((f"candidate{r['index']}",f"候选{r['index']+1}·{r['seals']}盘",np.array(r['tcp']),np.array([.012,.012,.003]),(.2,1,.4,.9) if good or r.get('result')=='FULL_PLAN_PASSED' else (.9,.1,.9,.9) if r.get('result') in ('SEAL_REJECTED','FULL_PLAN_FAILED') or r.get('screen')=='REJECTED' else (1,.85,.1,.9)))
   if good:extras.append((f"pre{r['index']}",'预计可达预接触点',model.tcp(reach['approach_q']),np.array([.008]*3),(.3,.7,1,.8)))
 if d['status']!='PLAN_READY' and 'SWEEP_' not in d.get('error',''):
  records=[read(f) for f in (path.parent/'plan').rglob('*layered-search.json')]
  direct=[r for r in records if 'seal_batches' in r]
  if direct:
   rd=max(direct,key=lambda r:len(r['candidates']))
   detail=[]
   for c in rd['candidates']:
    why={'approach_IK_NOT_FOUND':'接近逆解未找到','FULL_PLAN_FAILED':'完整路径未通过','SEAL_REJECTED':'密封或接触检查未过','FULL_PLAN_PASSED':'完整通过'}.get(c.get('screen_reason') or c.get('result'),'尚无完整结果')
    detail.append(f"{dict(top='顶吸',front='正吸')[c['face']]}{c['slot']+1} {c['seals']}盘：{why}")
   reason+=' '+ '；'.join(detail)
   diagnosis.set(reason)
 state.update(extras=extras,hits=hits,caption=[choice.get(), '离线冻结场景 · 物理验收 NOT_RUN', '红：实际否决对象 · 橙：仅记录升降包络 · 青：释放点'])
 if d['status']!='PLAN_READY':state['caption'][2]=reason
 if (d.get('simulation') or {}).get('gap_m') is not None:
  state['caption'][2]=f"模拟箱底到带面 {d['simulation']['gap_m']*1000:.2f} mm · 当前板卡读数 {d.get('simulated_state',{}).get('reading_m',0)*1000:.0f} mm"
 target=next(b for b in boxes if b['detection_index']==d['target'])
 native=path.parent/'plan'/('native-scene-'+target['id']+'.json')
 if d.get('refresh_required') or 'LAYER_BOTTOM_UNMEASURED_SINGLE_TOP_FACE' in d.get('error',''):
  # Draw the specific carton whose old geometry cannot support a decision.
  observed=target['measured_box']
  extras.append(('pending_top','待重测顶面' if d.get('refresh_required')=='HIDDEN_TOP' else '待重测底面',
                 np.array(observed['pose']),np.array(observed['size_m'])/2+.003,(1,.2,.05,.48)))
 if native.exists():
  scene=read(native)
 if state['drop']:
  scene=dict(scene,world=[o for o in scene['world'] if o['id']!=state['drop']['id']])
 if d.get('chain_prediction') or d.get('taken_before'):
  taken=set(d.get('taken_before',d.get('chain_prediction',{}).get('taken',[])));boxes=[b for b in boxes if b['id'] not in taken]
 views=[]
 if d['status']!='PLAN_READY':
  for report in (path.parent/'plan').rglob('*layered-search.json'):
   for v in FP.failure_views(report.parent,target['id'],scene.get('world',[])):
    record=read(report.parent/v['search']/v['files'][0])
    native_request=record['request'];v['world']=native_request.get('world')
    failure=record['result'].get('path_failure') or record['result'].get('failure') or {}
    v['hit_ids']=failure.get('pair',v['hit_ids']);views.append(v)
 views.sort(key=lambda v:v['kind']!='COLLISION')
 # A support rejection has a support ID and a contact state, but no generic
 # pair. Show the earliest recorded failing edge of each complete probe path.
 support=[]
 for hit in review.support_failures(path.parent/'plan',target['id']):
  folder=path.parent/'plan'/hit['search']
  rec=read(folder/hit['file'])
  q=rec['request']
  detail=rec['result']['path_failure']
  title='脱垛段 · 持箱与下层支撑包络重叠'
  progress=FP._progress(folder,q,detail)
  support.append(dict(kind='COLLISION',stage='detach',target=target['id'],attachment=q.get('attachment'),
      hit_ids=[hit['support']],world=q.get('world'),path=FP._until_failure(folder,q,detail),
      label=f"{title} · {hit['profile']} · 抓姿索引 {hit['search'].rsplit('-',1)[-1]}",
      text=f"{title} · 检查路径 {progress:.2%} 处，采样边位置 {hit['index']:g}"))
 views=support+views
 labels=['观测/升降结果']+[f"{i+1}. {v['label']}" for i,v in enumerate(views)]
 failure_combo.configure(values=labels)
 if state.get('selected_path')!=path:
  failure_choice.set(labels[args.failure] if args.failure is not None and args.failure<len(labels) else labels[1] if views and not d.get('error','').startswith('PlanningBudgetExhausted:') else labels[0])
  state['selected_path']=path
 if failure_choice.get() not in labels:failure_choice.set(labels[0])
 chosen_failure=None
 if failure_choice.get()!=labels[0]:
  chosen_failure=views[labels.index(failure_choice.get())-1]
  plan=FP.failure_plan(chosen_failure,model)
  if chosen_failure.get('world') is not None:
   scene=dict(scene,world=chosen_failure['world'])
   existing={o['id'] for o in scene['world']}
   boxes=[b for b in boxes if b['id'] not in existing]
  hits.update(chosen_failure['hit_ids'])
  state['caption']=[choice.get(),'被拒绝轨迹 · 仅显示，未下发 · 物理验收 NOT_RUN',chosen_failure['text']]
  diagnosis.set(reason+'\n当前线路：'+chosen_failure['text'])
  for part in height.mechanism.boxes(liftstate['h_m']):
   if 'site_layout_'+part['id'] in hits:
    extras.append(('hit_native_'+part['id'],'实际拒绝布局件',height.T_base_cad@np.array(part['pose']),np.array(part['size'])/2,(1,.08,.08,.35)))
 manager=NS(plan=plan,reset=None,scene=scene,boxes=boxes,cycle=None,phase='PLAN_READY' if plan else 'NO_PLAN',observation=NS(q_start=np.array(plan['q_start'] if chosen_failure else d['q_start'])),vacuum=NS(holding=False),lift_display_state=lambda:liftstate)
 lines=[choice.get(),f"目标箱 {d['target']} · 起始读数 {d.get('initial_mm')} mm → 请求 {d.get('request_mm')} mm · {d.get('error','完整路径通过，物理验收未运行')}", '有完整计划时显示实际模拟到位高度，可用下方播放条回放。失败记录可切换起始与目标高度，目标位置仅作示意。']
 if d.get('refresh_required') or 'LAYER_BOTTOM_UNMEASURED_SINGLE_TOP_FACE' in d.get('error',''):
  lines=[choice.get(),reason,'橙红色标出待重测的箱子。此帧未发出升降或抓放请求。']
  if d.get('release_margins'):
   margin=d['release_margins'][0]
   lines.append(f"保留落差 50 mm · 带高误差 {margin['uncertainty_m']*1000:.1f} mm · 碰撞间隙 {margin['clearance_m']*1000:.1f} mm")
  source_frames={Path(row['task']).name[:8] for _,folder,row in entries if
                 folder.parent.parent.name in ('linked','layered-r4-chain') and row.get('refresh_required') and
                 read(Path(row['task'])/'observation.json')['observation_id']==obs['observation_id']}
  links=[(row['recorded_refresh'],row) for _,folder,row in entries if
         folder.parent.parent.name in ('linked','layered-r4-chain') and row.get('recorded_refresh') and
         row['recorded_refresh']['source'][:8] in source_frames]
  for link,row in links:
   if [d['target'],row['target']] in link['matched_indices'] and row['status']=='PLAN_READY':
    lines.append(f"同作业后续观测 {link['destination'][:8]} · 箱 {row['target']} · {row['seals']} 盘 · 完整通过。选择同层衔接 {row['key']} 查看。")
    break
 if chosen_failure:
  lines[1]=f"目标箱 {d['target']} · 起始读数 {d.get('initial_mm')} mm → 请求 {d.get('request_mm')} mm"
  lines.insert(1,chosen_failure['text']+'。这条记录被拒绝，未下发。')
 if d.get('counterfactual'):lines.insert(1,'独立假设诊断：预设到位或修改模拟上限，不能证明从现场起点升降可行。')
 for ev in d.get('board_events',[]):
  if ev.get('pair'):lines.append('升降拒绝对象 '+ ' 与 '.join(ev['pair']))
 for k,b in d.get('receivers',{}).items():
  target_z=f"{b['target_m']*1000:.1f} mm" if b['target_m'] is not None else '无'
  status='已取最高位' if b['status']=='CAPPED_AT_MAXIMUM' else b['status']
  lines.append(f"横带 {k.split('_')[-1]} · 请求带面 {b['requested_m']*1000:.1f} mm · 目标 {target_z} · {status}")
 lp=d.get('layer_preparation')
 if lp:lines.append(f"层 {lp['sequence']} · 共用箱底 {lp['bottom_m']*1000:.1f} mm · 沿用带高 {lp['reuse']}")
 def seconds(x):return '—' if x is None else f'{x:.2f} s'
 lines.append(f"准备 {seconds(d.get('preparation_s'))} · 运动规划 {seconds(d.get('motion_planning_s'))} · 原预算 {seconds(d.get('motion_budget_s',d.get('budget')))}")
 for ev in d.get('board_events',[]):
  if ev.get('record_only'):
   stack=sum(f.get('policy')=='LIFT_STACK' for f in ev['record_only'])
   lines.append(f"升降仅记录 {len(ev['record_only'])} 对，其中剪叉与箱堆 {stack} 对。抓放过程仍检查碰撞。")
 for report in display_reports(path.parent/'plan'):
  for r in report['candidates']:
   placement=(r['placement'].get('placement') or {})
   reach=placement.get('reach_estimate') or {}
   lines.append(f"候选 {r['index']+1} · {r['face']} · {r['seals']} 盘 · TCP半径 {placement.get('tcp_from_j1_axis_m',0)*1000:.1f} mm · {reach.get('status','首选/无估计')} · {r['screen']}")
 if d.get('feedback'):lines.append(f"反馈 {((d.get('feedback') or {}).get('reading_m',0)*1000):.1f} mm · 有效行程 {(d.get('limits') or {}).get('board_mm')} mm · 假板升降 {d.get('lift_motion_virtual_s','—')} s · 停稳等待 {d.get('settle_wait_virtual_s','—')} s")
 direct_start=len(lines)
 for rd in display_reports(path.parent/'plan'):
  if 'seal_batches' in rd:
   cap=2 if (d.get('layered_configuration') or {}).get('compact_candidates') else 3
   actual=len(rd.get('used_points',[])) if 'events' in rd else len(rd['points'])
   lines.append(f"抓姿 {len(rd['candidates'])}/{cap} · 密封批次 {rd['seal_batches']} · 完整派发 {len(rd['planning_order'])} · 释放点 {actual} · 组合 {len(rd.get('release_combinations',[]))} · 选姿 {rd['times']['direct']+rd['times']['seal']:.3f}s / 预检 {rd['times']['precheck']:.3f}s / 完整规划 {rd['times']['full']:.3f}s")
   lines.extend(f"姿态 {r['index']+1} {r['face']}：预计 {r['anticipated_seals']} / 精确 {r['seals']} 盘，真空未测；{r.get('result',r['screen'])}；{r['basis']}" for r in rd['candidates'])
   state['caption'].append(f"实际抓姿 {len(rd['candidates'])}/{cap} · 完整派发 {len(rd['planning_order'])} · 未生成名额 {cap-len(rd['candidates'])}")
   slots=[('front',i) for i in range(cap)] if d.get('height',{}).get('layer')=='UPPER' else [('top',0),('top',1),('front',2)]
   for face,slot in slots:
    if not any(r['face']==face and r['slot']==slot for r in rd['candidates']):
     if face=='front' and slot==2 and cap==2:
      if len(rd['candidates'])<cap:
       lines.append('正吸补位 · 仅在顶吸名额未用完且正面可靠时可用')
     else:
      name='顶吸' if face=='top' else '正吸'
      lines.append(f"{name} {slot+1} · "+('区间为空或重复，未检查具体姿态' if [face,slot] in rd['slots'] else '尚未生成'))
 direct_lines=lines[direct_start:];lines=lines[:direct_start];lines[1:1]=direct_lines
 lines[1:1]=notes
 if any(x.get('diagnostic_sampling')=='NOT_SAMPLED' for e in d.get('board_events',[]) for x in e.get('record_only',[])+e.get('record_only_robot_findings',[])):
  lines.insert(1,'升降已检查完整区间，额外三点诊断未采样。')
 lines.append('绿：旧版运动学见证或完整通过；紫：已拒绝抓姿；红：碰撞对象；黄：实际尝试；蓝：旧版预接触见证。冻结画面、假板卡、接收区清空均为仿真假设。')
 text.configure(state='normal');text.delete('1.0','end');text.insert('end','\n'.join(lines));text.configure(state='disabled')
 if state['view'] is None:
  view=scene_gpu.make_scene_view(root,config=config,planner=planner,model=model,manager=manager,backend=NS(joint=None),standalone=True);view.pack(fill='both',expand=True);view.load();state['view']=view
  old_inset=view._suction_inset
  # The inset shows the recorded contact geometry. Comparing a transfer pose
  # with the original stack face would suggest a fictitious penetration.
  view._suction_inset=lambda img,suction:old_inset(img,dict(suction,live=None) if suction else None)
  old_overlay=view._overlay
  def overlay(img,q,source):
   old_overlay(img,q,source)
   y=img.height-(42+21*len(state['caption']))
   for line in state['caption']:
    scene_gpu._put(img,line,14,(255,224,140),(16,y));y+=21
  view._overlay=overlay
 else:
  view=state['view'];view.manager=manager
  if hasattr(view,'_args'):view._args['manager']=manager
  view.follow_lift()
 view.camera.lookat[:]=[-.3,-.12,.1];view.camera.distance=2.15;view.camera.azimuth=115.;view.camera.elevation=-25.
 if chosen_failure:
  view.motion.sync(manager)
  if view.motion.timeline is not None:view.motion.seek(view.motion.timeline.total)
def select_group(*_):
 state['sequence']=False
 rows=groups[group.get()]
 combo.configure(values=[e[0] for e in rows])
 choice.set(rows[0][0]);show()
def select_one(*_):
 state['sequence']=False
 show()
def play_entry(i):
 rows=groups[group.get()]
 if i>=len(rows):
  state['sequence']=False
  return
 state.update(sequence=True,index=i)
 choice.set(rows[i][0]);show()
 view=state['view']
 view.motion.sync(view.manager)
 if rows[i][2]['status']=='PLAN_READY' and view.motion.timeline:
  state['until']=None
  view.play_plan()
 else:
  state['until']=time.monotonic()+2.
def toggle_sequence():
 if state.get('sequence'):
  state['sequence']=False
  state['view'].motion.pause()
 else:play_entry(0)
ttk.Button(bar,text='整组播放 / 停止',command=toggle_sequence).pack(side='left')
group_selector.bind('<<ComboboxSelected>>',select_group)
combo.bind('<<ComboboxSelected>>',select_one);ph.bind('<<ComboboxSelected>>',select_one);failure_combo.bind('<<ComboboxSelected>>',select_one)
show()
def tick():
 view=state['view']
 if not view.layout_note.startswith('离线模拟'):view.layout_note='离线模拟 · 实物验收未运行 · '+view.layout_note
 if args.at_release and not state.get('initial_release_shown') and getattr(view,'renderer',None) is not None:
  view.motion.sync(view.manager)
  if view.motion.timeline is not None:
   entry=next((e for e in view.motion.timeline.entries if e['kind']=='release'),None)
   if entry is not None:view.motion.seek((entry['t0']+entry['t1'])/2)
   state['initial_release_shown']=True
 if state.get('sequence'):
  until=state['until']
  if ((until is not None and time.monotonic()>=until) or
      (until is None and view.motion.timeline and view.motion.t>=view.motion.timeline.total)):
   play_entry(state['index']+1)
 view.refresh();root.after(200,tick)
tick()
if args.capture:
 def capture():
  v=state['view']
  if getattr(v,'display',None) is None or getattr(v,'renderer',None) is None:root.after(500,capture);return
  if args.at_release and not state.get('capture_seeked'):
   v.motion.sync(v.manager)
   if v.motion.timeline is None:raise ValueError('CAPTURE_REQUIRES_PLAN')
   entry=next(e for e in v.motion.timeline.entries if e['kind']=='release')
   v.motion.seek((entry['t0']+entry['t1'])/2);state['capture_seeked']=True
   v.refresh();root.after(1000,capture);return
  from PIL import ImageGrab
  root.update()
  x,y=root.winfo_rootx(),root.winfo_rooty()
  try:ImageGrab.grab(bbox=(x,y,x+root.winfo_width(),y+root.winfo_height())).save(args.capture)
  except OSError:
   from PIL import ImageTk
   ImageTk.getimage(v.photo).save(args.capture)
  root.destroy()
 root.after(5000,capture)
root.mainloop()
