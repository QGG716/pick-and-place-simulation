"""Read-only layered replay viewer. No device connections or planning."""
import sys,json,argparse,os
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('M710_MOVEIT_INSTALL_PREFIX',str(ROOT/'install/moveit-dev24'))
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'docs/evidence/20261219_layered'),str(ROOT/'tools')]
from replay import inputs,read
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton import layered_lift as ll,scene_gpu
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.ui import load_mapping,URDF,URDF_SHA
from unloading_sim.workbench.coordinates import Installation,CoordinateModel
import viewer_failure_paths as FP

def display_reports(folder):
 reports=[read(f) for f in folder.rglob('*layered-search.json')]
 direct=[r for r in reports if 'seal_batches' in r]
 return [max(direct,key=lambda r:len(r['candidates']))] if direct else reports

import tkinter as tk
from tkinter import ttk
p=argparse.ArgumentParser();p.add_argument('--capture',type=Path);p.add_argument('--case');p.add_argument('--group',default='layered-r4-verified');p.add_argument('--at-release',action='store_true');p.add_argument('--failure',type=int);args=p.parse_args()
config=ll.simulated_config(load(ROOT/'outputs/workbench/layered-r2.json'))
height=ll.LiftHeight(config,ROOT)
ins=Installation.load(config['execution']['installation']);model=CoordinateModel(URDF,URDF_SHA,ins.world_from_base,ins.tool)
planner=SinglePlanner(config,load_mapping(config['execution']['mapping']),Authority('eco65_single_carton_segment_v1'),model)
entries=[]
for mode,label in [('layered-r4-verified','第四轮单箱'),('layered-r4-chain','第四轮连续'),('layered-r3-verified','第三轮直接选姿'),('layered-r3-chain','第三轮连续'),('layered-r3-preset','第三轮静态诊断'),('layered-r2-verified','第二轮含横带补充'),('layered-r2-cap','第二轮最高位'),('layered-r2-belts','包络复用前对照'),('layered-r2-final','仅187旧诊断'),('layered-r2-chain','第二轮连续'),('layered-r2-preset','第二轮静态诊断'),('layered','第一轮'),('base','基线'),('preset','第一轮静态诊断'),('cap_demo','最高位截断示例')]:
 for path in sorted((ROOT/'outputs'/mode).glob('*/result.json')):
  d=read(path)
  status='待重观测' if d.get('refresh_required') else '通过' if d['status']=='PLAN_READY' else '未通过'
  frame=Path(d['task']).name[:8]
  entries.append((f"{label}  {d['key']}  {frame} 的 {d['target']} 号箱  {status}",path,d))
entries.sort(key=lambda e: (not (e[2]['key']==(args.case or '79ad42bb-0') and args.group in str(e[1])),e[0]))
root=tk.Tk();root.title('ECO65 第四轮抓放复核 · 2026-12-20 · 离线三维查看器');root.geometry('1580x1000')
ttk.Label(root,text='分层抓放离线对照 · 红：碰撞对象 · 紫：已拒抓姿 · 橙：升降仅记录项 · 青：释放点',font=('',12)).pack(fill='x')
bar=ttk.Frame(root);bar.pack(fill='x');choice=tk.StringVar(value=entries[0][0]);combo=ttk.Combobox(bar,textvariable=choice,values=[e[0] for e in entries],state='readonly',width=85);combo.pack(side='left')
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
 return out+state['extras']
scene_gpu.task_objects=objects

def details():
 w=tk.Toplevel(root);w.title('本轮审查与已知限制');w.geometry('1050x780');t=tk.Text(w,wrap='word',font=('Noto Sans CJK SC',11));t.pack(fill='both',expand=True)
 t.insert('end',(ROOT/'docs/evidence'/('20261220_layered_r4' if choice.get().startswith('第四轮') else '20261220_layered_r3' if choice.get().startswith('第三轮') else '20261220_layered')/'README.md').read_text()+'\n\n第一轮原始报告（历史口径）\n'+(ROOT/'docs/evidence/20261219_layered/README.md').read_text());t.configure(state='disabled')
ttk.Button(bar,text='审查说明',command=details).pack(side='left')

def comparisons():
 w=tk.Toplevel(root);w.title('成功案例：数量与耗时对照');w.geometry('1200x700')
 t=tk.Text(w,wrap='word',font=('Noto Sans CJK SC',11));t.pack(fill='both',expand=True)
 t.insert('end',(ROOT/'docs/evidence/20261220_layered/successful_comparison.md').read_text());t.configure(state='disabled')
ttk.Button(bar,text='第二轮耗时',command=comparisons).pack(side='left')
def third_round():
 w=tk.Toplevel(root);w.title('第三轮结果与重复测量');w.geometry('1400x850')
 t=tk.Text(w,wrap='word',font=('Noto Sans CJK SC',10));t.pack(fill='both',expand=True)
 for name in ['overview.md','cartons.md','quality.md','timing.md','selection_breakdown.md','README.md']:
  f=ROOT/'docs/evidence/20261220_layered_r3'/name
  if f.exists():t.insert('end',f.read_text()+'\n\n')
 t.configure(state='disabled')
ttk.Button(bar,text='第三轮对照',command=third_round).pack(side='left')

def timelines():
 w=tk.Toplevel(root);w.title('连续离线作业 · 每层准备与实际新轨迹终点');w.geometry('1420x620')
 ttk.Label(w,text='同层复用带高，下一箱沿用上一方案的模拟终点。第四轮换帧使用同一作业的历史观测。').pack(fill='x')
 columns=['组/目标','层','沿用','读数 mm','升降次数','准备 s','升降/停稳 s','规划 s / 预算 s','总周期估计 s','继承起点','结果']
 table=ttk.Treeview(w,columns=columns,show='headings',height=20)
 for c in columns:table.heading(c,text=c);table.column(c,width=115,anchor='center')
 table.column(columns[0],width=220);table.pack(fill='both',expand=True)
 rows={}
 def jump(event):
  item=table.identify_row(event.y)
  if item in rows:
   choice.set(rows[item]);show();w.destroy()
 table.bind('<Double-1>',jump)
 ttk.Label(w,text='双击一行可在三维场景中查看本次抓放或停止原因。').pack(fill='x')
 def n(d,k):return '—' if k not in d else f"{d[k]:.2f}"
 for f in sorted((ROOT/'outputs'/('layered-r4-chain' if choice.get().startswith('第四轮') else 'layered-r3-chain' if choice.get().startswith('第三轮') else 'layered-r2-chain')).glob('*-timeline.json')):
  data=read(f)
  for d in data['events']:
   layer=d.get('layer_preparation') or {}
   count=sum(e.get('kind')=='SIMULATED_MOVE' for e in d.get('board_events',[]))
   vals=[f"{Path(d['task']).name[:8]} · 箱 {d['target']}",layer.get('sequence','待复核' if d.get('refresh_required') else '上层'),layer.get('reuse','—'),f"{d.get('initial_mm','—')} → {d.get('request_mm','—')}",count,n(d,'preparation_s'),n(d,'lift_motion_virtual_s')+'/'+n(d,'settle_wait_virtual_s'),n(d,'motion_planning_s')+'/'+f"{d['budget']:.2f}",n(d,'serial_cycle_estimate_s'),'上一新终点' if d.get('chain_start_source') else '首帧记录','待重观测' if d.get('refresh_required') else d['status']]
   item=table.insert('',tk.END,values=vals)
   entry=next((label for label,folder,data in entries if folder.parent.parent==f.parent and data['key']==d['key']),None)
   if entry:rows[item]=entry
  if not data['events']:table.insert('',tk.END,values=[f.stem,'无合格目标'])
ttk.Button(bar,text='逐层时间线',command=timelines).pack(side='left')

def show(*_):
 _,path,d=next(e for e in entries if e[0]==choice.get());obs,scene,boxes,head=inputs(d)
 planpath=path.parent/'plan/complete-plan-NOT-EXECUTABLE.json';plan=plan_record.load(planpath) if planpath.exists() else None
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
 if d.get('chain_prediction'):
  taken=set(d['chain_prediction'].get('taken',[]));boxes=[b for b in boxes if b['id'] not in taken]
 views=[]
 if d['status']!='PLAN_READY':
  for report in (path.parent/'plan').rglob('*layered-search.json'):
   for v in FP.failure_views(report.parent,target['id'],scene.get('world',[])):
    record=read(report.parent/v['search']/v['files'][0])
    native_request=record['request'];v['world']=native_request.get('world')
    failure=record['result'].get('path_failure') or record['result'].get('failure') or {}
    v['hit_ids']=failure.get('pair',v['hit_ids']);views.append(v)
 views.sort(key=lambda v:v['kind']!='COLLISION')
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
                 folder.parent.parent.name=='layered-r4-chain' and row.get('refresh_required') and
                 read(Path(row['task'])/'observation.json')['observation_id']==obs['observation_id']}
  links=[(row['recorded_refresh'],row) for _,folder,row in entries if
         folder.parent.parent.name=='layered-r4-chain' and row.get('recorded_refresh') and
         row['recorded_refresh']['source'][:8] in source_frames]
  for link,row in links:
   if [d['target'],row['target']] in link['matched_indices'] and row['status']=='PLAN_READY':
    lines.append(f"同作业后续观测 {link['destination'][:8]} · 箱 {row['target']} · {row['seals']} 盘 · 完整通过。选择第四轮连续 {row['key']} 查看。")
    break
 if chosen_failure:lines.insert(1,chosen_failure['text']+'；这条记录被拒绝，未下发。')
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
   lines.append(f"本次搜索：具体抓姿 {len(rd['candidates'])}/3；网格 {rd['grid_scans']}；数值可达估计 {rd['numerical_reach_estimates']}；密封批次 {rd['seal_batches']}；完整派发 {len(rd['planning_order'])}；共享点 {len(rd['points'])}；组合 {len(rd.get('release_combinations',[]))}；选姿 {rd['times']['direct']+rd['times']['seal']:.3f}s / 预检 {rd['times']['precheck']:.3f}s / 完整规划 {rd['times']['full']:.3f}s")
   lines.extend(f"姿态 {r['index']+1} {r['face']}：预计 {r['anticipated_seals']} / 精确 {r['seals']} 盘，真空未测；{r.get('result',r['screen'])}；{r['basis']}" for r in rd['candidates'])
   state['caption'].append(f"实际抓姿 {len(rd['candidates'])}/3 · 网格0 / 数值估计0 · 完整派发 {len(rd['planning_order'])} · 未生成名额 {3-len(rd['candidates'])}")
   slots=[('front',i) for i in range(3)] if d.get('height',{}).get('layer')=='UPPER' else [('top',0),('top',1),('front',2)]
   for face,slot in slots:
    if not any(r['face']==face and r['slot']==slot for r in rd['candidates']):
     lines.append(f"{face} 后备 {slot+1}："+('区间为空或重复，未检查具体姿态' if [face,slot] in rd['slots'] else '尚未生成；密封、逆解、派发均为0'))
 direct_lines=lines[direct_start:];lines=lines[:direct_start];lines[1:1]=direct_lines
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
combo.bind('<<ComboboxSelected>>',show);ph.bind('<<ComboboxSelected>>',show);failure_combo.bind('<<ComboboxSelected>>',show)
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
