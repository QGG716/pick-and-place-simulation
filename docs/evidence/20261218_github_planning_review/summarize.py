"""Summarize offline, non-executable planning on the eight matched tasks plus the previous gate rejection."""
from pathlib import Path as P
import hashlib,json,statistics,sys
D=P(__file__).resolve().parent
def read(p):return json.loads(p.read_text())
old=read(D/'../../docs/evidence/20261217_field_planning_latency/breakdown.json')
prev={r['task']:r for j in old['jobs'][1:] for r in j['rounds'] if r.get('status')=='PLAN_READY'}
def timespan(events,name):
 rows=[i for i in events if i['name']==name]
 if not rows:return 0
 return round(max(i['start_monotonic_s']+i['duration_s'] for i in rows)-min(i['start_monotonic_s'] for i in rows),4)
def digest(directory,segment):
 table=segment['package']['prepared']['points']['$table']
 out={}
 for col in ('t','q','v','a'):
  data=table['columns'][col]
  sha=hashlib.sha256((directory/data['file']).read_bytes()).hexdigest()
  assert sha==data['sha256']
  out[col]=sha
 return out
def detail(directory):
 meta=read(directory/'result.json')
 p=directory/'plan'
 report=read(p/'replay-report.json')
 field=P(report['record'])
 assert report['source_record_unchanged'] and report['frozen_scene'] and report['hardware_execution']=='NOT_RUN' and report['permits_issued']==0
 assert report['source_commit'].startswith('eec482ed') and meta['permits_invalidated_before_return']
 t=meta['task']
 original=prev.get(t,{})
 e=read(p/'timing-replay.json')['events']
 plan=read(p/'complete-plan-NOT-EXECUTABLE.json')['plan']
 assert plan['full_path_validated'] and len(plan['segments'])==4
 oldplan=read(field/'complete-plan.json')['plan'] if original else None
 oldpaths={s['stage']:digest(field,s) for s in oldplan['segments']} if oldplan else {}
 newpaths={s['stage']:digest(p,s) for s in plan['segments']}
 diffs=[stage for stage in newpaths if newpaths[stage]!=oldpaths.get(stage)] if oldplan else None
 audits={}
 for s in plan['segments']:
  x=s['package']['evidence']['collision_result']
  assert x['native_valid'] and x['legacy_intersection_valid'] and x.get('failure') is None and x.get('path_failure') is None
  audits[s['stage']]=dict(wall_s=round(x['wall_s'],4),probe_states=x['probe_states'],passed=True)
 ranking=read(next(p.glob('*-ranking-inputs.json')))
 top=next(p.glob('*-top-grip-screening.json'),None)
 inherited=read(next(p.glob('*-inherited.json')))
 approach=list(p.glob('*-carton-*/approach-line*native.json'))+list(p.glob('*-carton-*/approach-via*native.json'))
 n_native=0;pairlist=0;native_yes=0
 for f in p.glob('*-carton-*/*-native.json'):
  if b'allowed_pairs' not in f.read_bytes():continue
  data=read(f)
  rq=data.get('request',{})
  if 'allowed_pairs' in rq:pairlist+=1
  if rq.get('allowed_pairs_source')=='NATIVE_FROM_SPEC':
   n_native+=1
   if ((data.get('result') or {}).get('allowed_pairs_native') or {}).get('source')=='NATIVE_FROM_SPEC': native_yes+=1
 checks={}
 for f in p.glob('*carton-*-'+str(plan['candidate_index'])+'/detach*sent-check.json'):
  a=read(f)
  checks[f.name]=dict(wall_s=a.get('wall_s'),valid=a.get('native_valid'))
 return dict(task=t,grip=original.get('grip','top'),source=directory.relative_to(D).as_posix(),start=meta['start'],config_sha256=meta['config_sha'],other_replays_at_start=meta['other_replays_at_start'],field_s=original.get('planning_s'),ready_s=meta['entry_to_plan_ready_s'],prior_candidate=original.get('winner'),candidate=plan['candidate_index'],different_sent_segments=diffs,validated=True,post_ready_record=read(p/'record-only-audits.json')['status'],prior_count=original.get('candidates'),candidate_count=len(read(next(p.glob('*-candidates.json')))),evaluated=len(ranking['evaluated']),screen_counts=read(top)['counts'] if top else {},history=inherited['status'],history_matches=len(inherited['matched']),approach_records=len(approach),native_spec_requests=n_native,full_pairs_in_request=pairlist,confirmed_spec_responses=native_yes,spans_s={n:timespan(e,n) for n in ['search.contact_candidates','search.screen_candidate','search.ranking_inputs','search.pipelined_candidates','main.verify_candidate','search.release_region_point']},audits=audits,winner_detach_checks=checks,upper_arm_deg=read(p/'candidate-priority.json')[0]['posture']['upper_from_up_deg'])
rows=[]
repeat=[]
for t in [*prev,'420b3d54']:
 d=D/t
 if (D/'isolated'/t/'result.json').exists():
  repeat.append(detail(d))
  d=D/'isolated'/t
 rows.append(detail(d))
row8=[r for r in rows if r['field_s'] is not None]
print('order: task, other replays, old, new, old/new choice, different segments, screens, evaluated, approach records, native generated, lists, spans')
for r in rows:
 print(r['task'],r['other_replays_at_start'],round(r['field_s'] or 0,2),round(r['ready_s'],2),r['prior_candidate'],r['candidate'],r['different_sent_segments'],r['screen_counts'],r['evaluated'],r['approach_records'],r['native_spec_requests'],r['full_pairs_in_request'],[round(n,2) for n in r['spans_s'].values()])
summary={}
for kind in ('front','top','all'):
 group=[r for r in row8 if kind in (r['grip'],'all')]
 summary[kind]=dict(n=len(group),field_median_s=statistics.median(x['field_s'] for x in group),replay_median_s=statistics.median(x['ready_s'] for x in group),min_s=min(x['ready_s'] for x in group),max_s=max(x['ready_s'] for x in group),median_path_planning_and_validation_s=statistics.median(r['spans_s']['search.pipelined_candidates'] for r in group),**{k:sum(r[k] for r in group) for k in ('candidate_count','evaluated','approach_records','native_spec_requests','full_pairs_in_request','confirmed_spec_responses')})
 print(kind,summary[kind])
print('record status',set(r['post_ready_record'] for r in rows))
(D/'summary.json').write_text(json.dumps(dict(planner_commit='eec482ed68791974609c325b593ce36f1048354b',scope='OFFLINE_FROZEN_SCENE_NOT_EXECUTABLE',summary=summary,rows=rows,initial_trials_with_concurrent_replays=repeat),indent=2,ensure_ascii=False)+'\n')
