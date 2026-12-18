from pathlib import Path as P
import hashlib,json
D=P(__file__).resolve().parent
M=P('/home/jd/eco65-measure/20261218-eec482e')
def rd(p):return json.loads(p.read_text())
def asplan(root,k):return rd(root/f'carton-{k}/complete-plan.json')['plan']
def report(root):return rd(root/'batch-feasibility.json')
b,a=[M/f'replay-20261218/{i}/06e49d08' for i in ('before','after')]
t=D/'frame06_cap2'
source=rd(next((M/'outputs/workbench').glob('single_carton.field_obsR_20261218_merged_gemini335l.calib-*.json')))
cfg=rd(D/'offline_cap2.json')
assert cfg['contact_search']['top_contact']['placement']['max_placements']==2
for k in ['max_placements','max_placements_basis']:
 cfg['contact_search']['top_contact']['placement'][k]=source['contact_search']['top_contact']['placement'][k]
assert cfg==source
checks={k:report(a)[k]==report(t)[k] for k in ['queue','q_start','observation_id','order']}
checks.update({k:report(a)['cartons'][1][k]==report(t)['cartons'][1][k] for k in ['start','predicted_scene','remaining']})
def arrays(d,k):
 sgs=asplan(d,k)['segments'];out={}
 for s in sgs:
  table=s['package']['prepared']['points']['$table']
  out[s['stage']]={}
  for col in ['t','q','v','a']:
   ref=table['columns'][col]
   digest=hashlib.sha256((d/f'carton-{k}'/ref['file']).read_bytes()).hexdigest()
   assert digest==ref['sha256']
   out[s['stage']][col]=digest
 return out
checks['first_carton_prepared_arrays']=arrays(a,1)==arrays(t,1)
checks['first_carton_release']=asplan(a,1)['q_release']==asplan(t,1)['q_release']
assert all(checks.values())
def rsummary(d):
 return [dict((k,r.get(k)) for k in ['carton','outcome','planning_s','remaining'])|dict(candidate_index=asplan(d,r['carton'])['candidate_index'] if r['outcome']=='PLAN_READY' else None) for r in report(d)['cartons']]
def capdata(d):
 f=d/'carton-2'
 return dict(kept=rd(next(f.glob('*top-placement-cap.json')))['kept'],priority=[x['candidate'] for x in rd(f/'candidate-priority.json')],candidates=[x for x in rd(next(f.glob('*top-grip-screening.json')))['candidates'] if 14<=x['index']<=17])
q=asplan(t,2)
result=dict(scope='OFFLINE_BATCH_FEASIBILITY_NO_FIELD_DEADLINE_NO_EXECUTION',frame='06e49d08',baseline_86fb39c=rsummary(b),merged_cap1=rsummary(a),trial_cap2=rsummary(t),same_conditions=checks,cap1=capdata(a),cap2=capdata(t),winner_profile=q['segments'][2]['package']['evidence']['detach_profile'],winner_arrays=arrays(t,2))
assert q['candidate_index']==16 and q['full_path_validated']
result['sent_audits']={}
for s in q['segments']:
 j=s['package']['evidence']['collision_result']
 assert j['native_valid'] and j['legacy_intersection_valid'] and not (j['failure'] or j['path_failure'])
 result['sent_audits'][s['stage']]='PASS'
result['cap1']['failed_profiles']={}
for f in rd(a/'carton-2/planning-failures.json')[:2]:
 errors=json.loads(f['reason'].split('ALL_PROFILES_REJECTED:')[1])
 assert all("['link_2', 'part_000']" in x['reason'] and "'edge': 0, 'fraction': 0.0" in x['reason'] for x in errors[:2])
 region=rd(next((a/'carton-2').glob(f"*carton-1-{f['candidate']}/release-region-vertical_clearance.json")))
 result['cap1']['failed_profiles'][f['candidate']]=dict(pull_start_pair=['link_2','part_000'],failed_pull_profiles=[x['profile'] for x in errors[:2]],vertical_clearance_release_points_tested=len(region['screened']),vertical_clearance_result=region['result'])
(D/'regression.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
print(result['trial_cap2'],checks)
