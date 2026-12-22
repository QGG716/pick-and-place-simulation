import sys,json,glob,time,copy,contextlib,io
from pathlib import Path
from types import SimpleNamespace as N
import numpy as np
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.perception import recover_boxes
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from unloading_sim.workbench.single_carton.site_scene import build_scene
from unloading_sim.workbench.single_carton.self_filter import RobotSelfFilter
from unloading_sim.workbench.single_carton.size_policy import size_policy,neighbor_depth_bound,NO_PRIOR_POLICIES
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.ui import load_mapping,URDF,URDF_SHA
from unloading_sim.workbench.coordinates import Installation,CoordinateModel
O=Path(sys.argv[1]);k,n=int(sys.argv[2]),int(sys.argv[3]);budget=float(sys.argv[4]);t0=time.time()
cfg={m:load(O/f'{m}.json') for m in ('off','on')}
c=cfg['off'];inst=Installation.load(c['execution']['installation']);model=CoordinateModel(URDF,URDF_SHA,inst.world_from_base,inst.tool)
pl=SinglePlanner(c,load_mapping(c['execution']['mapping']),Authority('eco65_single_carton_segment_v1'),model);pl.build()
sf=RobotSelfFilter(pl.init['parameters']['robot_description'],model)
fs=sorted(glob.glob('/home/jd/eco65-field/*/outputs/single_carton/*/geometry.json'));out=O/f'onoff-{k}.jsonl'
done={json.loads(l)['f'] for l in open(out)} if out.exists() else set()
def scene(m,rec,obs,rgb,depth,masks,det):
    g=cfg[m].get('geometry')
    fr=N(observation_id=obs['observation_id'],rgb=rgb,depth=depth,intrinsics=obs['intrinsics'],depth_scale_m=obs['depth_scale_m'],stamp=N(source='SAVED_RECORD_OFFLINE_REPLAY'))
    b,rej=recover_boxes(fr,obs['T_world_camera'],det,masks,g,(cfg[m].get('site') or {}).get('workspace_bounds_m'))
    s=build_scene(N(frame=fr,world_camera=obs['T_world_camera'],q_capture=obs['q_capture']),N(observation_id=obs['observation_id'],masks=masks),b,cfg[m]['site'],sf,
        neighbor_depth_m=neighbor_depth_bound(g),unresolved_cartons=rej if size_policy(g) in NO_PRIOR_POLICIES else (),geometry=g)
    return json.loads(json.dumps(b,default=str)),json.loads(json.dumps(s['world'],default=str))
def strip(x):
    x=copy.deepcopy(x);(((x.get("uncertainty") or {}).get("missing_boundary_policy") or {}).get("carton_types") or {}).pop("support_bound_match",None);return x
print('ready',round(time.time()-t0,1),flush=True)
with open(out,'a') as w:
    for f in fs[k::n]:
        if f in done:continue
        if time.time()-t0>budget:break
        p=Path(f).parent;row=dict(f=f)
        try:
            obs=json.load(open(p/'observation.json'));z=np.load(p/'observation.npz');Z=np.load(p/'segmentation.npz')
            masks=tuple(Z[f'mask_{i}'].astype(bool) for i in range(len(Z.files)));det=json.load(open(f)).get('detections') or [dict(label='saved-mask')]*len(masks)
            r={}
            for m in ('off','on'):r[m]=scene(m,p,obs,z['rgb'],z['depth'],masks,det)
            row['world_same']=r['off'][1]==r['on'][1];row['boxes']=[];row['n_same']=len(r['off'][0])==len(r['on'][0])
            for a,b in zip(r['off'][0],r['on'][0]):
                ta=((a.get('uncertainty') or {}).pop('thickness_check',None) or {});tb=((b.get('uncertainty') or {}).pop('thickness_check',None) or {})
                rec=tb.pop('support_bound_match',None);iv=[(i['axis'],i['method']) for i in (a.get('uncertainty') or {}).get('intervals',[]) if 'SUPPORT_PLANE' in i['method']]
                pol=lambda x:(x.get('uncertainty') or {}).get('missing_boundary_policy')
                row['boxes'].append(dict(d=a['detection_index'],rest_same=strip(a)==strip(b),type_same=ta==tb,off=(ta.get('carton_type') or {}).get('name'),on=(tb.get('carton_type') or {}).get('name'),
                    spans=ta.get('face_spans_m'),mt=ta.get('measured_thickness_m'),ext=ta.get('axis_extents_m'),iv=iv,rec=rec and {q:rec.get(q) for q in ('result','reason','support_reach_m','axis_span_limits_m')},
                    limit=[i['outer_m'] for i in (a.get('uncertainty') or {}).get('intervals',[]) if i['axis']==2],near=[i['method'] for i in (a.get('uncertainty') or {}).get('intervals',[]) if i['axis']==2 and i['side']==1]))
        except Exception as e:row['error']=f'{type(e).__name__}: {e}'[:200]
        w.write(json.dumps(row)+'\n');w.flush()
print('finished',len(fs[k::n]),'left' if time.time()-t0>budget else 'all',round(time.time()-t0,1),flush=True)
