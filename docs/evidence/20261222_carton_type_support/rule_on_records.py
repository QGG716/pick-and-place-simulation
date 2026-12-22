import sys,copy
src=open('/tmp/onoff2.py').read();i=src.index("print('ready'");pre=src[:i];exec(pre)
import unloading_sim.workbench.single_carton.measured_envelope as ME
class Stop(Exception):pass
calls=[];orig=ME.match_type_to_support
def rec(box,g,reach):
    a=copy.deepcopy(box);r=orig(box,g,reach);calls.append((a,copy.deepcopy(box),r,reach));calls_left[0]-=1
    if calls_left[0]==0:raise Stop
    return r
ME.match_type_to_support=rec;calls_left=[0]
import unloading_sim.workbench.single_carton.stack_support as SS
g=cfg['on']['geometry'];print('ready',round(time.time()-t0,1),flush=True)
with open(O/f'fast-{k}.jsonl','w') as w:
    for f in fs[k::n]:
        if time.time()-t0>budget:print('LEFT');break
        p=Path(f).parent;row=dict(f=f,boxes=[])
        try:
            obs=json.load(open(p/'observation.json'));z=np.load(p/'observation.npz');Z=np.load(p/'segmentation.npz')
            masks=tuple(Z[f'mask_{i}'].astype(bool) for i in range(len(Z.files)));det=json.load(open(f)).get('detections') or [dict(label='saved-mask')]*len(masks)
            fr=N(observation_id=obs['observation_id'],rgb=z['rgb'],depth=z['depth'],intrinsics=obs['intrinsics'],depth_scale_m=obs['depth_scale_m'],stamp=N(source='SAVED_RECORD_OFFLINE_REPLAY'))
            b,rej=recover_boxes(fr,obs['T_world_camera'],det,masks,g,(cfg['on'].get('site') or {}).get('workspace_bounds_m'))
            calls.clear();calls_left[0]=sum((x.get('uncertainty') or {}).get('kind')=='MEASURED_BOUNDARY_INTERVALS' for x in b);row['expected']=calls_left[0];row['n']=len(b)
            if calls_left[0]:
                try:build_scene(N(frame=fr,world_camera=obs['T_world_camera'],q_capture=obs['q_capture']),N(observation_id=obs['observation_id'],masks=masks),b,cfg['on']['site'],sf,neighbor_depth_m=neighbor_depth_bound(g),unresolved_cartons=rej if size_policy(g) in NO_PRIOR_POLICIES else (),geometry=g)
                except Stop:pass
            for a,c,r,reach in calls:
                u,v=a['uncertainty'],c['uncertainty'];ta=u.pop('thickness_check',None) or {};tb=v.pop('thickness_check',None) or {};tb.pop('support_bound_match',None)
                iv={(i['axis'],i['side']):i for i in u['intervals']};sup=[ax for (ax,s),i in iv.items() if i['method']=='CONFIRMED_STACK_SUPPORT_PLANE' and iv[ax,-s]['method']=='DIRECT_DEPTH_BOUNDARY' and (ax!=2 or ta.get('measured_thickness_m') is not None)]
                row['boxes'].append(dict(d=a['detection_index'],rest_same=a==c,type_same=ta==tb,off=(ta.get('carton_type') or {}).get('name'),on=(tb.get('carton_type') or {}).get('name'),act=sup,reach=reach,
                  margin=[round(abs(iv[ax,1]['outer_m']-iv[ax,-1]['outer_m'])-ta['axis_extents_m'][ax],4) for ax in sup] if ta.get('axis_extents_m') else [],result=r and r['result'],reason=r and r.get('reason')))
        except Exception as e:row['error']=f'{type(e).__name__}: {e}'[:200]
        w.write(json.dumps(row)+'\n');w.flush()
print('done',round(time.time()-t0,1),flush=True)
