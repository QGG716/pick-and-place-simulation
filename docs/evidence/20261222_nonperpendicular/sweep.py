import sys,json,glob,hashlib,numpy as np,cv2; cv2.setNumThreads(1)
from pathlib import Path
from types import SimpleNamespace
from multiprocessing import Pool
from unloading_sim.workbench.single_carton import perception as PP
from unloading_sim.workbench.single_carton.config import load
C='/home/jd/eco65-field/20261222-39fb1ee/outputs/workbench/single_carton.field_obsR_20261221_layered_lift_gemini335l.calib-20261216-144109-5bf5f7.json'
c=load(C); g=c['geometry']; ws=(c.get('site') or {}).get('workspace_bounds_m')
if sys.argv[1]=='on': g=dict(g,nonperpendicular_faces_policy=dict(mode='CUBOID_FITTED_TO_BOTH_FACES',max_error_deg=3,basis='trial'))
def one(p):
    r=Path(p).parent
    try:
        obs=json.loads((r/'observation.json').read_text()); z=np.load(r/'observation.npz'); s=np.load(r/'segmentation.npz'); D=json.loads((r/'detections.json').read_text())['detections']
        f=SimpleNamespace(observation_id=obs['observation_id'],rgb=z['rgb'],depth=z['depth'],intrinsics=obs['intrinsics'],depth_scale_m=obs['depth_scale_m'],stamp=SimpleNamespace(source='X'))
        M=tuple(s[f'mask_{i}'].astype(bool) for i in range(len(s.files)))
        b,rj=PP.recover_boxes(f,obs['T_world_camera'],D,M,g,ws)
        h=lambda x:hashlib.sha256(json.dumps(x,sort_keys=True,default=str).encode()).hexdigest()[:16]
        return p,dict(obs=obs['observation_id'],box={x['detection_index']:dict(h=h(x),env=np.round(np.array(x['size_m'])*1e3,1).tolist(),meas=np.round(np.array(x.get('measured_size_m',x['size_m']))*1e3,1).tolist(),pos=np.round(np.array(x['pose'])[:3,3],3).tolist(),type=((x.get('uncertainty') or {}).get('thickness_check') or {}).get('carton_type',{}).get('name') if (x.get('uncertainty') or {}).get('thickness_check') else None,np={k:v for k,v in ((x.get('quality') or {}).get('nonperpendicular_faces') or {}).items() if k!='policy'}) for x in b},
          rej={x['detection_index']:[x['reason'],h(x)] for x in rj})
    except Exception as e: return p,dict(error=type(e).__name__+':'+str(e)[:150])
if __name__=='__main__':
    seen=set(); L=[]
    for p in sorted(glob.glob('/home/jd/eco65-field/*/outputs/single_carton/*/observation.npz')+glob.glob('/home/jd/下载/code/eco65 pick and place/outputs/single_carton/*/observation.npz')):
        q=Path(p).parent.name
        if q not in seen and (Path(p).parent/'segmentation.npz').exists(): seen.add(q); L.append(p)
    with Pool(4) as pool: out=dict(pool.imap_unordered(one,L))
    json.dump(out,open(sys.argv[2],'w')); print(len(out),'DONE')
