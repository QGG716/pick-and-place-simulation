"""Every detection of the saved frames with and without geometry.adjacent_face_edge_policy (2026-12-16, read only).
Usage: PYTHONPATH=src python edge_policy_compare.py   (beside edge_band_scan.json, written by edge_band_scan.py)"""
import json,sys,os
from pathlib import Path
from types import SimpleNamespace
from multiprocessing import Pool
import numpy as np
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.perception import recover_boxes
A=load(Path('outputs/workbench/single_carton.field_obsR_20261215_eight_far.json'));B=load(Path('outputs/workbench/single_carton.field_obsR_20261216_fast_cycle.json'))
def job(rec):
    rec=Path(rec);obs=json.loads((rec/'observation.json').read_text())
    with np.load(rec/'observation.npz') as s: rgb,depth=s['rgb'],s['depth']
    with np.load(rec/'segmentation.npz') as s: masks=tuple(s[f'mask_{i}'].astype(bool) for i in range(len(s.files)))
    frame=SimpleNamespace(observation_id=obs['observation_id'],rgb=rgb,depth=depth,intrinsics=obs['intrinsics'],depth_scale_m=obs['depth_scale_m'],stamp=SimpleNamespace(source='SAVED_RECORD_OFFLINE_REPLAY'))
    out=[]
    for c in (A,B):
        try:bx,rej=recover_boxes(frame,obs['T_world_camera'],[dict(label='x')]*len(masks),masks,c['geometry'],(c.get('site') or {}).get('workspace_bounds_m'))
        except Exception as e:out.append(repr(e)[:80]);continue
        out.append(({b['detection_index']:json.dumps(b,sort_keys=True,default=str) for b in bx},{r['detection_index']:r['reason'][:60] for r in rej}))
    return str(rec),out
if __name__=='__main__':
    import cv2;cv2.setNumThreads(1)
    fs=[x['rec'] for x in json.load(open('edge_band_scan.json'))]
    with Pool(8) as p: R=p.map(job,fs,chunksize=2)
    n=same=0;f=lambda d,r,k:([round(x*1000) for x in json.loads(d[k])['measured_size_m']] if k in d else r.get(k))
    for rec,(a,b) in R:
        if isinstance(a,str) or isinstance(b,str): print(rec[-34:],a if isinstance(a,str) else 'ok',b if isinstance(b,str) else 'ok');continue
        for k in sorted(set(a[0])|set(a[1])|set(b[0])|set(b[1])):
            n+=1
            if a[0].get(k)==b[0].get(k) and a[1].get(k)==b[1].get(k): same+=1
            elif f(*a,k)!=f(*b,k): print(rec.split('/')[-1][:8],k,f(*a,k),'->',f(*b,k))
    print('detections',n,'identical',same)
