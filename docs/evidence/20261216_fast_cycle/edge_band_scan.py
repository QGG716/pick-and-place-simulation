"""Common-edge decisions at 4-10 mm bands over every saved field frame (2026-12-16, read only).
Usage: PYTHONPATH=src python edge_band_scan.py OUT.json [BAND [RECORDS.json]]"""
import json,sys,glob,os
from pathlib import Path
from types import SimpleNamespace
from multiprocessing import Pool
import numpy as np
from unloading_sim.workbench.single_carton import geometry as G
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.perception import recover_boxes
orig=G.adjacent_face_evidence
BANDS=(.004,.005,.006,.007,.008,.010)
cfg=load(Path('outputs/workbench/single_carton.field_obsR_20261215_eight_far.json'));geometry=cfg.get('geometry')
def frames():
    seen=set();out=[]
    for f in sorted(glob.glob('/home/jd/eco65-field/*/outputs/single_carton/*/segmentation.npz')+glob.glob('/home/jd/下载/code/eco65 pick and place/outputs/single_carton/*/segmentation.npz')):
        d=Path(f).parent;n=d.name
        if n in seen or not (d/'observation.npz').exists() or not (d/'observation.json').exists(): continue
        seen.add(n);out.append(str(d))
    return out
def run(rec,band=None):
    rec=Path(rec);log=[]
    def wrapped(main,plane):
        res={}
        for b in BANDS:
            G.ADJACENT_EDGE_BAND_M=b;res[b]=orig(main,plane)
        G.ADJACENT_EDGE_BAND_M=.004
        log.append(dict(main=len(main['support']),plane=len(plane['support']),n1=main['normal'].tolist(),n2=plane['normal'].tolist(),c2=plane['center'].tolist(),c1=main['center'].tolist(),res={b:(r['adjacent'],r.get('run_m'),r['edge_points_on_plane'],r['edge_points_on_main'],r['reason']) for b,r in res.items()}))
        return res[band or .004]
    G.adjacent_face_evidence=wrapped
    obs=json.loads((rec/'observation.json').read_text())
    with np.load(rec/'observation.npz') as s: rgb,depth=s['rgb'],s['depth']
    with np.load(rec/'segmentation.npz') as s: masks=tuple(s[f'mask_{i}'].astype(bool) for i in range(len(s.files)))
    frame=SimpleNamespace(observation_id=obs['observation_id'],rgb=rgb,depth=depth,intrinsics=obs['intrinsics'],depth_scale_m=obs['depth_scale_m'],stamp=SimpleNamespace(source='SAVED_RECORD_OFFLINE_REPLAY'))
    per=[];
    R=G._recover_measured if hasattr(G,'_recover_measured') else None
    boxes,rej=recover_boxes(frame,obs['T_world_camera'],[dict(label='x')]*len(masks),masks,geometry,(cfg.get('site') or {}).get('workspace_bounds_m'))
    return dict(rec=str(rec),n=len(masks),T=np.asarray(obs['T_world_camera']).tolist(),boxes=[dict(det=b['detection_index'],size=np.round(b['measured_size_m'],4).tolist(),faces=b['observed_faces'],env=np.round(b['size_m'],4).tolist()) for b in boxes],rej=[(r.get('detection_index'),str(r.get('reason'))[:60]) for r in rej],log=log)
def job(a):
    try:return run(*a)
    except Exception as e:return dict(rec=a[0],error=repr(e)[:200])
if __name__=='__main__':
    import cv2;cv2.setNumThreads(1)
    fs=frames();print(len(fs),file=sys.stderr)
    band=float(sys.argv[2]) if len(sys.argv)>2 else None
    if len(sys.argv)>3: fs=json.load(open(sys.argv[3]))
    with Pool(8) as p: out=p.map(job,[(f,band) for f in fs],chunksize=2)
    json.dump(out,open(sys.argv[1],'w'))
