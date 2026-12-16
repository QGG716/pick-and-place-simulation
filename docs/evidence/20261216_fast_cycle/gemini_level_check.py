"""Are vertical / horizontal surfaces vertical / horizontal under a calibration? (2026-12-16, read only)
Fits planes to the depth of a calibration session's photos and prints their tilt in base_link. The cartons and the table
in the background took no part in the calibration. Usage: PYTHONPATH=src python gemini_level_check.py SESSION_FOLDER
(run from the worktree root; the folder holds session.json, samples/ and extrinsics.json)"""
import json,sys,glob,os,numpy as np
from unloading_sim.workbench.single_carton import tcp_calibration as tc
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.ui import URDF, URDF_SHA
inst=Installation.load(json.load(open('configs/workbench/controlled.gemini335l_body_20261214.json'))['installation']);model=CoordinateModel(URDF,URDF_SHA,inst.world_from_base,inst.tool)
def planes(depth_m,K,mask,n=8,thr=.003,minpts=2500,seed=0):
    v,u=np.nonzero(mask&(depth_m>.25)&(depth_m<1.5));z=depth_m[v,u];P=np.c_[(u-K[0,2])*z/K[0,0],(v-K[1,2])*z/K[1,1],z];uv=np.c_[u,v];rng=np.random.default_rng(seed);out=[]
    if len(P)>120000: k=rng.choice(len(P),120000,False);P,uv=P[k],uv[k]
    for _ in range(n):
        if len(P)<minpts: break
        best=None
        for _ in range(500):
            i=rng.integers(len(P));near=np.nonzero(np.abs(uv-uv[i]).max(1)<40)[0]
            if len(near)<50: continue
            a=P[rng.choice(near,3,False)];nrm=np.cross(a[1]-a[0],a[2]-a[0]);l=np.linalg.norm(nrm)
            if l<1e-5: continue
            nrm/=l;ok=np.abs((P-a[0])@nrm)<thr
            if best is None or ok.sum()>best.sum(): best=ok
        Q=P[best];c=Q.mean(0);w=np.linalg.svd(Q-c,full_matrices=False)[2][2];ok=np.abs((P-c)@w)<thr;Q=P[ok];c=Q.mean(0);w=np.linalg.svd(Q-c,full_matrices=False)[2][2]
        if ok.sum()>=minpts: out.append((int(ok.sum()),w if w[2]<0 else -w,c,uv[ok].mean(0)))
        P,uv=P[~ok],uv[~ok]
    return out
def show(name,pl,T):
    for n,w,c,uv in pl:
        b=T[:3,:3]@w;p=(T[:3,:3]@c+T[:3,3]);el=np.degrees(np.arcsin(np.clip(b[2],-1,1)));kind='顶/水平面 偏离水平 %.1f°'%(90-abs(el)) if abs(el)>60 else '竖直面 偏离竖直 %+.1f°'%el if abs(el)<30 else '斜面 %.0f°'%el
        print(f'  {name} {n:6d} 点 图像({uv[0]:.0f},{uv[1]:.0f}) base {np.round(p,3).tolist()} {kind}')
if __name__=='__main__':
    folder=sys.argv[1].rstrip('/')+'/';s=tc.Session.load(folder);G=np.array(json.load(open(folder+'extrinsics.json'))['matrix'])
    for p in s.data['photos']:
        d=np.load(folder+'samples/'+p['name']+'.depth.npy')*p['depth_scale_m'];print(p['name'],'q',np.degrees(p['q_rad']).round(1))
        show('',planes(d,tc.camera_matrix(p['intrinsics']),np.ones_like(d,bool)),model.frames(np.array(p['q_rad']))['link_1']@G)
