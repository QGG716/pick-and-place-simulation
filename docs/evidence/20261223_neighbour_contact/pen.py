import json,glob,os,sys
import numpy as np
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import URDF,URDF_SHA
from unloading_sim.workbench.coordinates import Installation,CoordinateModel
O="outputs/field-candidate/side-20261223/"
c=load(O+"free.json");i=Installation.load(c["execution"]["installation"]);M=CoordinateModel(URDF,URDF_SHA,i.world_from_base,i.tool)
np.set_printoptions(precision=2,suppress=True)
def sat(TA,ha,TB,hb):
    A,B=TA[:3,:3],TB[:3,:3];d=TB[:3,3]-TA[:3,3];ax=[*A.T,*B.T]+[np.cross(a,b) for a in A.T for b in B.T];best=9
    for a in ax:
        n=np.linalg.norm(a)
        if n<1e-6:continue
        a=a/n;best=min(best,ha@abs(A.T@a)+hb@abs(B.T@a)-abs(d@a))
    return best
for t in ("4ff51774","03337dfe","fd372902","29dbe3a2","2bb277f0","5b2aa678"):
    D=O+f"free-{t}-t-";sub=[x for x in glob.glob(D+"/*-0") if os.path.isdir(x)][0];f=sub+"/detach-top_grip_front_pull-probe-path.npy"
    P=np.load(f) if os.path.exists(f) else None
    if P is None:print(t,"no path",[os.path.basename(x) for x in glob.glob(sub+"/detach*")][:12]);continue
    s=json.load(open(glob.glob(sub+"/detach-top_grip_front_pull*native.json")[0]))["request"];S=s["single_carton_contact"]
    B=np.array(S["target_pose"]);h=np.array(S["size_m"])/2;tid=S["target_id"];T0=M.tcp(P[0]);A=np.linalg.inv(T0)@B
    g=json.load(open(D+"/geometry.json"))["boxes"];nb=[b for b in g if b["id"]!=tid and b["size_m"][2]<.15]
    w=json.load(open(glob.glob(D+"/*target-world.json")[0]))["shared_lower_support"][0];n=np.array(w["normal_world"]);o=w["offset_m"]
    sg=np.array([[a,b_,c_] for a in(-1,1) for b_ in(-1,1) for c_ in(-1,1)])*h
    side=[];up=[];pen=[]
    for q in P[::max(1,len(P)//300)]:
        T=M.tcp(q)@A;C=sg@T[:3,:3].T+T[:3,3];side.append((C@n).min()-o);up.append(C[:,2].min())
        pen.append(max([sat(T,h,np.array(b["pose"]),np.array(b["size_m"])/2) for b in nb] or [-9]))
    print(t,"states",len(P),"past plane max %.2f mm"%(-1000*min(side)),"model overlap with neighbour: start %.2f max %.2f mm"%(1000*pen[0],1000*max(pen)),"bottom: start 0, lowest %.2f, end %.2f mm"%(1000*(min(up)-up[0]),1000*(up[-1]-up[0])))
