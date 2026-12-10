import json, math, sys, numpy as np
from pathlib import Path
sys.path.insert(0,'src')
from unloading_sim.workbench.ui import URDF
from unloading_sim.workbench.coordinates import URDFRobot
robot=URDFRobot.from_urdf(URDF, active_joint_names=[f"joint_{i}" for i in range(1,7)], base_link="base_link", tip_link="link_6", tool_length=0.)
R=Path('outputs/rest-seam-20261209/new')
def info(q):
    F=robot.named_link_frames(np.array(q))
    p2=F['link_2'][:3,3]; p3=F['link_3'][:3,3]; p4=F['link_4'][:3,3]; p5=F['link_5'][:3,3]; p6=F['link_6'][:3,3]
    return p2,p3,p4,p5,p6
def angle_at(a,b,c):
    u=a-b; v=c-b; return math.degrees(math.acos(np.clip(u@v/np.linalg.norm(u)/np.linalg.norm(v),-1,1)))
for fr,tg in [('102f3c75','carton-1'),('67e09be3','carton-1'),('96cc70b2','carton-0'),('09e91ca0','carton-1'),('102f3c75','carton-0')]:
    D=[d for d in R.glob(f'{fr}/carton-*/*-{tg}-0') if d.is_dir()][0]
    t=json.loads((D/'contact-native.json').read_text()); q0=t['request']['q_start']
    g=np.array(t['request']['goal_pose'] if not isinstance(t['request']['goal_pose'],dict) else t['request']['goal_pose'].get('matrix'))
    ik=json.loads((D/'contact-endpoint-ik-native.json').read_text())
    sols=ik.get('result',{}).get('solutions') or ik.get('result',{}).get('q_rad') or []
    p2,p3,p4,p5,p6=info(q0)
    print('=====',fr,tg,'status',t['status'] if 'status' in t else '', t['result'].get('status'))
    print('  precontact q',[round(math.degrees(x),1) for x in q0],'elbow angle %.1f deg'%angle_at(p2,p3,p5),'wrist from shoulder %.3f m'%np.linalg.norm(p5-p2),'flange x %.3f y %.3f z %.3f'%tuple(p6))
    if sols:
        s=sols[0] if isinstance(sols[0],list) else sols
        p2,p3,p4,p5,p6=info(s); print('  contact q   ',[round(math.degrees(x),1) for x in s],'elbow angle %.1f deg'%angle_at(p2,p3,p5),'wrist from shoulder %.3f m'%np.linalg.norm(p5-p2))
    else: print('  ik keys', list(ik.get('result',{}))[:15])

print('\n#### line IK along the contact LIN (damped least squares from precontact, flange frame target)')
from scipy.spatial.transform import Rotation as Rot, Slerp
def jac(q, eps=1e-6):
    T0=robot.named_link_frames(q)['link_6']; J=np.zeros((6,6))
    for i in range(6):
        dq=q.copy(); dq[i]+=eps; T=robot.named_link_frames(dq)['link_6']
        J[:3,i]=(T[:3,3]-T0[:3,3])/eps
        dR=T[:3,:3]@T0[:3,:3].T; J[3:,i]=Rot.from_matrix(dR).as_rotvec()/eps
    return J,T0
for fr,tg in [('102f3c75','carton-1'),('09e91ca0','carton-1')]:
    D=[d for d in R.glob(f'{fr}/carton-*/*-{tg}-0') if d.is_dir()][0]
    t=json.loads((D/'contact-native.json').read_text()); req=t['request']
    q=np.array(req['q_start']); gp=req['goal_pose']
    G=np.array(gp['pose'] if isinstance(gp,dict) and 'pose' in gp else gp)
    if G.shape!=(4,4): print('goal format',type(gp), list(gp)[:10] if isinstance(gp,dict) else None); continue
    link=(gp.get('link') if isinstance(gp,dict) else None)
    # goal is for the task TCP; convert precontact flange to tcp using identity flange_from_task_tcp
    FT=np.array(req['identity']['flange_from_task_tcp'])
    T0=robot.named_link_frames(q)['link_6']@FT
    print('=====',fr,tg,'LIN length %.3f m'%np.linalg.norm(G[:3,3]-T0[:3,3]))
    s=Slerp([0,1],Rot.from_matrix([T0[:3,:3],G[:3,:3]]))
    N=60; prev=q.copy(); worst=0
    for k in range(1,N+1):
        f=k/N; Tt=np.eye(4); Tt[:3,:3]=s(f).as_matrix(); Tt[:3,3]=T0[:3,3]+f*(G[:3,3]-T0[:3,3])
        for it in range(50):
            J,Tf=jac(q); Tc=Tf@FT
            e=np.r_[Tt[:3,3]-Tc[:3,3], Rot.from_matrix(Tt[:3,:3]@Tc[:3,:3].T).as_rotvec()]
            if np.linalg.norm(e)<1e-9: break
            # TCP jacobian approx: shift linear part by lever
            lever=Tc[:3,3]-Tf[:3,3]; Jt=J.copy(); Jt[:3]=J[:3]-np.cross(np.eye(3)*0+0, 0) if False else J[:3]+np.cross(J[3:].T, lever).T
            q=q+np.linalg.solve(Jt.T@Jt+1e-10*np.eye(6), Jt.T@e)
        J,Tf=jac(q); lever=(Tf@FT)[:3,3]-Tf[:3,3]; Jt=J.copy(); Jt[:3]=J[:3]+np.cross(J[3:].T, lever).T
        sv=np.linalg.svd(Jt,compute_uv=False)
        dq=np.degrees(q-prev); prev=q.copy()
        if k%6==0 or k==1: print('  f=%.2f q'%f, np.round(np.degrees(q),1), 'dq/step', np.round(dq,2), 'min sv %.4f cond %.0f'%(sv[-1], sv[0]/sv[-1]))
