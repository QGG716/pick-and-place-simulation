import json, math, sys, numpy as np
from pathlib import Path
sys.path.insert(0,'src')
from unloading_sim.workbench.ui import URDF
from unloading_sim.workbench.coordinates import URDFRobot
robot=URDFRobot.from_urdf(URDF, active_joint_names=[f"joint_{i}" for i in range(1,7)], base_link="base_link", tip_link="link_6", tool_length=0.)
def corners(T,s):
    h=np.array(s)/2; c=np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)])*h
    return (T[:3,:3]@c.T).T+T[:3,3]
R=Path('outputs/rest-seam-20261209/new')
for fr,tg,idx in [(a,b,i) for a,b in [('102f3c75','carton-0'),('466f306f','carton-4'),('e04a89d7','carton-1')] for i in (0,20)]:
    D=[d for d in R.glob(f'{fr}/carton-*/*-{tg}-0') if d.is_dir()][0]
    t=json.loads((D/f'release-region-transfer-line-outward-{idx}-native.json').read_text())
    q0,q1=map(np.array,t['request']['probe_path']); a=t['request']['attachment']; A=np.array(a['pose'])
    print('=====',fr,tg,'point',idx,'J1 %.1f -> %.1f'%(math.degrees(q0[0]),math.degrees(q1[0])),'dq deg',np.round(np.degrees(q1-q0),0))
    for f in (0,.05,.1,.2,.27,.4,.6,.8,1):
        q=q0+f*(q1-q0); L6=robot.named_link_frames(q)['link_6']; C=corners(L6@A,a['size'])
        print('   f=%.2f J1 %6.1f J4 %6.1f  carton x %.2f..%.2f y %.2f..%.2f z %.3f..%.3f'%(f,math.degrees(q[0]),math.degrees(q[3]),C[:,0].min(),C[:,0].max(),C[:,1].min(),C[:,1].max(),C[:,2].min(),C[:,2].max()))
