"""Support-body geometry of saved 0a scenes: original overhang, lower front bound vs upper face, yaw/pitch."""
import json,sys,glob,os
import numpy as np
R=sys.argv[1]
rows=[]
for d in sorted(glob.glob(R+'/*/')):
    fr=os.path.basename(d.rstrip('/'))
    if not os.path.exists(d+'site-scene.json'):continue
    s=json.load(open(d+'site-scene.json'));g=json.load(open(d+'geometry.json'))
    rej={r['detection_index']:r for r in g['rejected']}
    try:tgt=json.load(open(d+'complete-plan-NOT-EXECUTABLE.json'))['plan']['binding']['physical_cycle']['target']['id']
    except Exception:
        tgt=None
    world={o['id']:o for o in s['world']}
    for r in s['confirmed_stack_support']:
        if r['status']!='APPLIED':continue
        if tgt and r['upper_id']!=tgt:continue
        up=next(b for b in g['boxes'] if b['id']==r['upper_id']);m=up['measured_box']
        Tm=np.asarray(m['pose']);Rm=Tm[:3,:3];h=np.asarray(m['size_m'])/2
        n=np.asarray(r['plane']['normal_world']);off=r['plane']['offset_m']
        f=Rm[:,2].copy();f[2]=0;f/=np.linalg.norm(f)
        lat=np.cross([0,0,1.],f)
        nm=Rm[:,2];dm=nm@(Tm[:3,3]+Rm[:,2]*h[2])
        C=Tm[:3,3]
        P=np.linalg.solve(np.array([nm,n,lat]),np.array([dm,off,lat@C]))
        body=world[r['object_id']];Tb=np.asarray(body['pose']);hb=np.asarray(body['size'])/2;Rb=Tb[:3,:3]
        x=Rb[:,0]
        if x@f<0:print('x opposite f',fr)
        # line on plane at target lateral: direction
        dirn=np.cross(n,lat);dirn/=np.linalg.norm(dirn)
        if dirn@f<0:dirn=-dirn
        # original box top-front edge at target lateral: points with local x=+hb0,z=+hb2 varying y
        def edge(zs):
            a=Tb[:3,3]+Rb@np.array([hb[0],-hb[1],zs*hb[2]]);b=Tb[:3,3]+Rb@np.array([hb[0],hb[1],zs*hb[2]])
            u=(lat@C-lat@a)/(lat@(b-a));return a+u*(b-a)
        top=(edge(1)-P)@f;bot=(edge(-1)-P)@f
        # polyhedron front exit along the line through P (same plane), lateral at C
        V=np.asarray(r['complete_static_domain_vertices'])
        # face normal of the lower
        li=r['lower_index'];face=(rej[li].get('evidence') or {}).get('observed_face')
        fn=np.asarray(face['normal']);band=.004;cb=fn@np.asarray(face['center_m'])+band
        cons=[(fn,cb)]
        fb=r.get('front_bound') or {}
        if fb.get('kind','').startswith('FRONTMOST'):cons.append((np.asarray(fb['normal_world']),fb['offset_m']))
        ts=[(b0-a@P)/(a@dirn) for a,b0 in cons if a@dirn>1e-9]
        Q=P+min(ts)*dirn;diff=(Q-P)@f
        # polyhedron max along f
        vmax=(V@f).max()-P@f
        yaw=np.degrees(np.arctan2(np.cross(f,x/np.linalg.norm(x[:2].tolist()+[0]) if False else 0,0),1)) if False else np.degrees(np.arccos(np.clip((x[:2]/np.linalg.norm(x[:2]))@f[:2],-1,1)))
        fnh=fn.copy();fnh[2]=0;yaw_face=np.degrees(np.arccos(np.clip(fnh@f/np.linalg.norm(fnh),-1,1)))
        pitch=np.degrees(np.arcsin(n@f));face_pitch=np.degrees(np.arcsin(fn[2]))
        lat_ext=(V@lat).max()-(V@lat).min()
        rows.append(dict(fr=fr,sup=r['object_id'].split('_for_')[0][-1],kind=fb.get('kind','')[:9],top=round(top*1e3,1),bot=round(bot*1e3,1),
            Qdiff=round(diff*1e3,1),polymax=round(vmax*1e3,1),yaw_x=round(yaw,2),yaw_face=round(yaw_face,2),pitch=round(pitch,2),
            face_pitch=round(face_pitch,2),height=round(2*hb[2],3),lat=round(lat_ext,2)))
for r in rows:print(r)
