"""Reconstruct the empty start from the failed request and back-project retained depth witnesses."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton import geometry, posture, site_scene


def read(p):
    return json.loads(p.read_text())


def landing(src, out):
    d=next(src.glob('*-carton-0-1'))
    row=read(d/'release-region-top_grip_front_pull.json')['screened'][1]
    drop=row['landing']
    request=read(d/'release-region-return-line-top_grip_front_pull-1-native.json')
    hit=request['result']['path_failure']
    assert hit['fraction']==0 and hit['pair'][0]=='part_002_lip' and np.allclose(hit['q_rad'],row['q_release'])
    c=request['request']['single_carton_contact']
    p=plan_record.load(out/'p2/third0/complete-plan-NOT-EXECUTABLE.json')
    flange=posture._batch_transforms(p['posture_preference'],[row['q_release']])['link_6'][0]
    tcp=flange@np.array(request['request']['identity']['flange_from_task_tcp'])
    np.testing.assert_allclose(tcp,row['layered_goal']['tcp'],atol=1.e-6)
    g=read(src/'native-contact-geometry.json')['geometry']
    transform=flange@np.array(g['flange_from_contact_frame'])
    lips={v['id']:float((np.asarray(v['points_m'])@transform[:3,:3].T+transform[:3,3])[:,2].min()) for v in g['contours']}
    def obj(T,size):
        vertices=geometry.corners(T,size)
        return dict(pose=T.tolist(),size_m=size,min_z_m=float(vertices[:,2].min()),max_z_m=float(vertices[:,2].max()))
    poses={}
    for key,T,size in [('envelope',c['target_pose'],c['size_m']),
                      ('measured',c['measured_box']['pose'],c['measured_box']['size_m'])]:
        T=np.array(T)
        poses[key+'_landed']=obj(T,size)
        T[2,3]+=drop['drop_m']
        poses[key+'_release']=obj(T,size)
    footprint=row['belt_footprint']
    np.testing.assert_allclose(poses['measured_release']['min_z_m'],footprint['carton_bottom_z_m'],atol=1.e-6)
    np.testing.assert_allclose(poses['envelope_landed']['min_z_m'],drop['landing_top_z_m'],atol=1.e-6)
    margin=read(out/'p2/third0/replay-report.json')['field_preparation']['targets'][0]
    dz=poses['measured_release']['min_z_m']-poses['envelope_release']['min_z_m']
    np.testing.assert_allclose(dz,margin['margins'][0]['bottom_extension_m'],atol=1.e-6)
    alt=read(d/'detach-top_grip_front_pull-end-precheck.json')['path_failure']
    gap=lips['part_002_seal']-poses['envelope_landed']['max_z_m']
    assert -.00031<gap<-.00029
    return dict(frame='base_link',nominal_belt=footprint,landing=drop,measured_and_envelope=poses,
                lip_min_z_m=lips,part_002_plane_gap_m=gap,hit=hit,margin=margin['margins'][0],
                predicted_lip=margin['landed_top_check'],alternate_detach_failure=alt)


def lines(folder):
    rows=[]
    for path in sorted(folder.rglob('release-region-*.json')):
        if 'native' in path.name:continue
        for r in read(path).get('screened',[]):
            checks=r.get('screen',{})
            failure=next((x for x in checks.values() if isinstance(x,dict) and 'pair' in x),None)
            rows.append(dict(candidate=path.parent.name[-3:],profile=path.stem[15:],point_m=r['point'],
                             belt=r.get('receiver'),first_failure=failure,
                             result=r.get('result'),reason=(r.get('reason') or '').split(':')[0]))
    return rows


def depth(src,ids):
    obs=read(src/'observation.json')
    image=np.load(src/'observation.npz')
    masks=np.load(src/'segmentation.npz')
    frame=SimpleNamespace(observation_id=obs['observation_id'],depth=image['depth'],rgb=image['rgb'],intrinsics=obs['intrinsics'],depth_scale_m=obs['depth_scale_m'])
    _,_,valid,xyz=site_scene._valid_world_points(frame,np.array(obs['T_world_camera']))
    boxes=read(src/'geometry.json')['boxes']
    world={o['id']:o for o in read(src/'site-scene.json')['world']}
    def inside(points,T,size):
        T=np.asarray(T)
        return np.all(abs((points-T[:3,3])@T[:3,:3])<=np.asarray(size)/2+1.e-8,axis=-1)
    results={}
    for ident in sorted(ids):
        o=world.get(ident)
        if not o:continue
        v,u=np.where(valid & inside(xyz,o['pose'],o['size']))
        points=xyz[v,u]
        result=dict(object=o,count=len(u),mask_counts={k:int(np.count_nonzero(masks[k][v,u])) for k in masks.files},
            measured_counts={},envelope_counts={})
        for b in boxes:
            for name,body in [('measured',b['measured_box']),('envelope',b)]:
                result[name+'_counts'][str(b['detection_index'])]=int(inside(points,body['pose'],body['size_m']).sum())
        if len(u):
            i=np.argmin(np.linalg.norm(points-np.array(o['pose'])[:3,3],axis=1))
            result.update(pixel_box_uv=[int(u.min()),int(v.min()),int(u.max()),int(v.max())],
                          sample_uv_raw=[int(u[i]),int(v[i]),int(frame.depth[v[i],u[i]])],sample_xyz_m=points[i].tolist())
        results[ident]=result
    return results


def trace(src,out):
    scenes={'field':src,**{k:out/k for k in ('straight/third1','straight/predicted','p2/third0','p2/third1','p2/predicted',
            'controls/more0','controls/e1_predfront','controls/e1_long','controls/e1_top2','controls/e1_predtop')}}
    table={name:lines(folder) for name,folder in scenes.items()}
    ids={r['first_failure']['pair'][1] for rows in table.values() for r in rows if r['first_failure']}
    observed={i for i in ids if i.startswith('rgbd_observed_')}
    pix=depth(src,observed)
    world=lambda f:{o['id']:o for o in read(next(f.glob('native-scene-*-carton-1.json')))['world']}
    a,b=map(world,(out/'straight/third1',out/'straight/predicted'))
    pred=read(out/'straight/predicted/prediction.json')
    links=read(next(src.glob('*-carton-1-target-world.json')))['measured_neighbour_adjacent']
    assert len(links)==1 and links[0]['original_id']==pred['taken'][0]
    adj=next(i for i in a if i.startswith(pred['taken'][0]+'_adj_for_'))
    assert adj not in b and pred['taken'][0] not in a and pred['taken'][0] not in b
    for k in pix:
        pix[k].update(in_original_search=k in a,in_predicted_search=k in b)
    return dict(landing=landing(src,out),trials=table,contact_piece=links,adjacent_id=adj,
        prediction=pred,raw_depth_units_m=read(src/'observation.json')['depth_scale_m'],raw_depth=pix,
        unknown_ids=sorted(observed-pix.keys()),interpretation='AABB membership of raw pixels is spatial evidence only, not a carton label.')


if __name__=='__main__':
    print(json.dumps(trace(*map(Path,sys.argv[1:])),indent=2,ensure_ascii=False))
