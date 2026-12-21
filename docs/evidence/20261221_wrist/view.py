"""Read-only comparison of saved observations. No live UI, worker, camera or controller."""
from pathlib import Path
import os
import json
import sys
import numpy as np
import view_field_failures_in_sim as viewer
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton.scene_motion import PlanTimeline
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.ui import URDF, URDF_SHA

TREE=Path('/home/jd/eco65-field/20261221-6ef8dfe')
B=Path('/home/jd/eco65-field/20261221-deb30df/outputs/single_carton/7e34913e01674a4bab46d225a39cc8b6')
OUT=Path(os.getenv('WRIST_OUTPUT','outputs/wrist')).resolve()
CFG=OUT/'final.json'
JOB='d9b3a5c399544154b10a1d7fbaf67928'
raw_failures=viewer.FP.failure_views
review_order=viewer.review_paths


def read(p):
    return json.loads(p.read_text())


def paths(folder,target,world=None):
    views=[]
    for sub in (folder,folder/'other-face-front'):
        if not sub.is_dir():continue
        ledger=sub/(target+'-layered-search.json')
        labels={x['index']:f"{x.get('toward') or x['axis']} {x['seals']} 杯" for x in
                (read(ledger)['candidates'] if ledger.exists() else [])}
        for search in sorted(p for p in sub.glob(target+'-*') if p.is_dir()):
            for v in raw_failures(sub,target,world,search_dir=search):
                file=v['files'][0]
                label=('正吸' if sub!=folder else '顶吸')+' · '+v['label']
                if file.startswith('release-region-return-line'):
                    contact=read(sub/v['search']/file)['request']['single_carton_contact']
                    assert contact['target_id']==target
                    v['landed']=dict(pose=contact['target_pose'],size_m=contact['size_m'],measured_box=contact['measured_box'])
                    label='387 落稳 · 空返起点与唇边相交'
                elif file.startswith('release-region-transfer'):
                    label=('356' if file.endswith('-0-native.json') else '387')+' · '+label
                if v['kind']=='COLLISION':
                    label+=' · '+','.join(x for x in v['hit_ids'] if x.startswith('rgbd_'))
                idx=search.name.split('-')[-1]
                if idx.isdigit() and int(idx) in labels:
                    label=labels[int(idx)]+' · '+label
                views.append(dict(v,label=label.rstrip(' ·')))
    return views


def ordered(views):
    return sorted(review_order(views),key=lambda v:(not v.get('landed'),v['stage']!='transfer',v['kind']!='COLLISION'))


def comparisons(records,selection=None,alternate=None,replays=None):
    job=read(records/'jobs'/JOB/'job.json')
    rounds={r['round']:r for r in job['rounds']}
    items=[]
    def add(key,title,r,n,folder,note,failed=False,pair=False):
        geo=B if r==0 else records/rounds[r]['task_id']
        obs=read(geo/'observation.json')
        oid=obs['observation_id']
        assert oid.startswith({0:'34f2a4c7',2:'9c057210',3:'22c584a3',4:'f39cb1a3'}[r])
        if r:assert rounds[r]['observation_id']==oid
        ident=next(b['id'] for b in read(geo/'geometry.json')['boxes'] if b['detection_index']==n)
        taken=[]
        root=geo if folder is None else OUT/folder
        source=root
        if pair:
            assert read(root/'checked.json')['diagnostic_budget'] is None
            taken=[oid+'-carton-0']
        elif folder:
            report=read(root/'replay-report.json')
            assert report['source_record_unchanged'] and report['plan_cycle_entry']['permits_invalidated_before_return']
            capture=read(root/'observation.json')
            for k in ('observation_id','rgb_number','depth_number','T_world_camera','q_start','lift_state'):
                assert capture[k]==obs[k],(key,k)
            if (root/'prediction.json').exists():taken=read(root/'prediction.json')['taken']
        notes=[]
        if not failed:
            path=viewer.M.plan_file(root)
            assert path.name==('complete-plan-NOT-EXECUTABLE.json' if folder else 'complete-plan.json')
            p=plan_record.load(path)
            assert p['target']['id']==ident and p['full_path_validated']
            assert all(s['package']['evidence']['sent_path_collision']=='PASS' for s in p['segments'])
            notes.append(f"运动 {p['duration_s']:.3f} 秒 · 含完整空返 · 全段审计通过")
            if pair:
                source=p['segments'][0]['package']['evidence']['context']['world']
                notes.append('静态障碍显示接近时的落箱。转运前仍须确认清空。')
        if taken:notes.append('按批内规则移走 0 号，沿用原帧。没有再次拍摄。')
        if folder:notes.append('仅供离线复核，未上机。杯数为几何估计。')
        items.append(dict(task=key,dir=root,review_world=source if pair else None,geo=geo,marks={},taken=taken,
             rows=[(n,ident,'FAILED' if failed else 'PLANNED',note)],rnd=dict(observation_id=oid,round=r),
             time=title,kind=title.split(' · ')[0],lift=obs['lift_state'],start=obs['q_start'],info=notes))
    for r,n,t in ((2,1,'90'),(3,0,'10')):
        add(f'field{n}',f'现场 · 第二层 {n} 号 · 原方案',r,n,None,'正吸 +Y，9 杯，J5 换侧')
        add(f'new{n}',f'离线 · 第二层 {n} 号 · +Z',r,n,'p0/evening'+str(n),f'正吸 +Z，9 杯，抬升 {t} mm，J5 全程正角')
    add('negative','离线 · 下午 0 号 · −Z 反例',0,0,'minusZ','正吸 −Z，接近 J6 绕转 178.25°')
    add('positive','离线 · 下午 0 号 · +Z',0,0,'p0/afternoon0','正吸 +Z，接近 J6 行程 1.8°')
    add('stop0','现场 · 第三层 0 号 · 失败线路',4,0,None,'12 杯预接近未找到 IK。8 杯顶吸转运与落稳冲突，另有脱垛自碰。',True)
    add('extra0','离线 · 0 号 · 追加顶吸 X6 和 Y4',4,0,'controls/more0','独立诊断，两种顶吸均未通过完整路径检查。',True)
    add('front0','离线 · 第三层 0 号 · 高位正吸',4,0,'p2/third0','正吸 +Y，12 杯，上移 8.02 mm。放 387 后直退，J5 仍翻腕。')
    add('stop1','现场 · 第三层 1 号 · 失败线路',4,1,None,'顶吸未找到预接近 IK，正吸外拉失败。无解处仅显示可知状态。',True)
    add('sweep1','离线 · 1 号原堆叠 · 直线对照',4,1,'straight/third1','顶吸转运受观测点与 0 号邻接片阻挡。',True)
    add('extra1','离线 · 1 号 · 追加顶吸 Y8 和 X9',4,1,'controls/e1_top2','独立诊断，按抓姿和命中对象分别查看。',True)
    add('lead1','离线 · 1 号原堆叠 · 顶吸',4,1,'p2/third1','顶吸 −Y，8 杯，转运时提前转动 J6，放 356。')
    add('sweep-pred','预测 · 1 号 · 直线失败分支',4,1,'straight/predicted','仅展示拒绝分支。该次搜索随后用侧移正吸通过。',True)
    add('extra-pred','预测 · 1 号 · 追加顶吸 X9 和 Y8',4,1,'controls/e1_predtop','独立诊断，保留来源未确定的观测点。',True)
    add('front-pred','预测 · 1 号 · 早期短拉试验',4,1,'controls/e1_predfront','正吸短外拉加抬升，387 仍不足 1.5 mm。独立诊断。',True)
    add('lead-pred','预测 · 1 号 · 顶吸',4,1,'p2/predicted','原观测起点，顶吸 −Y，放 356。')
    for pair in ('pair1','pair2','pair3'):
        if (OUT/pair/'checked.json').exists():
            add('next1','预测 · 0 → 1 · 实际交接起点',4,1,pair,'继承 0 号直退终点，含上一落箱。接近经过圆角。',pair=True)
            break
    return items,job


def check():
    items,_=comparisons(TREE/'outputs/single_carton')
    inst=Installation.load(load(CFG)['execution']['installation'])
    model=CoordinateModel(URDF,URDF_SHA,inst.world_from_base,inst.tool)
    for i in items:
        _,target,status,_=i['rows'][0]
        if status=='PLANNED':
            p=plan_record.load(viewer.M.plan_file(i['dir']))
            tl=PlanTimeline(p,model)
            assert not tl.error and tl.grip_t<tl.release_t<tl.total and tl.carton is not None
            assert abs(tl.motion_s-p['duration_s'])<1e-6
            assert np.isfinite([tl.q(t) for t in np.linspace(0.,tl.total,101)]).all()
            print(i['time'],round(tl.motion_s,3))
        else:
            world=read(i['geo']/'site-scene.json')['world']
            views=ordered(paths(i['dir'],target,world))
            assert views and (i['task']!='stop0' or views[0].get('landed'))
            for v in views:
                p=viewer.FP.failure_plan(v,model)
                assert p['display_only_failure'] and np.isfinite(v['path']).all()
                assert np.allclose(p['segments'][0]['package']['prepared']['points'][-1]['q'],v['path'][-1])
            print(i['time'],len(views),views[0]['label'])


if __name__=='__main__':
    if sys.argv[1:]==['--check']:
        check()
    else:
        viewer.review_items=comparisons
        viewer.FP.failure_views=paths
        viewer.review_paths=ordered
        sys.argv[1:1]=['--tree',str(TREE),'--config',str(CFG),'--review-set',str(CFG),'--size','1500x900']
        viewer.main()
