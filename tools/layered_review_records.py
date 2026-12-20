"""Read-only grouping and executed path selection for the layered viewer."""
import json
from pathlib import Path


def groups(root, legacy):
    """Paths ordered by timeline, never by a target's name or by planning completion."""
    if root is None:
        return {'第四轮单箱': sorted(legacy.glob('*/result.json'))}
    result={'第五轮单箱':sorted((root/'full/main').glob('*/result.json'))}
    for directory,title in [('linked','同层衔接'),('return','空返对照')]:
        for timeline in sorted((root/directory).glob('*-timeline.json')):
            events=json.loads(timeline.read_text())['events']
            result[title+' '+timeline.name[:8]]=[timeline.parent/e['key']/'result.json' for e in events]
    return {k:v for k,v in result.items() if v}


def executed(plan,case):
    """Trim the unused empty return from the display copy of A, including after withdrawal."""
    link=case.get('link') or {}
    if plan is None or not link.get('executed'):
        return plan
    assert link['route']=='DIRECT' and case['simulation']['ended_at']
    assert plan['segments'][-1]['stage']=='return_empty'
    assert plan['segments'][-2]['stage']==link['start_at']
    return dict(plan,segments=plan['segments'][:-1])


def annotations(case,previous):
    rows=[]
    if case.get('recorded_refresh'):
        r=case['recorded_refresh']
        rows.append(f"重观测 {r['source'][:8]} → {r['destination'][:8]} · 重新建场景")
    if case.get('lift_motion_virtual_s'):
        rows.append(f"空载升降 {case['initial_mm']} → {case['request_mm']} mm · 模拟 {case['lift_motion_virtual_s']:.2f} 秒")
    if previous and previous.get('executed'):
        cond=previous['condition'].get('conditional_detach',False)
        rows.append(('清空后才可脱垛' if cond else '保留上箱完成脱垛检查')+' · 进入合并段前复核清空')
        rows.append(f"模拟清空以释放确认为起点 · 吸取前等待 {previous['gate']['wait_before_grip_s']:.3f} 秒")
    if any(stage=='withdraw' for stage,_ in case.get('stages',[])):
        rows.append('松吸后执行已审计的直线退离')
    data=case.get('link')
    if data and data.get('executed'):
        c=data['comparison']
        start='退离终点' if data['start_at']=='withdraw' else '释放位'
        rows.append(f"{start}直达下一箱 · 省去本箱空返 · 两箱运动 {c['return_pair_s']:.3f} → {c['direct_pair_s']:.3f} 秒")
        rows.append(f"预规划重叠 {data['overlap_wall_s']:.2f} 秒 · 等待计划 {data['wait_plan_s']:.2f} 秒")
        for p in data.get('pending',[]):
            rows.append(f"{p['target']} 号箱待重测箱底，保持原取箱顺序")
    elif case['status']=='PLAN_READY':
        why=(data or {}).get('discard','')
        if 'HEIGHT_CHANGE' in why:why='下一箱需要调高，清空后再升降'
        elif 'LAYER_CHANGE' in why:why='换层或本层已结束'
        elif 'PAIR_NOT_FASTER' in why:why='直达整对耗时较长'
        rows.append('已审计空返回退 · '+why if why else '按计划空返')
    return rows


def support_failures(folder, target):
    """First recorded support rejection per pose and detach profile, in whole-path coordinates."""
    groups={}
    for f in sorted(folder.glob(f'{target}-*/detach*-sent*-native.json')):
        if '-end-precheck-' in f.name:
            continue
        entry=json.loads(f.read_text())
        hit=(entry.get('result') or {}).get('path_failure') or {}
        if (hit.get('reason')!='SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION' or
                not hit.get('support') or 'q_rad' not in hit):
            continue
        request=entry['request']
        ref=request.get('probe_path_ref') or {}
        profile=f.name.split('-sent')[0]
        key=(f.parent.name,profile,hit['support'])
        index=int(ref.get('start_state',0))+int(hit['edge'])+float(hit['fraction'])
        if key not in groups or index<groups[key]['index']:
            groups[key]=dict(index=index,profile=profile,search=f.parent.name,file=f.name,
                             support=hit['support'],q_rad=hit['q_rad'])
    return list(groups.values())
