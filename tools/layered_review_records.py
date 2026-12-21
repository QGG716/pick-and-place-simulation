"""Read-only grouping and executed path selection for the layered viewer."""
import json
from pathlib import Path


def groups(root, legacy):
    """Paths ordered by timeline, never by a target's name or by planning completion."""
    if root is None:
        return {'第四轮单箱': sorted(legacy.glob('*/result.json'))}
    if (root/'blind').exists():
        result={'第六轮单箱':sorted((root/'study/r6/main').glob('*/result.json')),
                '第五轮基线':sorted((root/'base/main').glob('*/result.json'))}
        for directory,title in [('blind/0/r6','滚动直达'),('three/0/r6','滚动直达'),
                                ('control/0/r6-return','同配置空返')]:
            for timeline in sorted((root/directory).glob('*-timeline.json')):
                data=json.loads(timeline.read_text())
                label='三箱仿真' if data['synthetic'] else timeline.name[:8]
                if data['synthetic'] and directory.startswith('blind/'):
                    label='三箱初试 · 超时回退'
                result[title+' '+label]=[timeline.parent/e['key']/'result.json' for e in data['events']]
        for directory,title in [('faults/slow_direct','仿真 · 空返后重算接近'),
                                ('faults/small_offset','仿真 · 起点偏差修正'),
                                ('withdraw-verified','仿真 · 必须直退')]:
            for timeline in sorted((root/directory).glob('*-timeline.json')):
                data=json.loads(timeline.read_text())
                if not all(e.get('status')=='PLAN_READY' for e in data['events']):
                    continue
                label=title+' · '+timeline.name.split('-timeline')[0]
                result[label]=[timeline.parent/e['key']/'result.json' for e in data['events']]
        return {k:v for k,v in result.items() if v}
    result={'第五轮单箱':sorted((root/'full/main').glob('*/result.json'))}
    for directory,title in [('linked','同层衔接'),('return','空返对照')]:
        for timeline in sorted((root/directory).glob('*-timeline.json')):
            events=json.loads(timeline.read_text())['events']
            result[title+' '+timeline.name[:8]]=[timeline.parent/e['key']/'result.json' for e in events]
    return {k:v for k,v in result.items() if v}


def executed(plan,case):
    """Trim the unused empty return from the display copy of A, including after withdrawal."""
    link=case.get('link') or {}
    if plan is None or not link.get('executed') or link.get('route')=='RETURN':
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
    if case.get('executed_motion'):
        comparison=data.get('revised') or data.get('comparison') or {}
        label='直达下一箱' if data['route']=='DIRECT' else '已审计空返'
        timing=sum(case['executed_motion'].values())
        rows.append(f"{label} · 实测运动 {timing:.3f} 秒 · 模拟节拍 {case['total_virtual_s']:.3f} 秒")
        if 'direct' in comparison:
            rows.append(f"到后箱返回的差异项 · 直达 {comparison['direct']['remaining_s']:.3f} 秒 / 空返下界 {comparison['via_return']['remaining_s']:.3f} 秒")
        why=data.get('discard') or data.get('fallback') or comparison.get('reason')
        if data.get('approach_replan_s'):
            origin='空返终点' if data.get('fallback') else '偏差修正后的起点'
            rows.append(f"从{origin}重算并重新审计接近 · {data['approach_replan_s']:.3f} 秒")
        elif why and data['route']=='RETURN':
            reason={'HEIGHT_CHANGE_REQUIRES_EMPTY_RETURN':'下一箱需要换高',
                    'LAYER_CHANGE_OR_EMPTY':'换层或当前层已结束',
                    'NO_ELIGIBLE_SUCCESSOR':'无合格后箱',
                    'FORCED_RETURN':'同配置强制空返对照'}.get(why,str(why)[:90])
            rows.append('返回原因 · '+reason)
        for pending in data.get('pending',[]):
            rows.append(f"{pending['target']} 号箱待重测箱底，仍计入预算分母")
        rows.append(f"已取 {len(case['taken_before'])} → {len(case['taken_after'])} 箱 · 预规划重叠 {data['overlap_wall_s']:.2f} 秒 · 等计划 {data['wait_plan_s']:.2f} 秒")
    elif data and data.get('executed'):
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
